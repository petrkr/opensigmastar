// SPDX-License-Identifier: GPL-2.0
/*
 * Own JPEG encoder (JPE) code for the mhal blob, linked into mhal.ko with
 * scripts/relink.py --jpe own (make JPE=own). It provides the MHAL_JPE_* entry
 * points that mi_venc imports (JPE_CUT in relink.py); the blob's platform driver
 * of the JPE node (match string patched by relink.py) never binds, so this file
 * does the device setup too: register window (RIU bank 0x1620), clock, quantization
 * tables, JPEG header, the command stream for the CMDQ engine of mi_venc and the
 * completion check.
 *
 * What the hardware needs (measured, see KNOWHOW "JPE spec"):
 *  - per frame a command stream through the CMDQ interface that mi_venc hands in with
 *    the frame: reset, 128 quantization table entries (4 writes + a poll each), the
 *    frame program (41 registers: size, input address, output window), a wait for the
 *    JPE_TRIG event (encode end), done mark and reset again.
 *  - the entropy coder uses fixed (standard) Huffman tables; the JPEG header
 *    (SOI, JFIF, DQT, SOF0, DHT, SOS) is built by the CPU in front of the output
 *    buffer, the engine starts writing at the offset behind it.
 *  - completion: bit 0 of status register 0x3c, the output length from the write
 *    pointer registers (latched with bit 13 of register 0x76). The encoder has no
 *    interrupt handler of its own: MHAL_JPE_GetEngStatus, called by mi_venc's shared
 *    handler, does the whole service sequence.
 *
 * Supported input: packed YUYV 4:2:2 or semi-planar NV12 (4:2:0, SOF0 sampling 0x22), any size the
 * checks in MHAL_JPE_EncodeOneFrame allow (w%8, h%2, max 3840x2176; the checks are those of mi_venc,
 * the real hardware limits for NV12 are untested). The engine works on the aligned size (width to 16,
 * height to 8 for YUYV and 16 for NV12) and crops the padding itself. Stride: ALIGN(width, 16) * 2 bytes
 * for YUYV (no stride register found), any multiple of 16 >= ALIGN(width, 16) for NV12, equal for both
 * planes (register 0xbc = pitch / 16 in both bytes; mi_sys/SCL gives ALIGN(width, 32)). NV12 is recognized by a
 * second plane address in the job (+0x40) while the SetParam format word is not YUYV's 2. Everything
 * else warns and fails the frame.
 *
 * Module parameter jpeown_cpu: 1 programs and fires the frame with direct register writes (no CMDQ
 * for reset, tables and frame program; only the JPE_TRIG wait and the done mark stay in the CMDQ
 * stream), 2 uses no CMDQ command at all.
 *
 * Part of the proprietary-tainted mhal module: no GPL-only kernel symbols.
 */
#include <linux/clk.h>
#include <linux/atomic.h>
#include <linux/stdarg.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/printk.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/types.h>

extern void __iomem *osm_riu;
extern unsigned long CamClkGetRate(struct clk *clk);
extern int CamClkPrepare(struct clk *clk);
extern int CamClkEnable(struct clk *clk);
extern void CamClkUnprepare(struct clk *clk);
extern void CamClkDisable(struct clk *clk);
extern void CamOsMemFlush(void *ptr, u32 size);
extern unsigned int CamIrqOfParseAndMap(struct device_node *np, int index);

static int jpeown_log;
static int jpeown_tail = 1;	/* reset the engine after a frame (0: leave it to the next frame) */
module_param(jpeown_tail, int, 0644);
/* how a frame is started: 0 = everything through the CMDQ stream (as the vendor), 1 = reset, tables,
 * frame program and trigger written by the CPU (RIU) in EncodeOneFrame, only the JPE_TRIG wait and the
 * done mark stay in the CMDQ stream, 2 = no CMDQ commands at all (the interrupt must come from the engine) */
static int jpeown_cpu;
module_param(jpeown_cpu, int, 0644);
static int jpeown_clkon = 1;	/* keep the clock on between frames */
module_param(jpeown_clkon, int, 0644);
/* debug log in memory (printk is useless in a storm): cat /sys/module/mhal/parameters/jpelog */
static char dbuf[4000];
static int dlen;
static void dlog(const char *fmt, ...)
{
	va_list ap;
	int n;

	if (!jpeown_log || dlen >= (int)sizeof(dbuf) - 200)
		return;
	va_start(ap, fmt);
	n = vscnprintf(dbuf + dlen, sizeof(dbuf) - dlen, fmt, ap);
	va_end(ap);
	dlen += n;
}
#define TR(...) do { if (jpeown_log >= 2) dlog(__VA_ARGS__); } while (0)
module_param(jpeown_log, int, 0644);

/* error codes of the MHAL API (as returned by the blob) */
#define E_OK		0
#define E_INVAL		3
#define E_NULL		6
#define E_NOMEM		0x12

#define JPE_BANK	0x1620
#define R(off)		(0x162000 + (off))	/* CMDQ address of the register at byte offset off */

/* JPE_TRIG, the logical CMDQ event of the encoder end */
#define EV_JPE_TRIG	0x15

static u16 rd(unsigned int idx)
{
	return readw(osm_riu + JPE_BANK * 0x200 + idx * 4);
}

static void wr(unsigned int idx, u16 v)
{
	writew(v, osm_riu + JPE_BANK * 0x200 + idx * 4);
}

/* ---- CMDQ interface of mi_sys (member offsets, KNOWHOW "CMDQ engine spec") ---- */
typedef int (*if_chk)(void *i, u32 n);
typedef int (*if_wr)(void *i, u32 addr, u16 val);
typedef int (*if_wrm)(void *i, u32 addr, u16 val, u16 mask);
typedef int (*if_multi)(void *i, const void *arr, int n);
typedef int (*if_poll)(void *i, u32 addr, u16 val, u16 mask, int eq);
typedef int (*if_wait)(void *i, u16 ev);

#define IF(i, off, type)	((type)*(void **)((u8 *)(i) + (off)))
#define q_chk(i, n)		IF(i, 12, if_chk)(i, n)
#define q_wrm(i, a, v, m)	IF(i, 24, if_wrm)(i, a, v, m)
#define q_wr(i, a, v)		IF(i, 32, if_wr)(i, a, v)
#define q_multi(i, p, n)	IF(i, 36, if_multi)(i, p, n)
#define q_poll(i, a, v, m, e)	IF(i, 40, if_poll)(i, a, v, m, e)
#define q_wait(i, e)		IF(i, 44, if_wait)(i, e)

/* ---- tables ---- */
static const u8 zigzag[64] = {
	0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5,
	12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28,
	35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
	58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63
};

/* base quantization tables (row-major, quality 50) */
static const u8 qbase[2][64] = {
	{ 16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55,
	  14, 13, 16, 24, 40, 57, 69, 56, 14, 17, 22, 29, 51, 87, 80, 62,
	  18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64, 81, 104, 113, 92,
	  49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99 },
	{ 17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99,
	  24, 26, 56, 99, 99, 99, 99, 99, 47, 66, 99, 99, 99, 99, 99, 99,
	  99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
	  99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99 }
};

/* standard Huffman tables (JPEG Annex K): 16 code length counts + the symbols */
static const u8 dc_bits[2][16] = {
	{ 0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0 },
	{ 0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0 }
};
static const u8 ac_bits[2][16] = {
	{ 0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d },
	{ 0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77 }
};
static const u8 ac_val[2][162] = {
	{ 0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
	  0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
	  0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
	  0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
	  0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
	  0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
	  0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
	  0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
	  0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
	  0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
	  0xf9, 0xfa },
	{ 0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
	  0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0,
	  0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26,
	  0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
	  0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
	  0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
	  0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
	  0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
	  0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
	  0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
	  0xf9, 0xfa }
};

/* standard scaling of the base tables; the blob caps the quality at 90 */
static void make_qtable(u8 *out, const u8 *base, u32 q)
{
	u32 s;
	int i;

	q = clamp(q, 1u, 90u);
	s = q < 50 ? 5000 / q : 200 - 2 * q;
	for (i = 0; i < 64; i++)
		out[i] = clamp((base[i] * s + 50) / 100, 1u, 255u);
}

/* ---- state ---- */
#define JPE_FIFO	8
struct jpe_dev {
	struct mutex lock;
	int refs;
	struct clk *clk;
	bool clk_on;
	u32 irq;
	spinlock_t slock;		/* GetEngStatus runs in the shared interrupt of mi_venc */
	/* frames in flight, oldest first: all instances share one CMDQ, so the frames run (and
	 * complete) in the order of MHAL_JPE_EncodeOneFrame; guarded by slock */
	struct jpe_inst *fifo[JPE_FIFO];
	u8 head, cnt;
};

struct jpe_inst {
	struct jpe_dev *dev;
	u32 width, height;
	u32 qy, qc;
	bool busy, done, err;
	void *iface;
	u32 hdr_len, total, out_size;
	u32 start_w;
	u32 fmt;			/* SetParam 0x80020001 format word (informative) */
	bool nv12;
	u32 stride;
};

static struct jpe_dev *g_dev;
static DEFINE_MUTEX(g_lock);

static u8 *put(u8 *p, const void *d, int n)
{
	memcpy(p, d, n);
	return p + n;
}

static u8 *put16(u8 *p, u16 v)
{
	*p++ = v >> 8;
	*p++ = v;
	return p;
}

/* JPEG header: SOI, JFIF, a 15 byte application marker (zeros), DQT x2, SOF0 (4:2:2, 4:2:0 for NV12),
 * DHT x4, SOS. Returns the length (640 bytes for the standard tables). */
static u32 make_header(u8 *buf, const struct jpe_inst *in, const u8 qt[2][64], bool nv12)
{
	static const u8 jfif[] = { 'J', 'F', 'I', 'F', 0, 1, 1, 2, 0, 0x76, 0, 0x76, 0, 0 };
	u8 *p = buf;
	int t, i;

	p = put16(p, 0xffd8);
	p = put16(p, 0xffe0);
	p = put16(p, 2 + sizeof(jfif));
	p = put(p, jfif, sizeof(jfif));
	p = put16(p, 0xffef);
	p = put16(p, 15);
	memset(p, 0, 13);
	p += 13;
	for (t = 0; t < 2; t++) {
		p = put16(p, 0xffdb);
		p = put16(p, 67);
		*p++ = t;
		for (i = 0; i < 64; i++)
			*p++ = qt[t][zigzag[i]];
	}
	p = put16(p, 0xffc0);
	p = put16(p, 17);
	*p++ = 8;
	p = put16(p, in->height);
	p = put16(p, in->width);
	*p++ = 3;
	p = put(p, nv12 ? "\x01\x22\x00\x02\x11\x01\x03\x11\x01" : "\x01\x21\x00\x02\x11\x01\x03\x11\x01", 9);
	for (t = 0; t < 4; t++) {
		const u8 *bits = (t & 1) ? ac_bits[t >> 1] : dc_bits[t >> 1];
		const u8 *val = (t & 1) ? ac_val[t >> 1] : (const u8 *)"\0\1\2\3\4\5\6\7\10\11\12\13";
		int n = (t & 1) ? 162 : 12;

		p = put16(p, 0xffc4);
		p = put16(p, 2 + 1 + 16 + n);
		*p++ = ((t & 1) << 4) | (t >> 1);
		p = put(p, bits, 16);
		p = put(p, val, n);
	}
	p = put16(p, 0xffda);
	p = put16(p, 12);
	*p++ = 3;
	p = put(p, "\x01\x00\x02\x11\x03\x11\x00\x3f\x00", 9);
	return p - buf;
}

/* ---- clock ---- */
static void clk_power(struct jpe_dev *d, bool on)
{
	if (!d->clk || d->clk_on == on || (!on && jpeown_clkon))
		return;
	if (on) {
		if (CamClkPrepare(d->clk) || CamClkEnable(d->clk)) {
			pr_err("jpe: clock enable failed\n");
			return;
		}
	} else {
		CamClkDisable(d->clk);
		CamClkUnprepare(d->clk);
	}
	d->clk_on = on;
}

/* ---- FIFO of in-flight instances ---- */
static bool fifo_push(struct jpe_dev *d, struct jpe_inst *in)
{
	unsigned long flags;
	bool ok;

	spin_lock_irqsave(&d->slock, flags);
	ok = d->cnt < JPE_FIFO;
	if (ok)
		d->fifo[(d->head + d->cnt++) % JPE_FIFO] = in;
	spin_unlock_irqrestore(&d->slock, flags);
	return ok;
}

/* remove the instance wherever it is (compacting); no-op if it is not in the FIFO */
static void fifo_remove(struct jpe_dev *d, struct jpe_inst *in)
{
	unsigned long flags;
	int i, j;

	spin_lock_irqsave(&d->slock, flags);
	for (i = 0; i < d->cnt; i++) {
		if (d->fifo[(d->head + i) % JPE_FIFO] != in)
			continue;
		for (j = i; j < d->cnt - 1; j++)
			d->fifo[(d->head + j) % JPE_FIFO] = d->fifo[(d->head + j + 1) % JPE_FIFO];
		d->cnt--;
		break;
	}
	spin_unlock_irqrestore(&d->slock, flags);
}

/* switch the clock off if no frame is in flight (clk_power is not reference counted) */
static void clk_idle_off(struct jpe_dev *d)
{
	unsigned long flags;
	bool idle;

	spin_lock_irqsave(&d->slock, flags);
	idle = !d->cnt;
	spin_unlock_irqrestore(&d->slock, flags);
	if (idle)
		clk_power(d, false);
}

/* mask and acknowledge all interrupt sources: the line is level triggered and nobody serves it */
static void quiesce(struct jpe_dev *d)
{
	clk_power(d, true);
	wr(0x23, 0x7ff);
	wr(0x1d, 0x7ff);
	clk_power(d, false);	/* stays on with jpeown_clkon */
}

/* ---- MHAL API ---- */
int MHAL_JPE_CreateDevice(u32 id, struct jpe_dev **out)
{
	TR("MHAL_JPE_CreateDevice id %u\n", id);
	struct device_node *np;
	struct jpe_dev *d;

	if (!out)
		return E_NULL;
	mutex_lock(&g_lock);
	if (g_dev) {
		g_dev->refs++;
		*out = g_dev;
		mutex_unlock(&g_lock);
		return E_OK;
	}
	d = kzalloc(sizeof(*d), GFP_KERNEL);
	if (!d) {
		mutex_unlock(&g_lock);
		return E_NOMEM;
	}
	mutex_init(&d->lock);
	spin_lock_init(&d->slock);
	np = of_find_compatible_node(NULL, NULL, "sstar,cedric-jpe");
	if (np) {
		struct clk *c = of_clk_get_by_name(np, "CKG_jpe");

		if (!IS_ERR(c))
			d->clk = c;
		d->irq = CamIrqOfParseAndMap(np, 0);
		of_node_put(np);
	}
	if (!d->clk)
		pr_warn("jpe: no clock in the device tree, assuming it is ungated\n");
	quiesce(d);
	d->refs = 1;
	g_dev = d;
	*out = d;
	mutex_unlock(&g_lock);
	return E_OK;
}
EXPORT_SYMBOL(MHAL_JPE_CreateDevice);

int MHAL_JPE_DestroyDevice(struct jpe_dev *d)
{
	TR("MHAL_JPE_DestroyDevice %p\n", d);
	if (!d)
		return E_NULL;
	mutex_lock(&g_lock);
	if (--d->refs == 0) {
		clk_power(d, false);
		g_dev = NULL;
		kfree(d);
	}
	mutex_unlock(&g_lock);
	return E_OK;
}
EXPORT_SYMBOL(MHAL_JPE_DestroyDevice);

/* the capability words, header {size, version} first (the blob wipes it, too) */
int MHAL_JPE_GetDevConfig(struct jpe_dev *d, u32 type, u32 *o)
{
	TR("MHAL_JPE_GetDevConfig type %#x\n", type);
	u32 size, ver;

	if (!o)
		return E_NULL;
	size = o[0];
	ver = o[1];
	switch (type) {
	case 0x80030001:		/* IRQ number: mi_venc requests it, the encoder is polled */
		if (size != 0xc || ver != 1 || !d)
			return E_INVAL;
		o[2] = d->irq;
		return E_OK;
	case 0x80030002:
		if (size != 0xc || ver != 1)
			return E_INVAL;
		o[2] = 0x4000;
		return E_OK;
	case 0x80030003:
		if (size != 0x64 || ver != 2)
			return E_INVAL;
		memset(o, 0, 0x64);
		o[2] = 8; o[3] = 2; o[4] = 0x100; o[5] = 0x10; o[6] = 8; o[7] = 2;
		o[8] = o[9] = o[10] = o[11] = o[13] = o[14] = o[15] = 0x10;
		o[16] = o[17] = o[18] = 0x10;
		o[19] = 0x10; o[20] = 8; o[21] = 8;
		o[22] = 0x10; o[23] = 8; o[24] = 8;
		return E_OK;
	case 0x8003000e:
		if (size != 0x18 || ver != 1)
			return E_INVAL;
		memset(o, 0, 0x18);
		o[2] = 0x10; o[3] = 0x10; o[4] = 0xf00; o[5] = 0x7f8000;
		return E_OK;
	case 0x8003001a:		/* two flags (values as in the vendor driver) */
		if (size != 0x18 || ver != 2)
			return E_INVAL;
		memset(o, 0, 0x18);
		((u8 *)o)[8] = 1;
		((u8 *)o)[10] = 1;
		o[3] = 0x780; o[4] = 0xf00;
		((u8 *)o)[0x14] = 2;		/* frames in flight per context, parallel channels */
		((u8 *)o)[0x15] = 1;
		return E_OK;
	case 0x80030020:
		if (size != 0xc || ver != 1)
			return E_INVAL;
		((u8 *)o)[8] = 1;
		return E_OK;
	}
	pr_warn_once("jpe: GetDevConfig %#x not supported\n", type);
	return E_INVAL;
}
EXPORT_SYMBOL(MHAL_JPE_GetDevConfig);

int MHAL_JPE_CreateInstance(struct jpe_dev *d, struct jpe_inst **out)
{
	TR("MHAL_JPE_CreateInstance %p\n", d);
	struct jpe_inst *in;

	if (!d || !out)
		return E_NULL;
	in = kzalloc(sizeof(*in), GFP_KERNEL);
	if (!in)
		return E_NOMEM;
	in->dev = d;
	in->width = 1920;
	in->height = 1080;
	in->qy = in->qc = 70;		/* the blob's default */
	*out = in;
	return E_OK;
}
EXPORT_SYMBOL(MHAL_JPE_CreateInstance);

int MHAL_JPE_DestroyInstance(struct jpe_inst *in)
{
	TR("MHAL_JPE_DestroyInstance %p\n", in);
	if (!in)
		return E_NULL;
	fifo_remove(in->dev, in);
	if (in->busy) {
		in->busy = false;
		clk_idle_off(in->dev);
	}
	kfree(in);
	return E_OK;
}
EXPORT_SYMBOL(MHAL_JPE_DestroyInstance);

int MHAL_JPE_QueryBufSize(struct jpe_inst *in, u32 *o)
{
	TR("MHAL_JPE_QueryBufSize %p\n", in);
	if (!in || !o)
		return E_NULL;
	memset(&o[3], 0, 0xd8 - 12);
	o[6] = 0x1000;			/* private buffer size the caller allocates */
	return E_OK;
}
EXPORT_SYMBOL(MHAL_JPE_QueryBufSize);

int MHAL_JPE_SetParam(struct jpe_inst *in, u32 type, u32 *p)
{
	TR("MHAL_JPE_SetParam %p type %#x\n", in, type);
	if (!in)
		return E_NULL;
	switch (type) {
	case 0x80020001:		/* {size, ver, width, height, ...} */
		if (p && p[0] == 0x14 && p[1] == 1) {
			in->width = p[2];
			in->height = p[3];
			in->fmt = p[4];
		}
		return E_OK;
	case 0x80020003:		/* quality: {0xb0, 1, 9 = one value | 10 = per table, ...} */
		if (!p || p[0] != 0xb0 || p[1] != 1)
			return E_INVAL;
		if (p[2] == 9) {
			in->qy = in->qc = p[3];
		} else if (p[2] == 10) {
			in->qy = p[0x98 / 4];
			in->qc = p[0x9c / 4];
		} else {
			return E_INVAL;
		}
		return E_OK;
	}
	/* 0x80020004 0x8003000d 0x8003000f 0x80030004 0x80030005: the blob only records them */
	return E_OK;
}
EXPORT_SYMBOL(MHAL_JPE_SetParam);

int MHAL_JPE_GetParam(struct jpe_inst *in, u32 type, u32 *p)
{
	TR("MHAL_JPE_GetParam %p type %#x\n", in, type);
	int i;

	if (!in || !p)
		return E_NULL;
	if (type != 0x80020003)
		return E_INVAL;
	if (p[0] != 0xb0 || p[1] != 1)
		return E_INVAL;
	memset(p, 0, 0xb0);
	p[0] = 0xb0;
	p[1] = 1;
	p[2] = 9;
	p[3] = 70;
	for (i = 0; i < 2; i++)
		memcpy((u8 *)p + 0x10 + 64 * i, qbase[i], 64);
	return E_OK;
}
EXPORT_SYMBOL(MHAL_JPE_GetParam);

/* one register write of the frame program: CMDQ command or direct RIU write (CMDQ address
 * offset off = 2 * register index) */
static void e_wr(struct jpe_inst *in, u32 off, u16 v)
{
	if (jpeown_cpu)
		wr(off / 2, v);
	else
		q_wr(in->iface, R(off), v);
}

/* wait until (reg & mask) == val; false on timeout (CPU mode only) */
static bool e_poll(struct jpe_inst *in, u32 off, u16 val, u16 mask)
{
	int n;

	if (!jpeown_cpu) {
		q_poll(in->iface, R(off), val, mask, 1);
		return true;
	}
	for (n = 0; n < 2000; n++) {
		if ((rd(off / 2) & mask) == (val & mask))
			return true;
		udelay(1);
	}
	return false;
}

/* queue (or, with jpeown_cpu, execute) the first half of the frame: reset, tables, frame program */
static int queue_frame(struct jpe_inst *in, u32 in_addr, u32 chroma_addr, u32 out_addr,
		       u32 out_size, const u8 qt[2][64])
{
	u32 start_w = (out_addr + in->hdr_len) >> 2;
	u32 end_w = (out_addr + out_size - 1) >> 2;
	struct { u32 addr; u32 val; } m[41];
	u32 aw = ALIGN(in->width, 16), ah = ALIGN(in->height, in->nv12 ? 16 : 8);
	int n = 0, i, t, k;

	/* the first words are packed (addr, val) of the 16 bit registers */
#define M(off, v) do { m[n].addr = R(off); m[n].val = (v); n++; } while (0)
	M(0xa4, 0x0d00);		/* unexplained */
	M(0xa6, 0x805c);		/* unexplained */
	M(0x76, 0x0000);
	M(0x76, 0x0400);
	M(0x78, start_w & 0xffff);	/* output window: start, end (bit 14 of the high word) */
	M(0x7a, start_w >> 16);
	M(0x7c, 1);
	M(0x78, end_w & 0xffff);
	M(0x7a, (end_w >> 16) | 0x4000);
	M(0x7c, 1);
	M(0x76, 0x0001);
	M(0x76, 0x0400);
	M(0x3a, 0x07ff);
	M(0x02, aw);
	M(0x04, ah);
	M(0xbc, ((in->nv12 ? in->stride : aw) / 16) * 0x101);	/* NV12: line pitch in 16 byte units, both planes */
	M(0xc4, 0);
	M(0xc6, ((ah - in->height) << 12) | ((aw - in->width) << 8));	/* padding to crop */
	M(0xf8, 0);
	M(0xfa, 0);
	M(0x00, in->nv12 ? 0x0002 : 0x000a);	/* bit 3: packed 4:2:2 input */
	M(0xbe, 0x0104);
	M(0x30, 0x80fc);
	M(0x0c, (in_addr >> 8) & 0xffff);	/* input address in 256 byte units */
	M(0x0e, in_addr >> 24);
	M(0x14, in->nv12 ? (chroma_addr >> 8) & 0xffff : 0);	/* NV12: chroma plane */
	M(0x16, in->nv12 ? chroma_addr >> 24 : 0);
	M(0x6e, 0);
	M(0x70, 0);
	M(0xc2, 0x8001);
	M(0x24, 0);
	M(0x26, 0);
	M(0x28, 0);
	M(0x2a, 0);
	M(0x32, 1);
	M(0x34, 1);
	M(0x22, 0);
	M(0xbe, 0x0104);
	M(0xd4, 0x3f00);
	M(0x44, 0x07fe);
	M(0x00, in->nv12 ? 0x0003 : 0x000b);	/* bit 0 starts the encoder */
#undef M

	in->start_w = start_w;
	in->out_size = out_size;
	if (!jpeown_cpu) {
		if (q_chk(in->iface, 0x2b7) <= 0)
			return -1;
		/* wait until the CPU served the previous frame (jpe_service clears the done mark 0x40):
		 * the reset below would zero the write pointers it still has to read */
		q_poll(in->iface, R(0x40), 0, 1, 1);
	}
	e_wr(in, 0x4c, 0);
	e_wr(in, 0x3a, 0x7ff);
	e_wr(in, 0x46, 0x7ff);
	e_wr(in, 0x00, 0x9);
	for (i = 0; i < 5; i++)
		e_wr(in, 0x00, 0x8);
	e_wr(in, 0x00, 0xa);
	e_wr(in, 0x06, 1);
	/* quantization tables: entry = column major position, luma 0..63, chroma 64..127 */
	for (t = 0; t < 2; t++) {
		for (k = 0; k < 64; k++) {
			u16 idx = t * 64 + k;
			u16 v = qt[t][(k % 8) * 8 + k / 8];

			e_wr(in, 0x94, v);
			e_wr(in, 0x92, (idx << 8) | 1);
			e_wr(in, 0x90, 0x1000);
			if (!e_poll(in, 0x92, (idx << 8) | 5, 3)) {
				pr_warn("jpe: quantization table write %u timed out\n", idx);
				return -1;
			}
			e_wr(in, 0x92, (idx << 8) | 3);
		}
	}
	e_wr(in, 0x58, 0);
	e_wr(in, 0x06, 0x41);
	if (jpeown_cpu) {
		for (i = 0; i < n; i++)
			wr((m[i].addr - 0x162000) / 2, m[i].val);
		return 0;
	}
	for (i = 0; i < n; i++)
		m[i].val &= 0xffff;
	if (q_multi(in->iface, m, n) != n)
		return -1;
	return 0;
}

int MHAL_JPE_EncodeOneFrame(struct jpe_inst *in, const u32 *job)
{
	TR("MHAL_JPE_EncodeOneFrame %p\n", in);
	u8 qt[2][64];
	u8 *hdr;
	u64 ina, outa, cha;
	u32 stride, osz, cstride;
	void *ova;
	bool nv12;
	unsigned long flags;
	int tries;

	if (!in || !job)
		return E_NULL;
	if (in->busy)
		return E_INVAL;
	/* job: +0x10 CMDQ interface, +0x18 pixel format (0 = YUYV), +0x28 input address,
	 * +0x3c stride, +0x68 output MIU address, +0x70 output kernel address, +0x78 size */
	ina = ((const u64 *)job)[0x28 / 8];
	cha = ((const u64 *)job)[0x40 / 8];
	cstride = job[0x54 / 4];
	outa = ((const u64 *)job)[0x68 / 8];
	ova = (void *)job[0x70 / 4];
	osz = job[0x78 / 4];
	stride = job[0x3c / 4];
	in->iface = (void *)job[0x10 / 4];
	/* NV12 = a second plane address in the job (+0x40); packed YUYV has none (and the SetParam format
	 * word is 2 for it, 0 = the create-time default otherwise) */
	nv12 = cha && in->fmt != 2;
	if ((!in->iface && jpeown_cpu != 2) || !ina || !ova || !outa || job[0x18 / 4] != 0 || (ina & 0xff) ||
	    (outa & 0xf) || osz < 0x1000 || (nv12 && ((cha & 0xff) || cha >> 32))) {
		pr_warn("jpe: bad job: iface %p fmt %u in %llx chroma %llx out %llx\n", in->iface,
			job[0x18 / 4], ina, cha, outa);
		return E_INVAL;
	}
	if (!in->width || !in->height || in->width > 3840 || in->height > 2176 ||
	    (in->width % 8) || (in->height % 2) ||
	    (nv12 ? (stride < ALIGN(in->width, 16) || (stride % 16) || cstride != stride) : stride != ALIGN(in->width, 16) * 2)) {
		pr_warn_ratelimited("jpe: unsupported frame %ux%u stride %u/%u %s (w%%8, h%%2, max 3840x2176, stride = ALIGN(w,16) x 2, NV12 >= ALIGN(w,16))\n",
				    in->width, in->height, stride, cstride, nv12 ? "NV12" : "YUYV");
		return E_INVAL;
	}
	make_qtable(qt[0], qbase[0], in->qy);
	make_qtable(qt[1], qbase[1], in->qc);
	hdr = ova;
	in->nv12 = nv12;
	in->stride = stride;
	in->hdr_len = make_header(hdr, in, qt, nv12);
	CamOsMemFlush(hdr, in->hdr_len);

	clk_power(in->dev, true);
	in->done = in->err = false;
	in->busy = true;
	if (jpeown_cpu) {
		/* the engine runs one frame at a time: wait until the previous one is served (jpe_service
		 * resets the engine in the interrupt), then program it with irqs off */
		for (tries = 0; tries < 200; tries++) {
			spin_lock_irqsave(&in->dev->slock, flags);
			if (!in->dev->cnt)
				break;
			spin_unlock_irqrestore(&in->dev->slock, flags);
			usleep_range(500, 1000);
		}
		if (tries == 200) {
			pr_warn("jpe: engine still busy\n");
			in->busy = false;
			clk_idle_off(in->dev);
			return E_INVAL;
		}
		in->dev->fifo[in->dev->head % JPE_FIFO] = in;
		in->dev->cnt = 1;
		in->dev->head %= JPE_FIFO;
		if (queue_frame(in, (u32)ina, (u32)cha, (u32)outa, osz, qt)) {
			in->dev->cnt = 0;
			spin_unlock_irqrestore(&in->dev->slock, flags);
			pr_warn("jpe: direct programming failed\n");
			in->busy = false;
			clk_idle_off(in->dev);
			return E_INVAL;
		}
		spin_unlock_irqrestore(&in->dev->slock, flags);
		return E_OK;
	}
	if (!fifo_push(in->dev, in)) {
		pr_warn("jpe: too many frames in flight\n");
		in->busy = false;
		clk_idle_off(in->dev);
		return E_INVAL;
	}
	if (queue_frame(in, (u32)ina, (u32)cha, (u32)outa, osz, qt)) {
		pr_warn("jpe: command queue failed\n");
		fifo_remove(in->dev, in);	/* it is the tail */
		in->busy = false;
		clk_idle_off(in->dev);
		return E_INVAL;
	}
	return E_OK;
}
EXPORT_SYMBOL(MHAL_JPE_EncodeOneFrame);

/* second half of the stream: wait for the encoder end, mark done, reset */
int MHAL_JPE_BarrierOneFrame(struct jpe_inst *in, void *unused)
{
	TR("MHAL_JPE_BarrierOneFrame %p\n", in);
	void *q;
	int tries;

	if (!in)
		return E_NULL;
	if (jpeown_cpu == 2)
		return E_OK;
	if (!in->iface)
		return E_NULL;
	q = in->iface;
	for (tries = 100; tries; tries--)
		if (q_chk(q, 0xf) > 0)
			break;
	if (!tries) {
		pr_err("jpe: no room in the command queue\n");
		return 0xd;
	}
	q_wait(q, EV_JPE_TRIG);
	/* the done mark (reg 0x40 = 1) raises the interrupt; the reset of the engine follows
	 * in jpe_service() after the output pointers are read (the reset zeroes them) */
	q_wr(q, R(0x40), 1);
	return E_OK;
}
EXPORT_SYMBOL(MHAL_JPE_BarrierOneFrame);

static void __maybe_unused dump_regs(const char *tag)
{
	int n;

	for (n = 0; n < 128; n++)
		if (rd(n))
			dlog("%s reg %02x = %04x\n", tag, n * 2, rd(n));
}

/*
 * Interrupt service, called from MHAL_JPE_GetEngStatus (mi_venc's shared handler calls it
 * in hard irq context; the encoder has no handler of its own). Same order as the vendor
 * code: read the status, latch the write pointer, read everything and only then acknowledge.
 * Returns false if the interrupt is not the encoder's.
 */
static bool jpe_service(struct jpe_dev *d)
{
	struct jpe_inst *in = d->cnt ? d->fifo[d->head] : NULL;	/* oldest frame in flight */
	u16 st, v, a, b, lo, hi, s2, ack;
	u32 words;

	if (!d->clk_on)
		return false;
	st = rd(0x1e) & 0x7ff;
	if (!(st & 0x7af))
		return false;
	v = rd(0x3b);
	wr(0x3b, (v & ~0x3800) | 0x2000);
	a = rd(0x44);
	b = rd(0x45);
	wr(0x3b, v & ~0x3800);
	lo = rd(0x44);
	hi = rd(0x45);
	s2 = rd(0x42);
	ack = st & 0x7af;
	if (st & 0x100) {
		ack = 0x100;
		if (in) {
			in->err = true;
			d->head = (d->head + 1) % JPE_FIFO;
			d->cnt--;
		}
	} else if (st & 1) {
		ack = 1;
		words = (((u32)hi << 16) | lo) - (((u32)b << 16) | a);
		if (in) {
			in->total = in->hdr_len + words * 4 + (s2 & 3) + 1;
			if (in->total <= in->hdr_len || in->total > in->out_size)
				in->err = true;
			else
				in->done = true;
		}
		if (in) {
			d->head = (d->head + 1) % JPE_FIFO;
			d->cnt--;
		}
		wr(0x20, 0);
	}
	wr(0x1d, ack);
	/* reset only if no frame is queued behind: the CMDQ starts the next one right after the done mark */
	if ((ack & 1) && jpeown_tail && !d->cnt) {
		int i;

		/* end of frame: the vendor stream does this after the done mark */
		wr(0x00, rd(0x00) | 0xf0);
		wr(0x06, 1);
		wr(0x07, 1);
		wr(0x0a, 1);
		wr(0x0b, 1);
		for (i = 0; i < 6; i++)
			wr(0x00, rd(0x00) & ~0x8002);
		wr(0x00, (rd(0x00) & ~0x8002) | 2);
		wr(0x26, 0);
		wr(0x23, 0x7ff);
	}
	if (jpeown_log && dlen < (int)sizeof(dbuf) - 200)
		dlog("isr st %04x lat %04x:%04x live %04x:%04x s2 %04x -> %u done %d err %d\n", st, b, a,
		     hi, lo, s2, in ? in->total : 0, in ? in->done : 0, in ? in->err : 0);
	return true;
}

/* Called by mi_venc's interrupt handler: the state goes to the oldest in-flight instance, o[0] = 0 (mi_venc BUGs on 2 and 4) */
int MHAL_JPE_GetEngStatus(struct jpe_dev *d, u32 *o)
{
	unsigned long flags;

	if (!d || !o)
		return E_NULL;
	memset(&o[1], 0, 0x1c);
	o[0] = 0;	/* idle/done: mi_venc wakes its worker, which asks CheckInstanceStatus */
	spin_lock_irqsave(&d->slock, flags);
	jpe_service(d);
	spin_unlock_irqrestore(&d->slock, flags);
	return E_OK;
}
EXPORT_SYMBOL(MHAL_JPE_GetEngStatus);

/* 2 = the instance's frame is done, 1 = running, 4 = failed */
int MHAL_JPE_CheckInstanceStatus(struct jpe_inst *in, u32 *o)
{
	TR("MHAL_JPE_CheckInstanceStatus %p\n", in);
	if (!in || !o)
		return E_NULL;
	o[0] = in->err ? 4 : in->done ? 2 : in->busy ? 1 : 0;
	return E_OK;
}
EXPORT_SYMBOL(MHAL_JPE_CheckInstanceStatus);

/* o + 0x18: total length of the JPEG in the output buffer, o + 0x20: header length */
int MHAL_JPE_EncodeFrameDone(struct jpe_inst *in, u32 *o)
{
	TR("MHAL_JPE_EncodeFrameDone %p\n", in);
	if (!in || !o)
		return E_NULL;
	memset(&o[8], 0, 0x30);
	if (!in->busy)
		return E_INVAL;
	in->busy = false;
	fifo_remove(in->dev, in);	/* still queued if the frame is given up */
	clk_idle_off(in->dev);
	if (!in->done) {
		o[6] = 0;
		return 5;
	}
	o[6] = in->total;
	o[8] = in->hdr_len;
	return E_OK;
}
EXPORT_SYMBOL(MHAL_JPE_EncodeFrameDone);

int MHAL_JPE_IsrProc(void *x)
{
	TR("MHAL_JPE_IsrProc\n");
	return E_OK;			/* the encoder is polled, its interrupt stays masked */
}
EXPORT_SYMBOL(MHAL_JPE_IsrProc);

int MHAL_JPE_EncodeAddOutBuff(struct jpe_inst *in, void *x)
{
	TR("MHAL_JPE_EncodeAddOutBuff \n");
	return in ? E_OK : E_NULL;
}
EXPORT_SYMBOL(MHAL_JPE_EncodeAddOutBuff);

int MHAL_JPE_EncodeCancel(struct jpe_inst *in)
{
	TR("MHAL_JPE_EncodeCancel \n");
	return in ? E_OK : E_NULL;
}
EXPORT_SYMBOL(MHAL_JPE_EncodeCancel);

/* echo 1 > /sys/module/mhal/parameters/jpereg: dump the non-zero registers (clock on) */
static int reg_dump(const char *val, const struct kernel_param *kp)
{
	struct jpe_dev *d;
	int n;

	if (MHAL_JPE_CreateDevice(0, &d))
		return -EIO;
	clk_power(d, true);
	for (n = 0; n < 128; n++)
		if (rd(n))
			pr_info("jpe: reg %02x = %04x\n", n * 2, rd(n));
	clk_power(d, false);
	MHAL_JPE_DestroyDevice(d);
	return 0;
}

static const struct kernel_param_ops reg_ops = { .set = reg_dump };
module_param_cb(jpereg, &reg_ops, NULL, 0200);

static int jlog_get(char *buf, const struct kernel_param *kp)
{
	return scnprintf(buf, PAGE_SIZE, "%.*s", min(dlen, (int)PAGE_SIZE - 1), dbuf);
}

static const struct kernel_param_ops jlog_ops = { .get = jlog_get };
module_param_cb(jpelog, &jlog_ops, NULL, 0444);
