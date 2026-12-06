// SPDX-License-Identifier: GPL-2.0
/*
 * VENC (H.264/H.265 encoder host interface) shim, linked into mhal.ko with
 * scripts/relink.py --venc shim: the 15 MHAL_MFE_* (H.264) and 15 MHAL_MHE_*
 * (H.265) entry points that mi_venc imports, plus the two EncodeCancel, are
 * undefined in the blob and defined here. They forward to the blob
 * (__vendor_<name>, aliases of the original functions), count the calls and log
 * the arguments of the first ones, including the first bytes of every argument
 * that points into the kernel linear map, before and after the call. Nothing
 * else changes.
 *
 * Part of the proprietary-tainted mhal module: no GPL-only kernel symbols.
 *
 * Parameters: mhal.venctrace=N logs the first N calls of every entry point
 * (Set/GetParam and Set/GetDevConfig: N * 4, they carry many types),
 * mhal.vencmem=bytes dumped per pointer argument; the structures of this API
 * start with a u32 size (e.g. {0x14, 1, ...}): when the first word of a lowmem
 * argument is a plausible size (8..0x1000) that many bytes are dumped instead
 * (at most mhal.vencmem_max), and the type id argument (the second one) of
 * Set/GetParam and Set/GetDevConfig is logged by name of the argument.
 * echo 1 > /sys/module/mhal/parameters/vencdump prints the call counts.
 *
 * GetEngStatus and IsrProc may run in hard IRQ context: they never printk, they
 * log into an in-memory ring (cat /sys/module/mhal/parameters/venclog shows the
 * newest 4000 bytes, venclog_skip=N goes back N such chunks). The same ring
 * takes the output of the other calls when mhal.vencring=1.
 *
 * mhal.vencregs=N logs the 16 bit register changes of the VPU (RIU 0x345200,
 * 0x800 bytes) and of its bridge (RIU 0x2c5200, 0x100 bytes) around the first N
 * calls of every entry point, only between CreateDevice and DestroyDevice (with
 * the VPU clock off a read hangs the bus). Default off: reading the VPU mailbox
 * registers might have side effects. Never done from the IRQ context calls.
 *
 * The prototypes are the widest form (6 words in, 64 bit out): the callee
 * only looks at the registers/stack words it uses.
 */
#include <linux/atomic.h>
#include <linux/jiffies.h>
#include <linux/io.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/printk.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/vmalloc.h>
#include <linux/string.h>

static int venctrace = 6;
module_param(venctrace, int, 0644);
static int vencmem = 96;	/* bytes dumped per pointer argument without a size word */
module_param(vencmem, int, 0644);
static int vencmem_max = 0x400;	/* cap of a size word dump */
module_param(vencmem_max, int, 0644);
static int vencring;		/* log the non IRQ calls into the ring, too */
module_param(vencring, int, 0644);
static int vencregs;
module_param(vencregs, int, 0644);

#define VENC_FUNCS \
	X(MFE, CheckInstanceStatus, 0) X(MFE, CreateDevice, 0) \
	X(MFE, CreateInstance, 0) X(MFE, DestroyDevice, 0) \
	X(MFE, DestroyInstance, 0) X(MFE, EncodeAddOutBuff, 0) \
	X(MFE, EncodeCancel, 0) X(MFE, EncodeFrameDone, 0) \
	X(MFE, EncodeOneFrame, 0) X(MFE, GetDevConfig, 1) \
	X(MFE, GetEngStatus, 2) X(MFE, GetParam, 1) X(MFE, IsrProc, 2) \
	X(MFE, QueryBufSize, 0) X(MFE, SetDevConfig, 1) X(MFE, SetParam, 1) \
	X(MHE, CheckInstanceStatus, 0) X(MHE, CreateDevice, 0) \
	X(MHE, CreateInstance, 0) X(MHE, DestroyDevice, 0) \
	X(MHE, DestroyInstance, 0) X(MHE, EncodeAddOutBuff, 0) \
	X(MHE, EncodeCancel, 0) X(MHE, EncodeFrameDone, 0) \
	X(MHE, EncodeOneFrame, 0) X(MHE, GetDevConfig, 1) \
	X(MHE, GetEngStatus, 2) X(MHE, GetParam, 1) X(MHE, IsrProc, 2) \
	X(MHE, QueryBufSize, 0) X(MHE, SetDevConfig, 1) X(MHE, SetParam, 1)
/* the third column: 0 plain, 1 carries a type id (N * 4 logs), 2 IRQ context */

enum {
#define X(E, F, K) I_MHAL_##E##_##F,
	VENC_FUNCS
#undef X
	NFUNC
};

static const char *const fname[NFUNC] = {
#define X(E, F, K) [I_MHAL_##E##_##F] = "MHAL_" #E "_" #F,
	VENC_FUNCS
#undef X
};

static atomic_t cnt[NFUNC];

/* in-memory ring log (printk is no option in the IRQ context) */
#define RING	16384
#define CHUNK	4000
static char ring[RING];
static u32 rpos;		/* bytes written in total */
static int venclog_skip;
module_param(venclog_skip, int, 0644);
static DEFINE_SPINLOCK(rlock);

static __printf(1, 2) void rlog(const char *fmt, ...)
{
	char tmp[160];
	unsigned long fl;
	va_list ap;
	int n, i;

	va_start(ap, fmt);
	n = vscnprintf(tmp, sizeof(tmp), fmt, ap);
	va_end(ap);
	spin_lock_irqsave(&rlock, fl);
	for (i = 0; i < n; i++)
		ring[rpos++ % RING] = tmp[i];
	spin_unlock_irqrestore(&rlock, fl);
}

/* the ring is a char buffer: dump words as text, 8 per line */
static void rdump(const char *fn, const char *tag, int i, unsigned long v, const u32 *p, int n)
{
	int w;

	rlog("%s %s arg%d @%#lx:", fn, tag, i, v);
	for (w = 0; w < n; w++)
		rlog("%s%08x", (w & 7) ? " " : "\n  ", p[w]);
	rlog("\n");
}

static int venclog_get(char *buf, const struct kernel_param *kp)
{
	unsigned long fl;
	u32 end, start, len, i;
	int skip = max(venclog_skip, 0);

	spin_lock_irqsave(&rlock, fl);
	end = rpos;
	if (end > (u32)skip * CHUNK)
		end -= skip * CHUNK;
	else
		end = 0;
	len = min_t(u32, end, CHUNK);
	len = min_t(u32, len, RING);
	start = end - len;
	for (i = 0; i < len; i++)
		buf[i] = ring[(start + i) % RING];
	spin_unlock_irqrestore(&rlock, fl);
	buf[len] = 0;
	return len;
}

static const struct kernel_param_ops venclog_ops = { .get = venclog_get };
module_param_cb(venclog, &venclog_ops, NULL, 0444);

/* register snapshots: vpu-bit and venc-brige, 16 bit registers every 4 bytes */
extern void __iomem *osm_riu;
#define VPU_BASE	0x345200
#define VPU_LEN		0x800
#define BRG_BASE	0x2c5200
#define BRG_LEN		0x100
static u16 snap[(VPU_LEN + BRG_LEN) / 4];
static bool snap_valid;
/* the banks hang the bus while the VPU clock is off: snapshots only between
 * CreateDevice and DestroyDevice */
static bool venc_on;
static DEFINE_MUTEX(snap_lock);

static void snap_diff(const char *fn, int k)
{
	int n, nv = VPU_LEN / 4;

	mutex_lock(&snap_lock);
	for (n = 0; n < nv + BRG_LEN / 4; n++) {
		u32 base = n < nv ? VPU_BASE : BRG_BASE;
		int r = n < nv ? n : n - nv;
		u16 v = readw(osm_riu + base + r * 4);

		if (snap_valid && v != snap[n])
			pr_info("venc: reg %s#%d %s %03x: %04x -> %04x\n", fn, k,
				n < nv ? "vpu" : "brg", r * 2, snap[n], v);
		snap[n] = v;
	}
	snap_valid = true;
	mutex_unlock(&snap_lock);
}

static bool lowmem_ok(unsigned long v, unsigned long n)
{
	return v >= PAGE_OFFSET && !(v & 3) && v + n < (unsigned long)high_memory;
}

/* irq: log into the ring instead of printk */
static void dump_arg(const char *fn, const char *tag, int i, unsigned long v, bool irq)
{
	u32 buf[0x100];
	int n = 0;

	if (v < PAGE_OFFSET || (v & 3))
		return;
	if (lowmem_ok(v, 4)) {
		u32 sz = *(u32 *)v;

		/* the structures start with their size */
		if (sz >= 8 && sz <= 0x1000 && !(sz & 3) && lowmem_ok(v, sz))
			n = min_t(u32, sz, min(vencmem_max, 0x400)) / 4;
	}
	if (!n && vencmem > 0) {
		int m = min(vencmem, 0x400);

		/* arguments are live objects: lowmem or vmalloc (kernel stacks) */
		if (lowmem_ok(v, m) || is_vmalloc_addr((void *)v))
			n = m / 4;
	}
	if (!n)
		return;
	memcpy(buf, (void *)v, n * 4);
	if (irq || vencring) {
		rdump(fn, tag, i, v, buf, n);
		if (irq)
			return;
	}
	pr_info("venc: %s %s arg%d @%#lx:\n", fn, tag, i, v);
	print_hex_dump(KERN_INFO, "venc:  ", DUMP_PREFIX_OFFSET, 32, 4, buf, n * 4, false);
}

#define DUMP_ARGS(n, tag, irq) do { \
		dump_arg(n, tag, 1, a, irq); dump_arg(n, tag, 2, b, irq); \
		dump_arg(n, tag, 3, c, irq); dump_arg(n, tag, 4, d, irq); \
		dump_arg(n, tag, 5, e, irq); dump_arg(n, tag, 6, f, irq); \
	} while (0)

#define X(E, F, kind) \
	extern long long __vendor_MHAL_##E##_##F(long, long, long, long, long, long); \
	long long MHAL_##E##_##F(long a, long b, long c, long d, long e, long f) \
	{ \
		long long r; \
		int k = atomic_inc_return(&cnt[I_MHAL_##E##_##F]); \
		int lim = (kind == 1) ? venctrace * 4 : venctrace; \
		bool irq = (kind == 2); \
		const char *nm = "MHAL_" #E "_" #F; \
		if (k <= lim) { \
			if (irq || vencring) \
				rlog("%u >%s#%d(%#lx, %#lx, %#lx, %#lx, %#lx, %#lx)\n", \
				     jiffies_to_msecs(jiffies), nm, k, a, b, c, d, e, f); \
			if (!irq) { \
				pr_info("venc: %u >%s#%d(%#lx, %#lx, %#lx, %#lx, %#lx, %#lx)\n", \
					jiffies_to_msecs(jiffies), nm, k, a, b, c, d, e, f); \
				if (kind == 1) \
					pr_info("venc: %s#%d type %#lx\n", nm, k, b); \
			} \
			DUMP_ARGS(nm, "pre", irq); \
		} \
		if (I_MHAL_##E##_##F == I_MHAL_MFE_DestroyDevice || \
		    I_MHAL_##E##_##F == I_MHAL_MHE_DestroyDevice) \
			venc_on = false; \
		if (vencregs && k <= vencregs && !irq && venc_on) snap_diff(nm, k); \
		r = __vendor_MHAL_##E##_##F(a, b, c, d, e, f); \
		if ((I_MHAL_##E##_##F == I_MHAL_MFE_CreateDevice || \
		     I_MHAL_##E##_##F == I_MHAL_MHE_CreateDevice) && !(u32)r) \
			venc_on = true; \
		if (vencregs && k <= vencregs && !irq && venc_on) snap_diff(nm, k); \
		if (k <= lim) { \
			if (irq || vencring) \
				rlog("%u <%s#%d = %#llx\n", jiffies_to_msecs(jiffies), nm, k, r); \
			if (!irq) \
				pr_info("venc: %u <%s#%d = %#llx\n", jiffies_to_msecs(jiffies), nm, k, r); \
			DUMP_ARGS(nm, "post", irq); \
		} \
		return r; \
	} \
	EXPORT_SYMBOL(MHAL_##E##_##F);
VENC_FUNCS
#undef X

static int dump_set(const char *val, const struct kernel_param *kp)
{
	int i;

	for (i = 0; i < NFUNC; i++)
		if (atomic_read(&cnt[i]))
			pr_info("venc: %-34s %d\n", fname[i], atomic_read(&cnt[i]));
	return 0;
}

static const struct kernel_param_ops dump_ops = { .set = dump_set };
module_param_cb(vencdump, &dump_ops, NULL, 0200);
