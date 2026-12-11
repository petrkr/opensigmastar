// SPDX-License-Identifier: GPL-2.0
/*
 * Own VPE backend of osm_pipe (vpe=own): sensor -> VIF -> ISP + 3A -> SCL ports 0..2
 * with the mhal entry points only, no mi_sys / mi_vif / mi_vpe / mi_sensor
 * (docs/MISYS-PLAN.md steps 3 and 4). Port of the hardware-verified
 * experiment E1 (docs/MISYS-PLAN.md 5.3 and 5.4, patches/osm/9902 + 9903):
 *
 *   MHalVpeInit, MHalVpeIspInit                       once per module life
 *   MHal_SNR_*                                         as osm_pipe base_up
 *   MHal_VIF_Init, DevSetConfig, DevEnable, ChnSetConfig, ChnEnable
 *   MHalVpeIspGetIrqNum + request_irq (CheckIrq/ClearIrq)
 *   MHalVpeCreateIspInstance (osm_isp_alloc_table()), IspGetCaps, IspEnableIrq
 *   MHalVpeIspRotationConfig, MHal_VIF_InputMask(0,0), MHalVpeIspInputConfig
 *     (-> MhalCameraOpen: 3A init, IQ file, work queues)
 *   MHalVpeIspAssignMetadataBuffer, osm_isp_load_bin() (needed for AE to move)
 *   cmdq1 (MHAL_CMDQ_GetFreeId + GetSysCmdqService), SCL irq,
 *   MHalVpeCreateSclInstance, SclEnableIrq, SclInputConfig, SclPreCropConfig,
 *   per port SclDmaPortConfig + SclPortSizeConfig, per ISP frame end SclProcess +
 *   SclSetWaitDone + KickOff of cmdq1, a completed frame = SCL irq type 2.
 *
 * Ports: the pipeline base (everything above up to the SCL instance) is brought up by
 * osm_vpe_up() for the first port and down by osm_vpe_down() after the last one; the
 * ports start and stop independently with osm_vpe_port_start() / _stop(). Every port has
 * its own buffer slots; one SCL program per ISP frame carries every port that has a free
 * buffer (the others are disabled for that frame, counted in cnt_pskip) and completes
 * all of them at once (SCL irq type 2, programs run in order).
 *
 * Destination of the SCL (module parameter own_zc=1, default): the vb2 buffers of the
 * front, handed over by osm_vpe_queue() and returned in completion order by
 * osm_vpe_dequeue(); no frame is copied. With own_zc=0 (port 0 only) a ring of NV12
 * buffers (coherent CMA) is the destination and the newest completed one is copied to
 * the V4L2 buffer by osm_vpe_read(). Teardown: SCL, then ISP; no IspDeInit/MHalVpeDeInit.
 *
 * License note: this file is linked into osm_pipe, which uses proprietary mhal
 * symbols, so it uses no GPL-only kernel symbols (no alloc_workqueue,
 * cancel_work_sync, flush_work, dma_alloc_pages, ktime_get): system_wq delayed
 * work, wait queues, spinlocks, request_irq, dma_alloc_coherent and
 * ktime_get_raw_ts64 only.
 */
#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include "osm_compat.h"
#include "osm_isp.h"
#include "osm_isp_alloc.h"
#include "osm_sstar.h"
#include "osm_vpe.h"


static uint own_bufs = 5;
module_param(own_bufs, uint, 0444);
MODULE_PARM_DESC(own_bufs, "vpe=own, own_zc=0: NV12 ring buffers of port 0 (3..8; 2 in flight + 1 being copied + 1 spare = 4, default 5)");
static uint own_zc = 1;
module_param(own_zc, uint, 0444);
MODULE_PARM_DESC(own_zc, "vpe=own: 1 = the SCL writes into the V4L2 buffers (zero-copy, ports 0..2), 0 = own ring + copy (port 0 only)");
static uint own_init = 1;
module_param(own_init, uint, 0444);
MODULE_PARM_DESC(own_init, "vpe=own: call MHalVpeInit/MHalVpeIspInit on the first start (0 after an osm_pipe reload in the same boot: CameraInit runs once per mhal life)");
static uint own_bin_delay_ms = 200;
module_param(own_bin_delay_ms, uint, 0444);
MODULE_PARM_DESC(own_bin_delay_ms, "vpe=own: wait between camera open and the tuning bin (as the E1 prototype)");
static uint own_drain_ms = 1000;
module_param(own_drain_ms, uint, 0444);
MODULE_PARM_DESC(own_drain_ms, "vpe=own: stopping a port waits this long for its queued SCL frames");

/*
 * Counters (read-only module parameters of osm_pipe). The global ones are reset when the
 * pipeline comes up, the per port ones (suffix: none = port 0, 1, 2) when the port starts.
 */
static uint cnt_isp_calls, cnt_isp_start, cnt_isp_end, cnt_isp_other;
static uint cnt_scl_calls, cnt_scl_t1, cnt_scl_t2, cnt_scl_t8, cnt_scl_other, cnt_scl_orphan;
static uint cnt_submitted, cnt_skipped, cnt_failed;
static uint cnt_pframes[3], cnt_pskip[3], cnt_delivered[3], cnt_dropped[3], cnt_timeouts[3];
static ulong cnt_copy_us_max, cnt_copy_us_sum;	/* copy of a frame out of the SCL ring into vb2 */
module_param(cnt_copy_us_max, ulong, 0444);
MODULE_PARM_DESC(cnt_copy_us_max, "longest copy of one frame out of the (write-combined) ring, us");
module_param(cnt_copy_us_sum, ulong, 0444);
MODULE_PARM_DESC(cnt_copy_us_sum, "sum of all copy times, us; average = sum / cnt_delivered");
module_param(cnt_isp_calls, uint, 0444);
module_param(cnt_isp_start, uint, 0444);
MODULE_PARM_DESC(cnt_isp_start, "ISP irq: IspCheckIrq == 4 (frame start [A])");
module_param(cnt_isp_end, uint, 0444);
MODULE_PARM_DESC(cnt_isp_end, "ISP irq: IspCheckIrq == 1 (frame end [A])");
module_param(cnt_isp_other, uint, 0444);
module_param(cnt_scl_calls, uint, 0444);
module_param(cnt_scl_t1, uint, 0444);
MODULE_PARM_DESC(cnt_scl_t1, "SCL irq type 1 (frame start)");
module_param(cnt_scl_t2, uint, 0444);
MODULE_PARM_DESC(cnt_scl_t2, "SCL irq type 2 (frame done)");
module_param(cnt_scl_t8, uint, 0444);
module_param(cnt_scl_other, uint, 0444);
module_param(cnt_scl_orphan, uint, 0444);
MODULE_PARM_DESC(cnt_scl_orphan, "SCL type 2 irqs with no queued frame (must stay 0)");
module_param(cnt_submitted, uint, 0444);
MODULE_PARM_DESC(cnt_submitted, "frames programmed into the SCL (SclProcess + SetWaitDone + KickOff), any port set");
module_param(cnt_skipped, uint, 0444);
MODULE_PARM_DESC(cnt_skipped, "ISP frame ends without a submit although a port runs: 2 frames in flight already or no port has a free buffer");
module_param(cnt_failed, uint, 0444);

#define PORT_CNT(n, desc)							\
	module_param_named(cnt_##n, cnt_##n[0], uint, 0444);			\
	MODULE_PARM_DESC(cnt_##n, desc " (port 0)");				\
	module_param_named(cnt_##n##1, cnt_##n[1], uint, 0444);			\
	MODULE_PARM_DESC(cnt_##n##1, desc " (port 1)");				\
	module_param_named(cnt_##n##2, cnt_##n[2], uint, 0444);			\
	MODULE_PARM_DESC(cnt_##n##2, desc " (port 2)")

PORT_CNT(pframes, "SCL programs that carried this port");
PORT_CNT(pskip, "ISP frame ends where the running port was left out: no free buffer or 2 frames in flight");
PORT_CNT(delivered, "frames delivered by osm_vpe_dequeue() / copied out by osm_vpe_read()");
PORT_CNT(dropped, "completed frames discarded because a newer one was ready (copy path)");
PORT_CNT(timeouts, "osm_vpe_read() / osm_vpe_dequeue() calls that found no frame within 200 ms");

/* vendor entry points: mhal (ISP, VIF, SNR, own SCL) and osm_cmdq */
extern int MHalVpeInit(void *ops);
extern int MHalVpeIspInit(u32 arg);
extern int MHalVpeIspGetIrqNum(u32 *irq);
extern u32 MHalVpeIspCheckIrq(u32 arg);
extern int MHalVpeIspClearIrq(u32 a, u32 b);
extern int MHalVpeCreateIspInstance(const void *alloc, const void *cfg, void **inst);
extern int MHalVpeDestroyIspInstance(void *inst);
extern int MHalVpeIspGetCaps(void *inst, u32 *caps);
extern int MHalVpeIspEnableIrq(u32 a, u32 en);
extern int MHalVpeIspRotationConfig(void *inst, const void *cfg);
extern int MHalVpeIspInputConfig(void *inst, const void *cfg);
extern int MHalVpeIspAssignMetadataBuffer(void *inst, void *buf);
extern int MHalVpeCreateSclInstance(void *alloc, const u32 *cfg, void **ctx);
extern int MHalVpeDestroySclInstance(void *ctx);
extern int MHalVpeSclGetIrqNum(u32 *irq, const u32 *h);
extern int MHalVpeSclEnableIrq(const u32 *h);
extern int MHalVpeSclCheckIrq(const u32 *h);
extern int MHalVpeSclClearIrq(long a, long b);
extern int MHalVpeSclInputConfig(void *ctx, const u32 *cfg);
extern int MHalVpeSclDmaPortConfig(void *ctx, const u32 *cfg);
extern int MHalVpeSclPortSizeConfig(void *ctx, const u32 *cfg);
extern int MHalVpeSclPreCropConfig(void *ctx, const u32 *cfg, u32 size);
extern int MHalVpeSclProcess(void *ctx, void *q, const u32 *buf, int n);
extern int MHalVpeSclSetWaitDone(void *ctx, void *q, int flag);
extern int MHAL_CMDQ_GetFreeId(void);
extern int MHAL_CMDQ_ReleaseId(int id);
extern void *MHAL_CMDQ_GetSysCmdqService(int id, const u32 *desc, u32 force_riu);
extern int MHAL_CMDQ_ReleaseSysCmdqService(int id);
extern int MHal_SNR_SetPlaneMode(u32 pad, u8 on);
extern int MHal_SNR_QueryResCount(u32 pad, u32 *count);
extern int MHal_SNR_GetRes(u32 pad, u8 idx, void *res);
extern int MHal_SNR_SetRes(u32 pad, u8 idx);
extern int MHal_SNR_SetFPS(u32 pad, u32 fps);
extern int MHal_SNR_SetOrien(u32 pad, u8 mirror, u8 flip);
extern int MHal_SNR_GetInfo(u32 pad, void *info);
extern int MHal_SNR_GetPlaneInfo(u32 pad, u32 plane, void *info);
extern int MHal_SNR_SensorEnable(u32 pad);
extern int MHal_SNR_SensorDisable(u32 pad);
extern int MHal_VIF_Init(void);
extern int MHal_VIF_DevSetConfig(u32 dev, const u32 *cfg, void *alloc);
extern int MHal_VIF_DevEnable(u32 dev);
extern int MHal_VIF_DevDisable(u32 dev);
extern int MHal_VIF_ChnSetConfig(u32 chn, const u8 *cfg);
extern int MHal_VIF_ChnEnable(u32 chn);
extern int MHal_VIF_ChnDisable(u32 chn);
extern int MHal_VIF_InputMask(u32 chn, u8 mask);

/* as osm_pipe_main.c base_up */
#define INTF_MIPI		4
#define VIF_WORK_RGB_REALTIME	3
#define PIXFMT_RGB_BAYER	20
#define BAYER_END		12
#define MHAL_PIXEL_BAYER_BASE	0x28
/* the own SCL takes the full 3840x2160 ISP output only (mhal_scl_own.c SCL_IN_W/H) */
#define SENSOR_W		OSM_VPE_IN_W
#define SENSOR_H		OSM_VPE_IN_H

struct snr_res {		/* MHal_SNR_GetRes, 64 bytes */
	u32 w, h, max_fps, min_fps, x, y;
	u32 rest[10];
};

struct snr_pad {		/* MHal_SNR_GetInfo, 80 bytes */
	u32 intf, rsvd[4], input;
	u32 rest[14];
};

struct snr_plane {		/* MHal_SNR_GetPlaneInfo, 72 bytes */
	u16 x, y, w, h;
	u32 pixel, prec, rsvd[2];
	char name[32];
	u32 rest[4];
};

/* SCL output: NV12, stride = width, UV plane right behind the Y plane [E0 SclProcess decode] */
#define NPORTS		3
#define MAX_BUFS	8	/* ring buffers (own_zc=0) */
#define NSLOT		16	/* slots of a port: ring buffers, or vb2 buffers held in zero-copy (queue gives -ENOSPC beyond) */
/* frames programmed ahead: the program of frame N+2 is queued while N runs [E0 (b) item 4] */
#define INFLIGHT	2

/* cmdq1 service table slots (osm_cmdq_drv.c members[]) */
#define CQ_WRITE_DUMMY	4
#define CQ_RESET	13
#define CQ_KICK		15
#define CQ_IDLE		17

/* S_AVAIL: zero-copy buffer given by the front, not programmed yet */
enum slot_state { S_FREE, S_QUEUED, S_DONE, S_READING, S_AVAIL };

struct slot {
	dma_addr_t dma;
	void *virt;
	u32 miu;		/* Y plane */
	u32 uv_miu;		/* UV plane */
	u32 idx;		/* zero-copy: vb2 index */
	u32 seq;		/* completion order, valid in S_DONE */
	u8 state;
};

/* one VPE output port; everything but the mutex is under o.lock */
struct port {
	bool on;		/* started: takes buffers */
	bool stopping;		/* being stopped: no new frames, in-flight ones drain */
	u32 w, h;
	size_t size;		/* ring buffer size, w * h * 3 / 2 */
	struct slot slot[NSLOT];
	uint nbuf, next;	/* ring buffers (own_zc=0), next one to try */
	uint afifo[NSLOT], ahead, na;	/* zero-copy: slots given by the front, in order */
	uint inflight;		/* slots in programmed frames */
	uint ndone, seq;	/* completed slots, completion counter */
	struct mutex rd_lock;	/* one reader at a time, excluded from stop */
};

/* an SCL program: the slot used by each port it carries */
struct frame {
	u8 mask;		/* bit per port */
	u8 slot[NPORTS];
};

static void scl_work(struct work_struct *w);

static struct {
	/* hardware state; the flags say what down() has to undo */
	bool inited;		/* MHalVpeInit/IspInit done (module life) */
	bool snr_on, vif_dev, vif_chn, vif_unmasked, isp_irq_on, isp_irq_en, opened;
	bool up;		/* ports may be started (under lock) */
	void *isp;		/* ISP instance */
	void *meta;
	uint isp_irq;

	/* SCL */
	int cmdq_id;
	bool id_held, svc, scl_made, scl_irq_on, scl_irq_en, hook, stop;
	u32 *iface;		/* cmdq1 function table */
	void *scl;		/* SCL instance */
	u32 h[5];		/* SCL irq handle: zeroed, byte 16 = enable [MISYS-PLAN 5.4 RE 1] */
	uint scl_irq;
	u32 entries[NPORTS * 0x70 / 4];	/* SclProcess argument: 0x70 B per port [E0] */

	spinlock_t lock;	/* ports, fifo, nq (taken in the SCL hardirq) */
	struct port port[NPORTS];
	struct frame fifo[NSLOT];	/* programmed frames in completion order */
	uint fhead, nq;
	wait_queue_head_t wq;
	struct mutex sub_lock;	/* submit, port config, down */
	struct delayed_work work;	/* delay 0 on the system wq; alloc_workqueue is GPL-only */
	atomic_t pending;	/* ISP frame ends the work did not handle yet */
} o = {
	.cmdq_id = -1,
	.work = __DELAYED_WORK_INITIALIZER(o.work, scl_work, 0),
	.lock = __SPIN_LOCK_UNLOCKED(o.lock),
	.wq = __WAIT_QUEUE_HEAD_INITIALIZER(o.wq),
	.sub_lock = __MUTEX_INITIALIZER(o.sub_lock),
	/* one initializer per port: the wait_list must point to its own mutex */
	.port = {
		[0] = { .rd_lock = __MUTEX_INITIALIZER(o.port[0].rd_lock) },
		[1] = { .rd_lock = __MUTEX_INITIALIZER(o.port[1].rd_lock) },
		[2] = { .rd_lock = __MUTEX_INITIALIZER(o.port[2].rd_lock) },
	},
};

#define VND(ret, call) do {			\
	struct osm_entry _e;			\
	osm_enter(&_e);				\
	ret = (call);				\
	osm_leave(&_e);				\
} while (0)

/* MHalVpe* calls return 1 on success [V E0], MHal_SNR_* / MHal_VIF_* 0 */
static int chk(const char *what, int ret, int ok)
{
	if (ret != ok) {
		pr_err("osm_pipe: own VPE: %s failed: %d\n", what, ret);
		return -EIO;
	}
	return 0;
}

#define STEP_V(what, call) do {			\
	int _r;					\
	VND(_r, call);				\
	ret = chk(what, _r, 1);			\
	if (ret)				\
		goto fail;			\
} while (0)

#define STEP_0(what, call) do {			\
	int _r;					\
	VND(_r, call);				\
	ret = chk(what, _r, 0);			\
	if (ret)				\
		goto fail;			\
} while (0)

static long cq_call(int slot, long a)
{
	return ((long (*)(void *, long))o.iface[slot])(o.iface, a);
}

/* ISP interrupt: as mi_vpe's handler (CheckIrq, ClearIrq on a nonzero result) [E0 (b), E1] */
static irqreturn_t isp_isr(int irq, void *dev)
{
	struct osm_entry e;
	u32 r;

	osm_enter(&e);
	r = MHalVpeIspCheckIrq(1);
	if (r)
		MHalVpeIspClearIrq(1, 0);
	osm_leave(&e);

	cnt_isp_calls++;
	if (r == 4) {
		cnt_isp_start++;
	} else if (r == 1) {
		cnt_isp_end++;
		/* per frame after the end burst [E0 (b) item 3] */
		if (READ_ONCE(o.hook)) {
			atomic_inc(&o.pending);
			schedule_delayed_work(&o.work, 0);
		}
	} else if (r) {
		cnt_isp_other++;
	}
	return IRQ_HANDLED;
}

/*
 * SCL interrupt: mi_vpe's MainSclIsr reduced to CheckIrq/ClearIrq. Return bits:
 * 1 = frame start, 2 = frame done, 8 [mhal_scl_own.c, E0 (b)]. A done irq completes
 * the oldest programmed frame, i.e. one slot of every port it carries (one program
 * per frame, executed in order [A]).
 */
static irqreturn_t scl_isr(int irq, void *dev)
{
	struct osm_entry e;
	int r;

	osm_enter(&e);
	r = MHalVpeSclCheckIrq(o.h);
	if (r)
		MHalVpeSclClearIrq(0xa0, 1);	/* E0 (b) item 1 */
	osm_leave(&e);

	cnt_scl_calls++;
	if (r & 1)
		cnt_scl_t1++;
	if (r & 8)
		cnt_scl_t8++;
	if (r & ~0xb)
		cnt_scl_other++;
	if (r & 2) {
		cnt_scl_t2++;
		spin_lock(&o.lock);
		if (o.nq) {
			struct frame *f = &o.fifo[o.fhead];
			uint i;

			o.fhead = (o.fhead + 1) % NSLOT;
			o.nq--;
			for (i = 0; i < NPORTS; i++) {
				struct port *pt = &o.port[i];
				struct slot *s = &pt->slot[f->slot[i]];

				if (!(f->mask & BIT(i)))
					continue;
				s->state = S_DONE;
				s->seq = ++pt->seq;
				pt->ndone++;
				pt->inflight--;
			}
			spin_unlock(&o.lock);
			wake_up(&o.wq);
		} else {
			cnt_scl_orphan++;
			spin_unlock(&o.lock);
		}
	}
	return IRQ_HANDLED;
}

/* o.lock held: next buffer of the port to program (not yet marked queued), or NULL */
static struct slot *pick(struct port *pt)
{
	uint i, n;

	if (own_zc) {
		struct slot *s;

		if (!pt->na)
			return NULL;
		s = &pt->slot[pt->afifo[pt->ahead]];
		pt->ahead = (pt->ahead + 1) % NSLOT;
		pt->na--;
		return s;
	}
	for (i = 0; i < pt->nbuf; i++) {
		n = (pt->next + i) % pt->nbuf;
		if (pt->slot[n].state == S_FREE) {
			pt->next = (n + 1) % pt->nbuf;
			return &pt->slot[n];
		}
	}
	return NULL;
}

/* o.lock held: take a picked slot back (nothing was programmed or the engine was reset) */
static void unpick(struct port *pt, struct slot *s)
{
	if (own_zc) {
		s->state = S_AVAIL;
		pt->ahead = (pt->ahead + NSLOT - 1) % NSLOT;
		pt->afifo[pt->ahead] = s - pt->slot;
		pt->na++;
	} else {
		s->state = S_FREE;
	}
	pt->inflight--;
}

/* o.lock held: drop the newest programmed frame (it never ran) */
static void drop_newest(void)
{
	struct frame *f;
	uint i;

	if (!o.nq)
		return;
	f = &o.fifo[(o.fhead + o.nq - 1) % NSLOT];
	for (i = 0; i < NPORTS; i++)
		if (f->mask & BIT(i))
			unpick(&o.port[i], &o.port[i].slot[f->slot[i]]);
	o.nq--;
}

/*
 * SclProcess + SetWaitDone for one frame, then KickOff (nobody else kicks cmdq1: MISYS-PLAN
 * 5.4 RE 3). The frame carries every running port that has a free buffer (zero-copy: the
 * oldest one given by the front); the others are disabled for it (enable byte 0, buffer
 * untouched). Nothing is programmed while INFLIGHT frames are queued or no port has a buffer.
 * isp: called for an ISP frame end (counts the skips). May sleep (cmdq ring wait): task
 * context only.
 */
static int scl_submit(bool isp)
{
	u32 *en = o.entries;
	struct frame f = {};
	unsigned long fl;
	uint i, running = 0;
	int r, ret = 0;

	mutex_lock(&o.sub_lock);
	if (o.stop)
		goto out;
	spin_lock_irqsave(&o.lock, fl);
	for (i = 0; i < NPORTS; i++) {
		struct port *pt = &o.port[i];
		struct slot *s;

		if (!pt->on || pt->stopping)
			continue;
		running++;
		s = o.nq < INFLIGHT ? pick(pt) : NULL;
		if (!s) {
			if (isp)
				cnt_pskip[i]++;
			continue;
		}
		s->state = S_QUEUED;
		pt->inflight++;
		f.mask |= BIT(i);
		f.slot[i] = s - pt->slot;
	}
	if (f.mask) {
		o.fifo[(o.fhead + o.nq) % NSLOT] = f;
		o.nq++;
	}
	spin_unlock_irqrestore(&o.lock, fl);
	if (!f.mask) {
		if (isp && running)
			cnt_skipped++;
		goto out;
	}
	memset(en, 0, sizeof(o.entries));
	/* entry layout: MISYS-PLAN 5.4 step 6 (E0 SclProcess decode); port 1, 2 [A]: same, at +0x70, +0xe0 */
	for (i = 0; i < NPORTS; i++) {
		struct port *pt = &o.port[i];
		struct slot *s = &pt->slot[f.slot[i]];
		u32 *e = en + i * 0x70 / 4;
		u32 ysz = pt->w * pt->h;

		if (!(f.mask & BIT(i)))
			continue;		/* disabled for this frame */
		*(u64 *)&e[0x00 / 4] = s->miu;
		*(u64 *)&e[0x08 / 4] = s->uv_miu;
		e[0x18 / 4] = pt->w;			/* strides */
		e[0x1c / 4] = pt->w;
		*(u64 *)&e[0x30 / 4] = (u64)s->miu + ysz - 1;	/* last bytes */
		*(u64 *)&e[0x38 / 4] = (u64)s->uv_miu + ysz / 2 - 1;
		*(u64 *)&e[0x48 / 4] = s->miu;
		*(u64 *)&e[0x50 / 4] = s->uv_miu;
		e[0x60 / 4] = (u32)f.slot[i] << 16 | pt->h;
		e[0x68 / 4] = 1;			/* port enable */
	}
	VND(r, MHalVpeSclProcess(o.scl, o.iface, en, 1));
	if (r != 1) {
		pr_err_ratelimited("osm_pipe: own VPE: SclProcess failed: %d (ports %#x)\n", r, f.mask);
		goto bad;
	}
	VND(r, MHalVpeSclSetWaitDone(o.scl, o.iface, 1));
	if (r != 1) {
		pr_err_ratelimited("osm_pipe: own VPE: SclSetWaitDone failed: %d\n", r);
		goto bad;
	}
	r = cq_call(CQ_KICK, 0);
	if (r < 0) {
		pr_err_ratelimited("osm_pipe: own VPE: cmdq1 KickOff failed: %d\n", r);
		goto bad;
	}
	cnt_submitted++;
	for (i = 0; i < NPORTS; i++)
		if (f.mask & BIT(i))
			cnt_pframes[i]++;
	goto out;
bad:
	/* the frame is taken back; Process fails before anything is queued [mhal_scl_own.c] */
	spin_lock_irqsave(&o.lock, fl);
	drop_newest();
	spin_unlock_irqrestore(&o.lock, fl);
	wake_up(&o.wq);		/* a port being stopped waits for its frames */
	cnt_failed++;
	ret = -EIO;
out:
	mutex_unlock(&o.sub_lock);
	return ret;
}

static void scl_work(struct work_struct *w)
{
	while (atomic_dec_if_positive(&o.pending) >= 0)
		scl_submit(true);
}

/* free the ring buffers of a port (quiet hardware) and forget its slots */
static void port_free(struct port *pt)
{
	uint i;

	for (i = 0; i < NSLOT; i++) {
		if (pt->slot[i].virt)
			dma_free_coherent(osm_msys_device(), pt->size, pt->slot[i].virt, pt->slot[i].dma);
		pt->slot[i].virt = NULL;
		pt->slot[i].state = S_FREE;
	}
	pt->nbuf = pt->ahead = pt->na = 0;
}

/* teardown, also the error path of scl_up(); no-op for what was never set up */
static void scl_down(void)
{
	unsigned long end, fl;
	uint i;
	int r;

	/* stop the producer: no new work from the ISP ISR, finish what is queued */
	WRITE_ONCE(o.hook, false);
	if (o.isp_irq_on)
		synchronize_irq(o.isp_irq);
	cancel_delayed_work_sync(&o.work);
	mutex_lock(&o.sub_lock);
	o.stop = true;

	/* wait (bounded) until the programmed frames completed and the engine is idle */
	if (o.svc && o.scl) {
		u8 idle = 0;

		end = jiffies + msecs_to_jiffies(own_drain_ms);
		while (time_before(jiffies, end)) {
			idle = 0;
			((long (*)(void *, u8 *))o.iface[CQ_IDLE])(o.iface, &idle);
			if (idle && !READ_ONCE(o.nq))
				break;
			msleep(10);
		}
		pr_info("osm_pipe: own VPE: scl drain: submitted %u done %u queued %u idle %u\n",
			cnt_submitted, cnt_scl_t2, o.nq, idle);
		if (!idle || o.nq) {
			pr_warn("osm_pipe: own VPE: scl drain timed out, ResetEngine on cmdq1\n");
			cq_call(CQ_RESET, 0);
			msleep(100);	/* a DMA already running writes into the buffers for at most a frame */
		}
	}
	mutex_unlock(&o.sub_lock);
	if (o.scl_made) {
		VND(r, MHalVpeDestroySclInstance(o.scl));	/* masks the SCL IRQs [mhal_scl_own.c] */
		pr_debug("osm_pipe: own VPE: DestroySclInstance %d\n", r);
		o.scl_made = false;
		o.scl = NULL;
	}
	if (o.scl_irq_en) {
		((u8 *)o.h)[16] = 0;	/* as DestroySclInst at refcount 0 [MISYS-PLAN 5.4 RE 5] */
		VND(r, MHalVpeSclEnableIrq(o.h));
		pr_debug("osm_pipe: own VPE: SclEnableIrq(off) %d\n", r);
		o.scl_irq_en = false;
	}
	if (o.scl_irq_on) {
		free_irq(o.scl_irq, &o.h);
		o.scl_irq_on = false;
	}
	/* the device is quiet; ports still on (module exit) are forgotten, their buffers are the front's */
	spin_lock_irqsave(&o.lock, fl);
	o.nq = o.fhead = 0;
	for (i = 0; i < NPORTS; i++) {
		struct port *pt = &o.port[i];

		pt->on = pt->stopping = false;
		pt->inflight = pt->ndone = 0;
	}
	spin_unlock_irqrestore(&o.lock, fl);
	for (i = 0; i < NPORTS; i++)
		port_free(&o.port[i]);
	if (o.svc) {
		r = MHAL_CMDQ_ReleaseSysCmdqService(o.cmdq_id);
		pr_debug("osm_pipe: own VPE: ReleaseSysCmdqService(%d) %d\n", o.cmdq_id, r);
		o.svc = false;
		o.iface = NULL;
	}
	if (o.id_held) {
		MHAL_CMDQ_ReleaseId(o.cmdq_id);
		o.id_held = false;
		o.cmdq_id = -1;
	}
}

/*
 * The ISP runs: cmdq1, SCL irq and instance, input and crop. The ports are configured when
 * they start; frames are programmed once a port has buffers [E0 (b) item 4: two ahead].
 */
static int scl_up(void)
{
	/* cfg of CreateSclInstance as traced: {0, h<<16|w of the sensor, BayerID 3, 0, 0x107} [E0 #6] */
	u32 ccfg[8] = { 0, SENSOR_H << 16 | SENSOR_W, 3, 0, 0x107 };
	u32 icfg[16] = {};			/* SclInputConfig: ignored by own code [E0 #15] */
	u8 pcfg[0x20] = {};			/* PreCrop [E0 #18] */
	u32 desc[2] = { 200000, 4 };		/* ring 200000 B, u16 align 4 at +4 [MISYS-PLAN 5.4 RE 2] */
	int ret;

	atomic_set(&o.pending, 0);
	o.stop = false;
	o.nq = o.fhead = 0;

	/* 1. cmdq1 as mi_sys MI_SYS_IMPL_GetCMDQ: GetFreeId, desc {200000, 4}, force_riu 0, then
	 * WriteDummyReg(0) + KickOff (fence init) [MISYS-PLAN 5.4 RE 2] */
	o.cmdq_id = MHAL_CMDQ_GetFreeId();
	if (o.cmdq_id < 0) {
		pr_err("osm_pipe: own VPE: cmdq GetFreeId failed %d\n", o.cmdq_id);
		o.cmdq_id = -1;
		return -EBUSY;
	}
	o.id_held = true;
	o.iface = MHAL_CMDQ_GetSysCmdqService(o.cmdq_id, desc, 0);
	if (!o.iface) {
		pr_err("osm_pipe: own VPE: cmdq GetSysCmdqService(%d) failed\n", o.cmdq_id);
		ret = -EIO;
		goto fail;
	}
	o.svc = true;
	if (cq_call(CQ_WRITE_DUMMY, 0) < 0 || cq_call(CQ_KICK, 0) < 0) {
		pr_err("osm_pipe: own VPE: cmdq1 fence init failed\n");
		ret = -EIO;
		goto fail;
	}

	/* 2. SCL IRQ handle: zeroed, byte 16 = enable [RE 1]; irq number from SclGetIrqNum */
	memset(o.h, 0, sizeof(o.h));
	STEP_V("SclGetIrqNum", MHalVpeSclGetIrqNum(&o.scl_irq, o.h));
	ret = request_irq(o.scl_irq, scl_isr, IRQF_SHARED, "osm_pipe scl", &o.h);
	if (ret) {
		pr_err("osm_pipe: own VPE: request_irq(scl %u) failed %d\n", o.scl_irq, ret);
		goto fail;
	}
	o.scl_irq_on = true;

	/* 3. instance (alloc NULL: ignored by own code [5.4 step 3]), irq enable */
	STEP_V("CreateSclInstance", MHalVpeCreateSclInstance(NULL, ccfg, &o.scl));
	o.scl_made = true;
	((u8 *)o.h)[16] = 1;
	STEP_V("SclEnableIrq", MHalVpeSclEnableIrq(o.h));
	o.scl_irq_en = true;

	/* 4. input and the full-frame crop [E0 #15, #18]; the ports follow in osm_vpe_port_start() */
	STEP_V("SclInputConfig", MHalVpeSclInputConfig(o.scl, icfg));
	pcfg[4] = 1;				/* enable */
	*(u16 *)&pcfg[6] = 0;			/* x */
	*(u16 *)&pcfg[8] = 0;			/* y */
	*(u16 *)&pcfg[0xa] = SENSOR_W;		/* w */
	*(u16 *)&pcfg[0xc] = SENSOR_H;		/* h */
	STEP_V("SclPreCropConfig", MHalVpeSclPreCropConfig(o.scl, (u32 *)pcfg, SENSOR_H << 16 | SENSOR_W));

	WRITE_ONCE(o.hook, true);
	return 0;
fail:
	scl_down();
	return ret < 0 ? ret : -EIO;
}

/* ---- ISP + sensor + VIF ---- */

static u32 snr_pad_id;

static void isp_down(void)
{
	int r;

	if (o.vif_unmasked) {
		VND(r, MHal_VIF_InputMask(0, 1));
		o.vif_unmasked = false;
	}
	if (o.isp) {
		/* reaches MhalCameraClose [V disasm 0x3392c]; also after a failed open (E1 destroy_failed=1) */
		VND(r, MHalVpeDestroyIspInstance(o.isp));
		pr_debug("osm_pipe: own VPE: DestroyIspInstance %d\n", r);
	}
	o.isp = NULL;
	o.opened = false;
	if (o.isp_irq_en) {
		VND(r, MHalVpeIspEnableIrq(1, 0));
		o.isp_irq_en = false;
	}
	if (o.isp_irq_on) {
		free_irq(o.isp_irq, &o);
		o.isp_irq_on = false;
	}
	if (o.snr_on) {
		VND(r, MHal_SNR_SensorDisable(snr_pad_id));
		o.snr_on = false;
	}
	if (o.vif_chn) {
		VND(r, MHal_VIF_ChnDisable(0));
		o.vif_chn = false;
	}
	if (o.vif_dev) {
		VND(r, MHal_VIF_DevDisable(0));
		o.vif_dev = false;
	}
	if (o.meta) {
		free_pages((unsigned long)o.meta, 1);
		o.meta = NULL;
	}
}

int osm_vpe_up(u32 snr, const char *isp_bin, u32 fps)
{
	struct {
		struct snr_pad pad;
		struct snr_plane plane;
		struct snr_res res;
		u32 vif_dev[13];
		u8 vif_chn[0x40];
		u32 isp_cfg[12];
		u32 inst_cfg[5];
		u32 rot[4];
	} *sc;
	u32 count = 0, i, pixfmt, caps = 0, off, bayer;
	int idx = -1, ret, r;
	unsigned long fl;

	sc = kzalloc(sizeof(*sc), GFP_KERNEL);
	if (!sc)
		return -ENOMEM;
	snr_pad_id = snr;
	cnt_isp_calls = cnt_isp_start = cnt_isp_end = cnt_isp_other = 0;
	cnt_scl_calls = cnt_scl_t1 = cnt_scl_t2 = cnt_scl_t8 = cnt_scl_other = cnt_scl_orphan = 0;
	cnt_submitted = cnt_skipped = cnt_failed = 0;
	memset(cnt_pframes, 0, sizeof(cnt_pframes));
	memset(cnt_pskip, 0, sizeof(cnt_pskip));
	memset(cnt_delivered, 0, sizeof(cnt_delivered));
	memset(cnt_dropped, 0, sizeof(cnt_dropped));
	memset(cnt_timeouts, 0, sizeof(cnt_timeouts));
	cnt_copy_us_max = cnt_copy_us_sum = 0;

	if (!o.inited && own_init) {
		STEP_V("MHalVpeInit", MHalVpeInit(NULL));	/* args ignored [V disasm] */
		STEP_V("MHalVpeIspInit", MHalVpeIspInit(1));
	}
	o.inited = true;

	/* sensor: osm_pipe base_up (E0 #5). The own SCL takes 3840x2160 only, so that mode is picked */
	STEP_0("SNR SetPlaneMode", MHal_SNR_SetPlaneMode(snr, 0));
	STEP_0("SNR QueryResCount", MHal_SNR_QueryResCount(snr, &count));
	for (i = 0; i < count; i++) {
		STEP_0("SNR GetRes", MHal_SNR_GetRes(snr, i, &sc->res));
		if (sc->res.w >= SENSOR_W && sc->res.h >= SENSOR_H && sc->res.max_fps >= fps) {
			idx = i;
			break;
		}
	}
	if (idx < 0) {
		pr_err("osm_pipe: own VPE: no sensor mode for %ux%u@%u\n", SENSOR_W, SENSOR_H, fps);
		ret = -EINVAL;
		goto fail;
	}
	STEP_0("SNR SetRes", MHal_SNR_SetRes(snr, idx));
	STEP_0("SNR SetFPS", MHal_SNR_SetFPS(snr, fps));
	STEP_0("SNR SetOrien", MHal_SNR_SetOrien(snr, 0, 0));
	STEP_0("SNR GetInfo", MHal_SNR_GetInfo(snr, &sc->pad));
	STEP_0("SNR GetPlaneInfo", MHal_SNR_GetPlaneInfo(snr, 0, &sc->plane));
	if (sc->plane.w != SENSOR_W || sc->plane.h != SENSOR_H) {
		pr_err("osm_pipe: own VPE: sensor plane %ux%u, the own SCL needs %ux%u\n",
		       sc->plane.w, sc->plane.h, SENSOR_W, SENSOR_H);
		ret = -EINVAL;
		goto fail;
	}
	STEP_0("SNR SensorEnable", MHal_SNR_SensorEnable(snr));
	o.snr_on = true;

	off = sc->plane.pixel - MHAL_PIXEL_BAYER_BASE;
	bayer = off < BAYER_END ? off : BAYER_END;
	pixfmt = PIXFMT_RGB_BAYER + sc->plane.prec * BAYER_END + bayer;
	pr_info("osm_pipe: own VPE: sensor %.32s %ux%u bayer %u prec %u\n", sc->plane.name,
		sc->plane.w, sc->plane.h, bayer, sc->plane.prec);

	/*
	 * VIF as mi_vif does for SetDevAttr/EnableDev/SetChnPortAttr/EnableChnPort (mhal_vif_own.c):
	 * DevSetConfig words 0..2 = intf, work, hdr; ChnSetConfig x, y, w, h (u16) @0, pixel
	 * format @0x10, bit depth @0x14.
	 */
	STEP_0("VIF Init", MHal_VIF_Init());
	sc->vif_dev[0] = INTF_MIPI;
	sc->vif_dev[1] = VIF_WORK_RGB_REALTIME;
	sc->vif_dev[2] = 0;
	STEP_0("VIF DevSetConfig", MHal_VIF_DevSetConfig(0, sc->vif_dev, NULL));
	STEP_0("VIF DevEnable", MHal_VIF_DevEnable(0));
	o.vif_dev = true;
	*(u16 *)&sc->vif_chn[0] = sc->plane.x;
	*(u16 *)&sc->vif_chn[2] = sc->plane.y;
	*(u16 *)&sc->vif_chn[4] = sc->plane.w;
	*(u16 *)&sc->vif_chn[6] = sc->plane.h;
	*(u32 *)&sc->vif_chn[0x10] = pixfmt;
	*(u32 *)&sc->vif_chn[0x14] = sc->plane.prec;
	STEP_0("VIF ChnSetConfig", MHal_VIF_ChnSetConfig(0, sc->vif_chn));
	STEP_0("VIF ChnEnable", MHal_VIF_ChnEnable(0));	/* input still masked by MHal_VIF_Init */
	o.vif_chn = true;

	/* ISP IRQ live before the first IspInputConfig: ISP IRQs fire inside MhalCameraOpen [V E0 #14] */
	STEP_V("IspGetIrqNum", MHalVpeIspGetIrqNum(&o.isp_irq));
	ret = request_irq(o.isp_irq, isp_isr, IRQF_SHARED, "osm_pipe isp", &o);
	if (ret) {
		pr_err("osm_pipe: own VPE: request_irq(%u) failed %d\n", o.isp_irq, ret);
		goto fail;
	}
	o.isp_irq_on = true;

	/* E0 #8..#10 */
	sc->inst_cfg[0] = 0;	/* channel */
	sc->inst_cfg[1] = 1;
	STEP_V("CreateIspInstance", MHalVpeCreateIspInstance(osm_isp_alloc_table(), sc->inst_cfg, &o.isp));
	VND(r, MHalVpeIspGetCaps(o.isp, &caps));	/* optional, writes 0x1b00 */
	STEP_V("IspEnableIrq(1,1)", MHalVpeIspEnableIrq(1, 1));
	o.isp_irq_en = true;

	/*
	 * E0 #11/#12: rotation 0, then the input config. cfg word map: MISYS-PLAN 5.1 (disasm of
	 * MHalVpeIspInputConfig 0x34334 and mi_vpe 0xd512..0xd558); w0..w9 verified on HW.
	 */
	sc->rot[0] = 0;
	STEP_V("IspRotationConfig", MHalVpeIspRotationConfig(o.isp, sc->rot));
	sc->isp_cfg[0] = 0;			/* intype, not read by mhal */
	sc->isp_cfg[1] = sc->plane.pixel;	/* ePixFmt -> inst+0x14 (0x2b) */
	sc->isp_cfg[2] = sc->plane.prec;	/* dataPre -> inst+0x18 (1) */
	sc->isp_cfg[3] = 0;			/* not read */
	sc->isp_cfg[4] = sc->plane.w;		/* inst+0x08 */
	sc->isp_cfg[5] = sc->plane.h;		/* inst+0x0c */
	sc->isp_cfg[6] = 3;			/* eInput -> inst+0x10; 0 = error; 3 = realtime */
	sc->isp_cfg[7] = 0;			/* eHDRMode (none) */
	sc->isp_cfg[8] = 1;			/* 3DNR -> inst+0x38 */
	sc->isp_cfg[9] = 0;			/* FBC off */
	sc->isp_cfg[10] = 0;			/* inst+0x9c, non-HDR [A, mi_vpe disasm d34a/d49a] */
	sc->isp_cfg[11] = 0xff;			/* inst+0xa0 = (v == 1), non-HDR [A] */
	VND(r, MHal_VIF_InputMask(0, 0));	/* unmask before IspInputConfig (E1 unmask=1, verified) */
	o.vif_unmasked = true;
	VND(r, MHalVpeIspInputConfig(o.isp, sc->isp_cfg));
	ret = chk("IspInputConfig (MhalCameraOpen)", r, 1);
	if (ret)
		goto fail;
	o.opened = true;

	/* >= 0x1b00 B (IspGetCaps), page aligned kernel buffer like mi_vpe's; once, as E1 */
	o.meta = (void *)__get_free_pages(GFP_KERNEL | __GFP_ZERO, 1);
	if (!o.meta) {
		ret = -ENOMEM;
		goto fail;
	}
	VND(r, MHalVpeIspAssignMetadataBuffer(o.isp, o.meta));
	if (isp_bin && isp_bin[0]) {
		/* AE does not move without the bin, and it must come after the camera opened [E1 5.3] */
		msleep(own_bin_delay_ms);
		r = osm_isp_load_bin(0, isp_bin);
		if (r)
			pr_warn("osm_pipe: ISP bin %s: %d\n", isp_bin, r);
	}

	ret = scl_up();
	if (ret)
		goto fail;
	spin_lock_irqsave(&o.lock, fl);
	o.up = true;
	spin_unlock_irqrestore(&o.lock, fl);
	kfree(sc);
	return 0;
fail:
	isp_down();
	kfree(sc);
	return ret < 0 ? ret : -EIO;
}

void osm_vpe_down(void)
{
	unsigned long fl;
	uint i;

	spin_lock_irqsave(&o.lock, fl);
	o.up = false;
	spin_unlock_irqrestore(&o.lock, fl);
	wake_up(&o.wq);
	for (i = 0; i < NPORTS; i++)
		mutex_lock(&o.port[i].rd_lock);		/* readers are out of the ports */
	scl_down();
	isp_down();
	for (i = NPORTS; i-- > 0;)
		mutex_unlock(&o.port[i].rd_lock);
	pr_info("osm_pipe: own VPE: down: isp start %u end %u | scl t1 %u t2 %u | submitted %u skipped %u failed %u | delivered %u/%u/%u dropped %u/%u/%u | copy us max %lu avg %lu\n",
		cnt_isp_start, cnt_isp_end, cnt_scl_t1, cnt_scl_t2, cnt_submitted, cnt_skipped,
		cnt_failed, cnt_delivered[0], cnt_delivered[1], cnt_delivered[2], cnt_dropped[0],
		cnt_dropped[1], cnt_dropped[2], cnt_copy_us_max,
		cnt_delivered[0] ? cnt_copy_us_sum / cnt_delivered[0] : 0);
}

/*
 * Start a port of the running pipeline: w x h NV12, stride = width. The size must be valid
 * for the own SCL (even, 1:1 or at most 6:1 down-scale of 3840x2160, and for port 2 behind
 * a running port 1 a down-scale of port 1; osm_pipe checks this, mhal_scl_own.c refuses
 * the frames of a violation). Zero-copy: buffers come with osm_vpe_queue(). Copy path
 * (own_zc=0): port 0 only, the ring is allocated here and primed.
 * -ENODEV (pipeline down), -EBUSY (port started), -EOPNOTSUPP (own_zc=0, port > 0),
 * -EINVAL (bad port, own_bufs or size), -ENOMEM.
 */
int osm_vpe_port_start(u32 port, u32 w, u32 h)
{
	u32 dcfg[2] = { port, 0xb };			/* NV12 [A: E0 (d), mhal_scl_own.c] */
	u32 scfg[2] = { port, h << 16 | w };
	struct port *pt;
	unsigned long fl;
	size_t size = (size_t)w * h * 3 / 2;
	uint i, n = 0;
	int ret = 0, r;

	if (port >= NPORTS || !w || !h)
		return -EINVAL;
	if (!own_zc && port)
		return -EOPNOTSUPP;
	if (!own_zc && (own_bufs < 3 || own_bufs > MAX_BUFS)) {
		pr_err("osm_pipe: own_bufs must be 3..%d\n", MAX_BUFS);
		return -EINVAL;
	}
	pt = &o.port[port];
	mutex_lock(&pt->rd_lock);
	mutex_lock(&o.sub_lock);
	spin_lock_irqsave(&o.lock, fl);
	if (!o.up)
		ret = -ENODEV;
	else if (pt->on)
		ret = -EBUSY;
	spin_unlock_irqrestore(&o.lock, fl);
	if (ret)
		goto out;

	/* ring: coherent CMA (write-combined), MIU address as osm_e1 / isp_alloc.c; none in zero-copy */
	pt->size = size;
	for (i = 0; i < (own_zc ? 0 : own_bufs); i++) {
		struct slot *s = &pt->slot[i];

		s->virt = dma_alloc_coherent(osm_msys_device(), size, &s->dma, GFP_KERNEL);
		if (!s->virt) {
			pr_err("osm_pipe: own VPE: frame buffer %u (%zu B) alloc failed\n", i, size);
			ret = -ENOMEM;
			goto free;
		}
		s->miu = (u32)Chip_Phys_to_MIU(s->dma);
		s->uv_miu = s->miu + w * h;
		s->state = S_FREE;
		n++;
	}
	/* port setup as the vendor does for a port enabled while streaming (args [A]); the SCL code
	 * only keeps them until the next SclProcess, frames already programmed are not affected */
	VND(r, MHalVpeSclDmaPortConfig(o.scl, dcfg));
	if (r == 1)
		VND(r, MHalVpeSclPortSizeConfig(o.scl, scfg));
	if (r != 1) {
		pr_err("osm_pipe: own VPE: port %u %ux%u refused by the SCL: %d\n", port, w, h, r);
		ret = -EINVAL;
		goto free;
	}
	spin_lock_irqsave(&o.lock, fl);
	pt->w = w;
	pt->h = h;
	pt->nbuf = n;
	pt->next = pt->ahead = pt->na = 0;
	pt->inflight = pt->ndone = pt->seq = 0;
	pt->stopping = false;
	pt->on = true;
	cnt_pframes[port] = cnt_pskip[port] = cnt_delivered[port] = 0;
	cnt_dropped[port] = cnt_timeouts[port] = 0;
	if (!port)
		cnt_copy_us_max = cnt_copy_us_sum = 0;
	spin_unlock_irqrestore(&o.lock, fl);
	mutex_unlock(&o.sub_lock);
	/* copy path: two sets before the first end burst [E0 (b) item 4]; zero-copy primes in osm_vpe_queue() */
	for (i = 0; i < (own_zc ? 0 : INFLIGHT); i++)
		scl_submit(false);
	mutex_unlock(&pt->rd_lock);
	return 0;
free:
	port_free(pt);
out:
	mutex_unlock(&o.sub_lock);
	mutex_unlock(&pt->rd_lock);
	return ret;
}

/*
 * Stop a port: no new frame carries it, its programmed frames complete (the others keep
 * running), then its buffers are released. Buffers of the front still held are forgotten:
 * the SCL does not write them any more. A frame that does not complete within own_drain_ms
 * means the engine is stuck: cmdq1 is reset, the frames of all ports are taken back.
 */
void osm_vpe_port_stop(u32 port)
{
	struct port *pt;
	unsigned long fl;
	uint i;

	if (port >= NPORTS)
		return;
	pt = &o.port[port];
	mutex_lock(&pt->rd_lock);
	spin_lock_irqsave(&o.lock, fl);
	if (!pt->on) {
		spin_unlock_irqrestore(&o.lock, fl);
		goto out;
	}
	pt->stopping = true;
	spin_unlock_irqrestore(&o.lock, fl);
	wait_event_timeout(o.wq, !READ_ONCE(pt->inflight), msecs_to_jiffies(own_drain_ms));
	if (READ_ONCE(pt->inflight)) {
		pr_warn("osm_pipe: own VPE: port %u drain timed out, ResetEngine on cmdq1\n", port);
		mutex_lock(&o.sub_lock);
		if (o.svc) {
			cq_call(CQ_RESET, 0);
			msleep(100);	/* a DMA already running writes into the buffers for at most a frame */
		}
		spin_lock_irqsave(&o.lock, fl);
		while (o.nq)
			drop_newest();
		o.fhead = 0;
		spin_unlock_irqrestore(&o.lock, fl);
		mutex_unlock(&o.sub_lock);
	}
	spin_lock_irqsave(&o.lock, fl);
	pt->on = pt->stopping = false;
	pt->ndone = pt->inflight = 0;
	for (i = 0; i < NSLOT; i++)
		pt->slot[i].state = S_FREE;
	pt->ahead = pt->na = 0;
	spin_unlock_irqrestore(&o.lock, fl);
	port_free(pt);
	pr_info("osm_pipe: own VPE: port %u down: frames %u skipped %u delivered %u dropped %u timeouts %u\n",
		port, cnt_pframes[port], cnt_pskip[port], cnt_delivered[port], cnt_dropped[port],
		cnt_timeouts[port]);
out:
	mutex_unlock(&pt->rd_lock);
}

/* zero-copy: take a buffer of the front (its planes are bus addresses) and program it if the SCL has room */
int osm_vpe_queue(u32 port, u32 idx, u64 y_dma, u64 uv_dma)
{
	struct port *pt;
	struct slot *s = NULL;
	unsigned long fl;
	uint i;
	int ret = 0;

	if (port >= NPORTS)
		return -EINVAL;
	if (!own_zc)
		return -EOPNOTSUPP;
	pt = &o.port[port];
	mutex_lock(&pt->rd_lock);		/* excludes stop */
	spin_lock_irqsave(&o.lock, fl);
	if (!o.up || !pt->on || pt->stopping) {
		ret = -ENODEV;
		goto unlock;
	}
	for (i = 0; i < NSLOT; i++) {
		if (pt->slot[i].state == S_FREE) {
			if (!s)
				s = &pt->slot[i];
		} else if (pt->slot[i].idx == idx) {
			ret = -EBUSY;
			goto unlock;
		}
	}
	if (!s) {
		ret = -ENOSPC;
		goto unlock;
	}
	s->idx = idx;
	s->miu = (u32)Chip_Phys_to_MIU(y_dma);
	s->uv_miu = (u32)Chip_Phys_to_MIU(uv_dma);
	s->state = S_AVAIL;
	pt->afifo[(pt->ahead + pt->na) % NSLOT] = s - pt->slot;
	pt->na++;
unlock:
	spin_unlock_irqrestore(&o.lock, fl);
	if (!ret && READ_ONCE(o.nq) < INFLIGHT)
		scl_submit(false);	/* a failure is counted there; the buffer stays queued */
	mutex_unlock(&pt->rd_lock);
	return ret;
}

static bool port_ready(struct port *pt)
{
	return READ_ONCE(pt->ndone) || !READ_ONCE(pt->on);
}

/*
 * Copy the newest completed frame of the port (own_zc=0) out of its ring; older ones are
 * dropped. y/uv: Y plane w * h, UV plane w * h / 2.
 */
int osm_vpe_read(u32 port, void *y, u32 ysize, void *uv, u32 uvsize)
{
	struct port *pt;
	struct slot *s = NULL;
	struct timespec64 t0, t1;
	unsigned long fl, us;
	u32 yl;
	uint i;
	int ret = 0;

	if (port >= NPORTS)
		return -EINVAL;
	pt = &o.port[port];
	mutex_lock(&pt->rd_lock);
	yl = pt->w * pt->h;
	if (ysize < yl || uvsize < yl / 2) {
		ret = -EINVAL;
		goto out;
	}
	wait_event_timeout(o.wq, port_ready(pt), msecs_to_jiffies(200));
	spin_lock_irqsave(&o.lock, fl);
	if (!pt->on) {
		ret = -ENODEV;
	} else if (!pt->ndone) {
		cnt_timeouts[port]++;
		ret = -EAGAIN;
	} else {
		/* the newest completed frame; older ones are dropped */
		for (i = 0; i < pt->nbuf; i++) {
			struct slot *c = &pt->slot[i];

			if (c->state != S_DONE)
				continue;
			if (s) {
				if ((int)(c->seq - s->seq) > 0) {
					s->state = S_FREE;
					s = c;
				} else {
					c->state = S_FREE;
				}
				cnt_dropped[port]++;
			} else {
				s = c;
			}
		}
		pt->ndone = 0;
		s->state = S_READING;
	}
	spin_unlock_irqrestore(&o.lock, fl);
	if (ret)
		goto out;
	/* coherent memory: no cache maintenance; time the copy out of it */
	ktime_get_raw_ts64(&t0);
	memcpy(y, s->virt, yl);
	memcpy(uv, s->virt + yl, yl / 2);
	ktime_get_raw_ts64(&t1);
	us = (t1.tv_sec - t0.tv_sec) * USEC_PER_SEC + (t1.tv_nsec - t0.tv_nsec) / NSEC_PER_USEC;
	if (us > cnt_copy_us_max)
		cnt_copy_us_max = us;
	cnt_copy_us_sum += us;
	cnt_delivered[port]++;
	spin_lock_irqsave(&o.lock, fl);
	s->state = S_FREE;
	spin_unlock_irqrestore(&o.lock, fl);
out:
	mutex_unlock(&pt->rd_lock);
	return ret;
}

/* zero-copy: oldest completed buffer of the port; it is the front's again once returned */
int osm_vpe_dequeue(u32 port, u32 *idx)
{
	struct port *pt;
	struct slot *s = NULL;
	unsigned long fl;
	uint i;
	int ret = 0;

	*idx = U32_MAX;
	if (port >= NPORTS)
		return -EINVAL;
	if (!own_zc)
		return -EOPNOTSUPP;
	pt = &o.port[port];
	mutex_lock(&pt->rd_lock);
	wait_event_timeout(o.wq, port_ready(pt), msecs_to_jiffies(200));
	spin_lock_irqsave(&o.lock, fl);
	if (!pt->on) {
		ret = -ENODEV;
	} else if (!pt->ndone) {
		cnt_timeouts[port]++;
		ret = -EAGAIN;
	} else {
		for (i = 0; i < NSLOT; i++) {
			struct slot *c = &pt->slot[i];

			if (c->state == S_DONE && (!s || (int)(c->seq - s->seq) < 0))
				s = c;
		}
		pt->ndone--;
		s->state = S_FREE;
		*idx = s->idx;
		cnt_delivered[port]++;
	}
	spin_unlock_irqrestore(&o.lock, fl);
	mutex_unlock(&pt->rd_lock);
	return ret;
}

/* write 1: one log line with the counters and the slot states of every port */
static int report_set(const char *val, const struct kernel_param *kp)
{
	unsigned long fl;
	uint nq, p, i;
	struct {
		uint inflight, ndone, na;
		char st[NSLOT + 1];
	} ps[NPORTS] = {};

	spin_lock_irqsave(&o.lock, fl);
	nq = o.nq;
	for (p = 0; p < NPORTS; p++) {
		struct port *pt = &o.port[p];

		ps[p].inflight = pt->inflight;
		ps[p].ndone = pt->ndone;
		ps[p].na = pt->na;
		for (i = 0; i < NSLOT; i++)
			ps[p].st[i] = pt->on && (own_zc || i < pt->nbuf) ?
				      "FQDRA"[pt->slot[i].state] : '-';
	}
	spin_unlock_irqrestore(&o.lock, fl);
	pr_info("osm_pipe: own VPE: isp irq calls %u start %u end %u other %u | scl irq calls %u t1 %u t2 %u t8 %u other %u orphan %u | submitted %u skipped %u failed %u | copy us max %lu sum %lu | queued frames %u\n",
		cnt_isp_calls, cnt_isp_start, cnt_isp_end, cnt_isp_other, cnt_scl_calls, cnt_scl_t1,
		cnt_scl_t2, cnt_scl_t8, cnt_scl_other, cnt_scl_orphan, cnt_submitted, cnt_skipped,
		cnt_failed, cnt_copy_us_max, cnt_copy_us_sum, nq);
	for (p = 0; p < NPORTS; p++)
		pr_info("osm_pipe: own VPE: port %u: frames %u skipped %u delivered %u dropped %u timeouts %u | inflight %u done %u avail %u slots %s\n",
			p, cnt_pframes[p], cnt_pskip[p], cnt_delivered[p], cnt_dropped[p],
			cnt_timeouts[p], ps[p].inflight, ps[p].ndone, ps[p].na, ps[p].st);
	return 0;
}

static const struct kernel_param_ops report_ops = { .set = report_set };
module_param_cb(report, &report_ops, NULL, 0200);
MODULE_PARM_DESC(report, "vpe=own: write 1 to log the counters and the slot states per port (F free, Q programmed, D done, R being copied, A given by the front, not programmed)");
