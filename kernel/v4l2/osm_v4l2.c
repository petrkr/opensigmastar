// SPDX-License-Identifier: GPL-2.0
/*
 * V4L2 capture device for the SSC338Q camera pipeline.
 *
 * This module is only the V4L2/videobuf2 front: one NV12/NV12M video node per
 * VPE output port ("osm_v4l2 port0".."port2"; each with its own size,
 * default 1920x1080, 640x360 and 640x360; port 2 scales the output of
 * port 1 while that runs), vb2 dma-contig buffers filled by a kernel
 * thread per node from the backend (osm_pipe: sensor -> VIF -> VPE ISP + SCL
 * over the vendor MI modules). The ports stream independently. A last node
 * (V4L2 metadata capture, format SSIS, osm_v4l2_meta.h) delivers the ISP 3A
 * statistics, one buffer per NV12 frame with its sequence and timestamp.
 * The front uses GPL-only symbols and therefore must not link to
 * any module that uses the proprietary vendor modules; the backend
 * registers itself through osm_v4l2_register() (see osm_v4l2.h).
 */
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/kthread.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-vmalloc.h>
#include "osm_v4l2.h"
#include "osm_v4l2_meta.h"

/* max buffers on the NV12 node (CMA is shared with wave5) */
#define OSM_NV12_MAX_BUFS	8

#define OSM_WIDTH	1920
#define OSM_HEIGHT	1080
#define OSM_FPS		20
#define OSM_PORT1_W	640
#define OSM_PORT1_H	360
/*
 * Node slots: one capture node per VPE port (OSM_NPORTS), then the stats
 * node. Only the first OSM_PORTS_REG ports are registered.
 */
#define OSM_NPORTS	3
#define OSM_PORTS_REG	3
#define OSM_N_META	OSM_NPORTS
/*
 * NV12 layout: Y plane of height rows, then the UV plane (V4L2: chroma at
 * bytesperline * height). The mainline encoders (wave5, sstar-jpe) take the
 * chroma at the 16 row aligned coded height, so zero copy into them needs a
 * height that is a multiple of 16 (1920x1088; 1920x1080 would be read with
 * the chroma 8 rows too low, last 12 chroma rows zero = green bottom stripe).
 * Payload = w * h * 3 / 2; the buffer length is padded to 16 rows, vb2
 * rejects a DMABUF smaller than the plane length of the importer.
 * NV12M: plane 0 = Y (w * h), plane 1 = UV (w * h / 2), each padded likewise.
 */
#define OSM_Y_PAYLOAD(w, h)	((w) * (h))
#define OSM_UV_PAYLOAD(w, h)	((w) * (h) / 2)
#define OSM_Y_BUFSIZE(w, h)	((w) * ALIGN((h), 16))
#define OSM_UV_BUFSIZE(w, h)	((w) * ALIGN((h), 16) / 2)
/* port size limits (scaler input is 3840x2160, at most 6:1 down-scale) */
#define OSM_MINW	640
#define OSM_MINH	360
#define OSM_MAXW	3840
#define OSM_MAXH	2160

static int video_nr = -1;
module_param(video_nr, int, 0444);
MODULE_PARM_DESC(video_nr, "video device number (-1 = first free)");

struct osm_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct osm_dev;

/* one video node: NV12 of a VPE port (meta false) or ISP stats (meta) */
struct osm_node {
	struct osm_dev *d;
	u32 port;			/* NV12: VPE output port */
	u32 w, h;			/* NV12: frame size */
	u32 fmt;			/* NV12: V4L2_PIX_FMT_NV12 or _NV12M */
	bool meta;
	bool meta_on;			/* meta: streaming, under fill */
	struct mutex fill;		/* meta: buffer being filled */
	struct video_device vdev;
	struct vb2_queue q;
	struct mutex lock;		/* ioctls, queue */
	spinlock_t qlock;		/* bufs */
	struct list_head bufs;
	wait_queue_head_t wq;
	struct task_struct *thread;
	u32 sequence;
	/* zero-copy: buffers held by the backend by vb2 index (thread, stop_streaming after it) */
	struct osm_buf *owned[VIDEO_MAX_FRAME];
	unsigned int nowned;
};

struct osm_dev {
	struct platform_device *pdev;
	struct v4l2_device v4l2;
	struct osm_node node[OSM_NPORTS + 1];	/* NV12 per port, ISP stats */
	struct osm_node *filler;	/* streaming NV12 node that fills the stats (be_lock) */
	struct v4l2_ctrl_handler hdl;	/* image controls (all NV12 nodes) */
	struct v4l2_ctrl *c_auto, *c_exp, *c_gain, *c_bias, *c_plf;
	s32 exp_set, gain_set;	/* values for the fixed modes, 100 us / 1024 = 1x */
	struct v4l2_ctrl *c_awb, *c_red, *c_blue, *c_temp, *c_bright, *c_contrast, *c_sat;
	bool wb_ct;		/* the last manual white balance was a temperature */
	s32 wb_mode;		/* mode the ISP runs in (enum osm_wb_mode) */
	s32 red_set, blue_set;	/* manual gains (the volatile controls keep no cur value) */
	struct mutex be_lock;		/* backend (un)registration, start/stop */
	const struct osm_v4l2_backend *be;
	bool registered;
	bool meta_registered;		/* stats node exists (backend has stats) */
};

static struct osm_dev *odev;

/* the backend pipeline runs (any node streams); be_lock held */
static bool osm_streaming(struct osm_dev *d)
{
	int i;

	for (i = 0; i < OSM_NPORTS; i++)
		if (d->node[i].thread)
			return true;
	return false;
}

/* be_lock held: the lowest streaming NV12 node fills the stats */
static void osm_pick_filler(struct osm_dev *d)
{
	struct osm_node *f = NULL;
	int i;

	for (i = 0; i < OSM_NPORTS; i++) {
		if (d->node[i].thread) {
			f = &d->node[i];
			break;
		}
	}
	WRITE_ONCE(d->filler, f);
}

static struct osm_buf *osm_take_buf_nowait(struct osm_node *n)
{
	struct osm_buf *b;

	spin_lock_irq(&n->qlock);
	b = list_first_entry_or_null(&n->bufs, struct osm_buf, list);
	if (b)
		list_del(&b->list);
	spin_unlock_irq(&n->qlock);
	return b;
}

static struct osm_buf *osm_take_buf(struct osm_node *n)
{
	wait_event_interruptible(n->wq, kthread_should_stop() || !list_empty(&n->bufs));
	if (kthread_should_stop())
		return NULL;
	return osm_take_buf_nowait(n);
}

static void osm_put_back(struct osm_node *n, struct osm_buf *b, int ret)
{
	/* nothing yet: keep the buffer for the next try */
	spin_lock_irq(&n->qlock);
	list_add(&b->list, &n->bufs);
	spin_unlock_irq(&n->qlock);
	if (ret != -EAGAIN) {
		pr_warn_ratelimited("osm_v4l2: read: %d\n", ret);
		msleep(20);
	}
}

/*
 * ISP statistics for the NV12 frame just completed (capture thread, process
 * context: the vendor API takes a mutex). Never blocks the video: without
 * a queued buffer the statistics of this frame are dropped.
 */
static void osm_meta_fill(struct osm_dev *d, u64 ts, u32 seq)
{
	struct osm_node *m = &d->node[OSM_N_META];
	struct osm_buf *b;

	if (!d->meta_registered)
		return;
	mutex_lock(&m->fill);
	if (!m->meta_on)
		goto out;
	spin_lock_irq(&m->qlock);
	b = list_first_entry_or_null(&m->bufs, struct osm_buf, list);
	if (b)
		list_del(&b->list);
	spin_unlock_irq(&m->qlock);
	if (!b)
		goto out;
	if (d->be->read_stats(d->be->priv, vb2_plane_vaddr(&b->vb.vb2_buf, 0),
			      sizeof(struct osm_isp_stats))) {
		spin_lock_irq(&m->qlock);
		list_add(&b->list, &m->bufs);
		spin_unlock_irq(&m->qlock);
		goto out;
	}
	vb2_set_plane_payload(&b->vb.vb2_buf, 0, sizeof(struct osm_isp_stats));
	b->vb.vb2_buf.timestamp = ts;
	b->vb.sequence = seq;
	b->vb.field = V4L2_FIELD_NONE;
	vb2_buffer_done(&b->vb.vb2_buf, VB2_BUF_STATE_DONE);
out:
	mutex_unlock(&m->fill);
}

static bool osm_is_nv12m(struct osm_node *n)
{
	return !n->meta && n->fmt == V4L2_PIX_FMT_NV12M;
}

/* NV12 node: payload of the frame just copied */
static void osm_set_payload(struct osm_node *n, struct vb2_buffer *vb)
{
	u32 w = n->w, h = n->h;

	if (osm_is_nv12m(n)) {
		vb2_set_plane_payload(vb, 0, OSM_Y_PAYLOAD(w, h));
		vb2_set_plane_payload(vb, 1, OSM_UV_PAYLOAD(w, h));
	} else {
		vb2_set_plane_payload(vb, 0, OSM_Y_PAYLOAD(w, h) + OSM_UV_PAYLOAD(w, h));
	}
}

/*
 * Imported dma-bufs are cached mappings and vb2 does no CPU sync for them:
 * bracket the CPU fill so the device sees the data. MMAP buffers have no
 * planes[].dbuf (coherent memory), nothing to do there.
 */
static void osm_cpu_access(struct vb2_buffer *vb, bool begin)
{
	unsigned int i;

	for (i = 0; i < vb->num_planes; i++) {
		struct dma_buf *db = vb->planes[i].dbuf;

		if (!db)
			continue;
		if (begin)
			dma_buf_begin_cpu_access(db, DMA_BIDIRECTIONAL);
		else
			dma_buf_end_cpu_access(db, DMA_BIDIRECTIONAL);
	}
}

/* a frame of the node is complete in b (copy or zero-copy): hand it to userspace */
static void osm_frame_done(struct osm_node *n, struct osm_buf *b, u64 ts)
{
	struct osm_dev *d = n->d;
	u32 seq;

	osm_set_payload(n, &b->vb.vb2_buf);
	b->vb.vb2_buf.timestamp = ts ? ts : ktime_get_ns();
	b->vb.sequence = n->sequence++;
	b->vb.field = V4L2_FIELD_NONE;
	ts = b->vb.vb2_buf.timestamp;
	seq = b->vb.sequence;
	vb2_buffer_done(&b->vb.vb2_buf, VB2_BUF_STATE_DONE);
	if (READ_ONCE(d->filler) == n)
		osm_meta_fill(d, ts, seq);
}

enum osm_zc { OSM_ZC_UNKNOWN, OSM_ZC_ON, OSM_ZC_OFF };

/* hand b to the backend; the chroma follows the luma in plane 0 of NV12 */
static int osm_zc_queue(struct osm_node *n, struct osm_buf *b)
{
	struct vb2_buffer *vb = &b->vb.vb2_buf;
	const struct osm_v4l2_backend *be = n->d->be;
	dma_addr_t y = vb2_dma_contig_plane_dma_addr(vb, 0);
	dma_addr_t uv = osm_is_nv12m(n) ? vb2_dma_contig_plane_dma_addr(vb, 1) :
			y + OSM_Y_PAYLOAD(n->w, n->h);
	int ret;

	if (vb->index >= ARRAY_SIZE(n->owned) || n->owned[vb->index])
		return -EBUSY;
	ret = be->queue_buf(be->priv, n->port, vb->index, y, uv);
	if (!ret) {
		n->owned[vb->index] = b;
		n->nowned++;
	}
	return ret;
}

/*
 * One round of the zero-copy loop: give the backend every queued buffer,
 * then wait for a filled one. With nothing held this blocks for a buffer.
 * *zc becomes OSM_ZC_OFF when the backend cannot do zero-copy (the buffer
 * that probed it stays at the head of the list for the copy path).
 */
static void osm_zc_step(struct osm_node *n, enum osm_zc *zc)
{
	const struct osm_v4l2_backend *be = n->d->be;
	struct osm_buf *b;
	u64 ts = 0;
	u32 idx = U32_MAX;
	int ret;

	b = n->nowned ? osm_take_buf_nowait(n) : osm_take_buf(n);
	while (b) {
		ret = osm_zc_queue(n, b);
		if (ret == -EOPNOTSUPP && *zc == OSM_ZC_UNKNOWN) {
			*zc = OSM_ZC_OFF;
			osm_put_back(n, b, -EAGAIN);
			return;
		}
		if (ret) {
			/* backend full: keep it queued until a frame is returned */
			osm_put_back(n, b, ret == -ENOSPC ? -EAGAIN : ret);
			break;
		}
		*zc = OSM_ZC_ON;
		b = osm_take_buf_nowait(n);
	}
	if (!n->nowned || kthread_should_stop())
		return;
	ret = be->dequeue_buf(be->priv, n->port, &idx, &ts);
	if (ret == -EAGAIN)
		return;
	if (!ret || (ret != -ENODEV && idx < ARRAY_SIZE(n->owned))) {
		b = idx < ARRAY_SIZE(n->owned) ? n->owned[idx] : NULL;
		if (!b) {
			pr_warn_ratelimited("osm_v4l2: backend returned buffer %u not held\n", idx);
			msleep(20);
			return;
		}
		n->owned[idx] = NULL;
		n->nowned--;
		if (ret) {
			pr_warn_ratelimited("osm_v4l2: dequeue: %d\n", ret);
			vb2_buffer_done(&b->vb.vb2_buf, VB2_BUF_STATE_ERROR);
		} else {
			osm_frame_done(n, b, ts);
		}
		return;
	}
	pr_warn_ratelimited("osm_v4l2: dequeue: %d\n", ret);
	msleep(20);
}

static int osm_thread(void *data)
{
	struct osm_node *n = data;
	struct osm_dev *d = n->d;
	const struct osm_v4l2_backend *be = d->be;
	enum osm_zc zc = be->queue_buf && be->dequeue_buf ? OSM_ZC_UNKNOWN : OSM_ZC_OFF;

	while (!kthread_should_stop()) {
		struct osm_buf *b;
		u32 ysize = OSM_Y_PAYLOAD(n->w, n->h);
		u32 uvsize = OSM_UV_PAYLOAD(n->w, n->h);
		u64 ts = 0;
		void *uv;
		int ret;

		if (zc != OSM_ZC_OFF) {
			osm_zc_step(n, &zc);
			continue;
		}
		b = osm_take_buf(n);
		if (!b)
			continue;
		/* NV12: the chroma follows the luma in plane 0 */
		uv = n->fmt == V4L2_PIX_FMT_NV12M ?
		     vb2_plane_vaddr(&b->vb.vb2_buf, 1) :
		     vb2_plane_vaddr(&b->vb.vb2_buf, 0) + ysize;
		osm_cpu_access(&b->vb.vb2_buf, true);
		ret = be->read_frame(be->priv, n->port, vb2_plane_vaddr(&b->vb.vb2_buf, 0),
				     ysize, uv, uvsize, &ts);
		osm_cpu_access(&b->vb.vb2_buf, false);
		if (ret) {
			osm_put_back(n, b, ret);
			continue;
		}
		osm_frame_done(n, b, ts);
	}
	return 0;
}

/* clamp and align a requested port size to the scaler limits */
static void osm_clamp_size(u32 *w, u32 *h)
{
	*w = clamp_t(u32, *w, OSM_MINW, OSM_MAXW) & ~7U;
	*w = max(*w, (u32)OSM_MINW);
	*h = clamp_t(u32, *h, OSM_MINH, OSM_MAXH) & ~1U;
	/* 1:1 scaling only in both axes or in none */
	if (*w == OSM_MAXW && *h != OSM_MAXH)
		*w -= 8;
	else if (*h == OSM_MAXH && *w != OSM_MAXW)
		*h -= 2;
}

static unsigned int osm_nplanes(struct osm_node *n)
{
	return osm_is_nv12m(n) ? 2 : 1;
}

static u32 osm_size(struct osm_node *n, unsigned int plane)
{
	u32 w = n->w, h = n->h;

	if (n->meta)
		return sizeof(struct osm_isp_stats);
	if (osm_is_nv12m(n))
		return plane ? OSM_UV_BUFSIZE(w, h) : OSM_Y_BUFSIZE(w, h);
	return OSM_Y_BUFSIZE(w, h) + OSM_UV_BUFSIZE(w, h);
}

static int osm_queue_setup(struct vb2_queue *q, unsigned int *nbufs,
			   unsigned int *nplanes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct osm_node *n = vb2_get_drv_priv(q);

	unsigned int i;

	/*
	 * The NV12 buffers (3 MB each) come from the CMA pool shared with the
	 * wave5 VPU: clients like ffmpeg ask for ~256 buffers and would exhaust
	 * it (vb2 needs max_num_buffers >= VB2_MAX_FRAME, so cap here).
	 */
	if (!n->meta) {
		unsigned int have = vb2_get_num_buffers(q);

		if (have >= OSM_NV12_MAX_BUFS)
			return -ENOBUFS;
		*nbufs = min(*nbufs, OSM_NV12_MAX_BUFS - have);
	}
	if (*nplanes) {
		if (*nplanes != osm_nplanes(n))
			return -EINVAL;
		for (i = 0; i < *nplanes; i++)
			if (sizes[i] < osm_size(n, i))
				return -EINVAL;
		return 0;
	}
	*nplanes = osm_nplanes(n);
	for (i = 0; i < *nplanes; i++)
		sizes[i] = osm_size(n, i);
	return 0;
}

static int osm_buf_prepare(struct vb2_buffer *vb)
{
	struct osm_node *n = vb2_get_drv_priv(vb->vb2_queue);
	unsigned int i;

	for (i = 0; i < osm_nplanes(n); i++) {
		if (vb2_plane_size(vb, i) < osm_size(n, i))
			return -EINVAL;
		/*
		 * The threads write the planes through the kernel mapping. MMAP
		 * always has one; an imported dma-buf is vmapped here on demand
		 * (this may fail). Refuse the buffer now instead of oopsing later.
		 */
		if (!vb2_plane_vaddr(vb, i)) {
			pr_warn_ratelimited("osm_v4l2: plane %u has no kernel mapping\n", i);
			return -EINVAL;
		}
	}
	if (n->meta)
		vb2_set_plane_payload(vb, 0, sizeof(struct osm_isp_stats));
	else
		osm_set_payload(n, vb);
	return 0;
}

static void osm_buf_queue(struct vb2_buffer *vb)
{
	struct osm_node *n = vb2_get_drv_priv(vb->vb2_queue);
	struct osm_buf *b = container_of(to_vb2_v4l2_buffer(vb), struct osm_buf, vb);
	unsigned long flags;

	spin_lock_irqsave(&n->qlock, flags);
	list_add_tail(&b->list, &n->bufs);
	spin_unlock_irqrestore(&n->qlock, flags);
	wake_up(&n->wq);
}

static void osm_return_bufs(struct osm_node *n, enum vb2_buffer_state st)
{
	struct osm_buf *b, *t;
	unsigned long flags;
	unsigned int i;

	/* zero-copy: the thread is gone and the backend stopped, nobody writes them */
	for (i = 0; i < ARRAY_SIZE(n->owned); i++) {
		if (n->owned[i]) {
			vb2_buffer_done(&n->owned[i]->vb.vb2_buf, st);
			n->owned[i] = NULL;
		}
	}
	n->nowned = 0;

	spin_lock_irqsave(&n->qlock, flags);
	list_for_each_entry_safe(b, t, &n->bufs, list) {
		list_del(&b->list);
		vb2_buffer_done(&b->vb.vb2_buf, st);
	}
	spin_unlock_irqrestore(&n->qlock, flags);
}


/*
 * Image controls. Exposure: V4L2 exposure time is in 100 us, the gain is
 * the sensor gain with 1024 = 1.0x (V4L2 leaves the unit open). The
 * auto cluster (mode, time, gain) is volatile: time and gain read back what
 * the AE chose. Bias is an integer menu in nominal milli-EV (the vendor
 * scale is not calibrated in stops, see osm_pipe_main.c).
 */
#define OSM_EXP_UNIT_US		100
#define OSM_GAIN_MIN		1024
#define OSM_GAIN_MAX		(128 * 1024)
#define OSM_EXP_MIN		1
#define OSM_EXP_MAX		1000

static const s64 osm_bias_menu[] = {
	-3000, -2500, -2000, -1500, -1000, -500, 0,
	500, 1000, 1500, 2000, 2500, 3000,
};
#define OSM_BIAS_DEF		6

static const u8 expo_to_osm[] = {
	[V4L2_EXPOSURE_AUTO] = OSM_EXPO_AUTO,
	[V4L2_EXPOSURE_MANUAL] = OSM_EXPO_MANUAL,
	[V4L2_EXPOSURE_SHUTTER_PRIORITY] = OSM_EXPO_SHUTTER,
	[V4L2_EXPOSURE_APERTURE_PRIORITY] = OSM_EXPO_GAIN,
};

static const u8 plf_to_osm[] = {
	[V4L2_CID_POWER_LINE_FREQUENCY_DISABLED] = OSM_FLICKER_OFF,
	[V4L2_CID_POWER_LINE_FREQUENCY_50HZ] = OSM_FLICKER_50HZ,
	[V4L2_CID_POWER_LINE_FREQUENCY_60HZ] = OSM_FLICKER_60HZ,
	[V4L2_CID_POWER_LINE_FREQUENCY_AUTO] = OSM_FLICKER_AUTO,
};

/*
 * Apply the exposure cluster. The values are only used by the fixed modes
 * (manual: both, shutter priority: the time, aperture priority: the
 * gain), the AE keeps the rest. Switching to manual freezes what the AE
 * chose unless the same request carries a value; the mode goes last.
 */
static int osm_set_expo(struct osm_dev *d, s32 mode, bool mode_new,
			bool exp_new, bool gain_new)
{
	const struct osm_v4l2_backend *be = d->be;
	bool use_exp = mode == V4L2_EXPOSURE_MANUAL || mode == V4L2_EXPOSURE_SHUTTER_PRIORITY;
	bool use_gain = mode == V4L2_EXPOSURE_MANUAL || mode == V4L2_EXPOSURE_APERTURE_PRIORITY;
	s32 v;
	int ret = 0;

	if (exp_new)
		d->exp_set = d->c_exp->val;
	if (gain_new)
		d->gain_set = d->c_gain->val;
	if (mode == V4L2_EXPOSURE_MANUAL && mode_new) {
		if (!exp_new && !be->get_ctrl(be->priv, OSM_CTRL_EXPO_US, &v))
			d->exp_set = clamp(DIV_ROUND_CLOSEST(v, OSM_EXP_UNIT_US),
					   OSM_EXP_MIN, OSM_EXP_MAX);
		if (!gain_new && !be->get_ctrl(be->priv, OSM_CTRL_GAIN, &v))
			d->gain_set = clamp(v, OSM_GAIN_MIN, OSM_GAIN_MAX);
	}
	if (use_exp && (exp_new || mode_new))
		ret = be->set_ctrl(be->priv, OSM_CTRL_EXPO_US, d->exp_set * OSM_EXP_UNIT_US);
	if (!ret && use_gain && (gain_new || mode_new))
		ret = be->set_ctrl(be->priv, OSM_CTRL_GAIN, d->gain_set);
	if (!ret && mode_new)
		ret = be->set_ctrl(be->priv, OSM_CTRL_EXPO_MODE, expo_to_osm[mode]);
	return ret;
}

/*
 * White balance cluster: auto, red and blue gain (1024 = 1.0x), temperature.
 * Manual = the gains or the temperature, whichever was written last;
 * switching to manual without a value freezes what the AWB chose.
 */
#define OSM_WB_GAIN_MIN		256
#define OSM_WB_GAIN_MAX		8191
#define OSM_WB_GAIN_DEF		1024
#define OSM_WB_CT_MIN		2000
#define OSM_WB_CT_MAX		10000
#define OSM_WB_CT_DEF		5000

static int osm_set_wb(struct osm_dev *d, bool awb, bool awb_new, bool red_new,
		      bool blue_new, bool temp_new)
{
	const struct osm_v4l2_backend *be = d->be;
	s32 v, red = d->c_red->val, blue = d->c_blue->val;
	int ret = 0;

	if (awb) {
		if (!awb_new && d->wb_mode == OSM_WB_AUTO)
			return 0;
		d->wb_mode = OSM_WB_AUTO;
		return be->set_ctrl(be->priv, OSM_CTRL_WB_MODE, OSM_WB_AUTO);
	}
	if (red_new || blue_new)
		d->wb_ct = false;
	else if (temp_new)
		d->wb_ct = true;
	if (d->wb_ct) {
		if (temp_new || d->wb_mode != OSM_WB_CT)
			ret = be->set_ctrl(be->priv, OSM_CTRL_WB_CT, d->c_temp->val);
		if (!ret && d->wb_mode != OSM_WB_CT)
			ret = be->set_ctrl(be->priv, OSM_CTRL_WB_MODE, OSM_WB_CT);
		if (!ret)
			d->wb_mode = OSM_WB_CT;
		return ret;
	}
	if (awb_new && d->wb_mode == OSM_WB_AUTO) {
		/* freeze the AWB result unless the request carries the gain */
		if (!red_new && !be->get_ctrl(be->priv, OSM_CTRL_WB_RED, &v))
			red = clamp(v, OSM_WB_GAIN_MIN, OSM_WB_GAIN_MAX);
		if (!blue_new && !be->get_ctrl(be->priv, OSM_CTRL_WB_BLUE, &v))
			blue = clamp(v, OSM_WB_GAIN_MIN, OSM_WB_GAIN_MAX);
		d->c_red->val = d->red_set = red;
		d->c_blue->val = d->blue_set = blue;
		red_new = blue_new = true;
	} else if (d->wb_mode == OSM_WB_CT) {
		/* from the temperature to gains: start from what it gave */
		if (!red_new && !be->get_ctrl(be->priv, OSM_CTRL_WB_RED, &v))
			red = clamp(v, OSM_WB_GAIN_MIN, OSM_WB_GAIN_MAX);
		if (!blue_new && !be->get_ctrl(be->priv, OSM_CTRL_WB_BLUE, &v))
			blue = clamp(v, OSM_WB_GAIN_MIN, OSM_WB_GAIN_MAX);
		d->c_red->val = d->red_set = red;
		d->c_blue->val = d->blue_set = blue;
		red_new = blue_new = true;
	}
	if (red_new)
		ret = be->set_ctrl(be->priv, OSM_CTRL_WB_RED, red);
	if (!ret && blue_new)
		ret = be->set_ctrl(be->priv, OSM_CTRL_WB_BLUE, blue);
	if (!ret && d->wb_mode != OSM_WB_GAINS)
		ret = be->set_ctrl(be->priv, OSM_CTRL_WB_MODE, OSM_WB_GAINS);
	if (!ret)
		d->wb_mode = OSM_WB_GAINS;
	return ret;
}

static int osm_s_ctrl(struct v4l2_ctrl *c)
{
	struct osm_dev *d = container_of(c->handler, struct osm_dev, hdl);
	const struct osm_v4l2_backend *be = d->be;
	int ret = -EINVAL;

	/* the handler has its own lock; be_lock orders this against start/stop */
	mutex_lock(&d->be_lock);
	if (c->id == V4L2_CID_AUTO_WHITE_BALANCE) {
		if (d->c_red->is_new)
			d->red_set = d->c_red->val;
		if (d->c_blue->is_new)
			d->blue_set = d->c_blue->val;
	}
	if (!osm_streaming(d)) {
		/* not streaming: osm_replay_ctrls() applies the values at the start */
		if (c->id == V4L2_CID_AUTO_WHITE_BALANCE) {
			if (d->c_red->is_new || d->c_blue->is_new)
				d->wb_ct = false;
			else if (d->c_temp->is_new)
				d->wb_ct = true;
		}
		if (c->id == V4L2_CID_EXPOSURE_AUTO) {
			if (d->c_exp->is_new)
				d->exp_set = d->c_exp->val;
			if (d->c_gain->is_new)
				d->gain_set = d->c_gain->val;
		}
		mutex_unlock(&d->be_lock);
		return 0;
	}
	switch (c->id) {
	case V4L2_CID_AUTO_WHITE_BALANCE:
		ret = osm_set_wb(d, d->c_awb->val, d->c_awb->is_new, d->c_red->is_new,
				 d->c_blue->is_new, d->c_temp->is_new);
		break;
	case V4L2_CID_BRIGHTNESS:
		ret = be->set_ctrl(be->priv, OSM_CTRL_BRIGHTNESS, c->val);
		break;
	case V4L2_CID_CONTRAST:
		ret = be->set_ctrl(be->priv, OSM_CTRL_CONTRAST, c->val);
		break;
	case V4L2_CID_SATURATION:
		ret = be->set_ctrl(be->priv, OSM_CTRL_SATURATION, c->val);
		break;
	case V4L2_CID_EXPOSURE_AUTO:
		ret = osm_set_expo(d, d->c_auto->val, d->c_auto->is_new,
				   d->c_exp->is_new, d->c_gain->is_new);
		break;
	case V4L2_CID_AUTO_EXPOSURE_BIAS:
		ret = be->set_ctrl(be->priv, OSM_CTRL_BIAS, osm_bias_menu[c->val]);
		break;
	case V4L2_CID_POWER_LINE_FREQUENCY:
		ret = be->set_ctrl(be->priv, OSM_CTRL_FLICKER, plf_to_osm[c->val]);
		break;
	}
	mutex_unlock(&d->be_lock);
	return ret;
}

static int osm_g_volatile_ctrl(struct v4l2_ctrl *c)
{
	struct osm_dev *d = container_of(c->handler, struct osm_dev, hdl);
	const struct osm_v4l2_backend *be = d->be;
	s32 us, gain;
	int ret;

	mutex_lock(&d->be_lock);
	if (!osm_streaming(d)) {
		mutex_unlock(&d->be_lock);
		return 0;	/* keep the stored values */
	}
	if (c->id == V4L2_CID_AUTO_WHITE_BALANCE) {
		/* the gains the ISP applies now (the AWB result or the manual ones) */
		if (!be->get_ctrl(be->priv, OSM_CTRL_WB_RED, &us))
			d->c_red->val = clamp(us, OSM_WB_GAIN_MIN, OSM_WB_GAIN_MAX);
		if (!be->get_ctrl(be->priv, OSM_CTRL_WB_BLUE, &gain))
			d->c_blue->val = clamp(gain, OSM_WB_GAIN_MIN, OSM_WB_GAIN_MAX);
		mutex_unlock(&d->be_lock);
		return 0;
	}
	ret = be->get_ctrl(be->priv, OSM_CTRL_EXPO_US, &us);
	if (!ret)
		ret = be->get_ctrl(be->priv, OSM_CTRL_GAIN, &gain);
	mutex_unlock(&d->be_lock);
	if (ret)
		return 0;
	d->c_exp->val = clamp(DIV_ROUND_CLOSEST(us, OSM_EXP_UNIT_US),
			      OSM_EXP_MIN, OSM_EXP_MAX);
	d->c_gain->val = clamp(gain, OSM_GAIN_MIN, OSM_GAIN_MAX);
	return 0;
}

static const struct v4l2_ctrl_ops osm_ctrl_ops = {
	.s_ctrl = osm_s_ctrl,
	.g_volatile_ctrl = osm_g_volatile_ctrl,
};

/* streaming just started: send what differs from the defaults */
static void osm_replay_ctrls(struct osm_dev *d)
{
	const struct osm_v4l2_backend *be = d->be;

	d->wb_mode = OSM_WB_AUTO;	/* a start loads the bin: AWB runs */
	if (d->c_auto->cur.val != V4L2_EXPOSURE_AUTO)
		osm_set_expo(d, d->c_auto->cur.val, true, false, false);
	if (d->c_bias->cur.val != OSM_BIAS_DEF)
		be->set_ctrl(be->priv, OSM_CTRL_BIAS, osm_bias_menu[d->c_bias->cur.val]);
	if (d->c_plf->cur.val != V4L2_CID_POWER_LINE_FREQUENCY_50HZ)
		be->set_ctrl(be->priv, OSM_CTRL_FLICKER, plf_to_osm[d->c_plf->cur.val]);
	if (d->c_bright->cur.val != OSM_IQ_DEFAULT)
		be->set_ctrl(be->priv, OSM_CTRL_BRIGHTNESS, d->c_bright->cur.val);
	if (d->c_contrast->cur.val != OSM_IQ_DEFAULT)
		be->set_ctrl(be->priv, OSM_CTRL_CONTRAST, d->c_contrast->cur.val);
	if (d->c_sat->cur.val != OSM_IQ_DEFAULT)
		be->set_ctrl(be->priv, OSM_CTRL_SATURATION, d->c_sat->cur.val);
	if (!d->c_awb->cur.val) {
		/* the stored values are used: the AWB result is not there yet */
		d->c_red->val = d->red_set;
		d->c_blue->val = d->blue_set;
		d->c_temp->val = d->c_temp->cur.val;
		osm_set_wb(d, false, true, false, false, false);
	}
}

static int osm_init_ctrls(struct osm_dev *d)
{
	struct v4l2_ctrl_handler *h = &d->hdl;

	v4l2_ctrl_handler_init(h, 12);
	d->c_auto = v4l2_ctrl_new_std_menu(h, &osm_ctrl_ops, V4L2_CID_EXPOSURE_AUTO,
					   V4L2_EXPOSURE_APERTURE_PRIORITY, 0,
					   V4L2_EXPOSURE_AUTO);
	d->c_exp = v4l2_ctrl_new_std(h, &osm_ctrl_ops, V4L2_CID_EXPOSURE_ABSOLUTE,
				     OSM_EXP_MIN, OSM_EXP_MAX, 1, 100);
	d->c_gain = v4l2_ctrl_new_std(h, &osm_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
				      OSM_GAIN_MIN, OSM_GAIN_MAX, 1, OSM_GAIN_MIN);
	d->c_bias = v4l2_ctrl_new_int_menu(h, &osm_ctrl_ops, V4L2_CID_AUTO_EXPOSURE_BIAS,
					   ARRAY_SIZE(osm_bias_menu) - 1, OSM_BIAS_DEF,
					   osm_bias_menu);
	d->c_plf = v4l2_ctrl_new_std_menu(h, &osm_ctrl_ops, V4L2_CID_POWER_LINE_FREQUENCY,
					  V4L2_CID_POWER_LINE_FREQUENCY_AUTO, 0,
					  V4L2_CID_POWER_LINE_FREQUENCY_50HZ);
	d->c_awb = v4l2_ctrl_new_std(h, &osm_ctrl_ops, V4L2_CID_AUTO_WHITE_BALANCE,
				     0, 1, 1, 1);
	d->c_red = v4l2_ctrl_new_std(h, &osm_ctrl_ops, V4L2_CID_RED_BALANCE,
				     OSM_WB_GAIN_MIN, OSM_WB_GAIN_MAX, 1, OSM_WB_GAIN_DEF);
	d->c_blue = v4l2_ctrl_new_std(h, &osm_ctrl_ops, V4L2_CID_BLUE_BALANCE,
				      OSM_WB_GAIN_MIN, OSM_WB_GAIN_MAX, 1, OSM_WB_GAIN_DEF);
	d->c_temp = v4l2_ctrl_new_std(h, &osm_ctrl_ops, V4L2_CID_WHITE_BALANCE_TEMPERATURE,
				      OSM_WB_CT_MIN, OSM_WB_CT_MAX, 1, OSM_WB_CT_DEF);
	d->c_bright = v4l2_ctrl_new_std(h, &osm_ctrl_ops, V4L2_CID_BRIGHTNESS,
					0, OSM_IQ_MAX, 1, OSM_IQ_DEFAULT);
	d->c_contrast = v4l2_ctrl_new_std(h, &osm_ctrl_ops, V4L2_CID_CONTRAST,
					  0, OSM_IQ_MAX, 1, OSM_IQ_DEFAULT);
	d->c_sat = v4l2_ctrl_new_std(h, &osm_ctrl_ops, V4L2_CID_SATURATION,
				     0, OSM_SAT_MAX, 1, OSM_IQ_DEFAULT);
	if (h->error)
		return h->error;
	/* volatile controls only count as changed with execute-on-write */
	d->c_exp->flags |= V4L2_CTRL_FLAG_VOLATILE | V4L2_CTRL_FLAG_EXECUTE_ON_WRITE;
	d->c_gain->flags |= V4L2_CTRL_FLAG_VOLATILE | V4L2_CTRL_FLAG_EXECUTE_ON_WRITE;
	/*
	 * One cluster, but not an auto cluster: the core would refuse the
	 * values outside manual mode, and the priority modes need them.
	 */
	v4l2_ctrl_cluster(3, &d->c_auto);
	/* the gains read the AWB result (or the manual gains) back */
	d->c_red->flags |= V4L2_CTRL_FLAG_VOLATILE | V4L2_CTRL_FLAG_EXECUTE_ON_WRITE;
	d->c_blue->flags |= V4L2_CTRL_FLAG_VOLATILE | V4L2_CTRL_FLAG_EXECUTE_ON_WRITE;
	v4l2_ctrl_cluster(4, &d->c_awb);
	d->red_set = d->c_red->default_value;
	d->blue_set = d->c_blue->default_value;
	d->exp_set = d->c_exp->default_value;
	d->gain_set = d->c_gain->default_value;
	return 0;
}

static int osm_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct osm_node *n = vb2_get_drv_priv(q);
	struct osm_dev *d = n->d;
	bool first;
	int ret;

	mutex_lock(&d->be_lock);
	if (!d->be || !try_module_get(d->be->owner)) {
		ret = -ENODEV;
		goto err;
	}
	/* only the first user brings the pipeline up (and loads the ISP bin) */
	first = !osm_streaming(d);
	ret = d->be->start(d->be->priv, n->port, n->w, n->h, OSM_FPS);
	if (ret)
		goto put;
	if (first)
		osm_replay_ctrls(d);
	n->sequence = 0;
	n->thread = kthread_run(osm_thread, n, "osm_v4l2_p%u", n->port);
	if (IS_ERR(n->thread)) {
		ret = PTR_ERR(n->thread);
		n->thread = NULL;
		d->be->stop(d->be->priv, n->port);
		goto put;
	}
	osm_pick_filler(d);
	mutex_unlock(&d->be_lock);
	return 0;
put:
	module_put(d->be->owner);
err:
	mutex_unlock(&d->be_lock);
	osm_return_bufs(n, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void osm_stop_streaming(struct vb2_queue *q)
{
	struct osm_node *n = vb2_get_drv_priv(q);
	struct osm_dev *d = n->d;

	mutex_lock(&d->be_lock);
	if (n->thread) {
		kthread_stop(n->thread);
		n->thread = NULL;
		d->be->stop(d->be->priv, n->port);
		module_put(d->be->owner);
		osm_pick_filler(d);
	}
	mutex_unlock(&d->be_lock);
	osm_return_bufs(n, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops osm_vb2_ops = {
	.queue_setup = osm_queue_setup,
	.buf_prepare = osm_buf_prepare,
	.buf_queue = osm_buf_queue,
	.start_streaming = osm_start_streaming,
	.stop_streaming = osm_stop_streaming,
};

/*
 * The stats node has no pipeline of its own: it is filled by the thread of
 * the lowest streaming NV12 node while both stream (buffers just wait
 * otherwise).
 */
static int osm_meta_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct osm_node *n = vb2_get_drv_priv(q);
	struct osm_dev *d = n->d;
	int ret = 0;

	mutex_lock(&d->be_lock);
	if (!d->be || !d->be->read_stats || !try_module_get(d->be->owner))
		ret = -ENODEV;
	mutex_unlock(&d->be_lock);
	if (ret) {
		osm_return_bufs(n, VB2_BUF_STATE_QUEUED);
		return ret;
	}
	mutex_lock(&n->fill);
	n->meta_on = true;
	mutex_unlock(&n->fill);
	return 0;
}

static void osm_meta_stop_streaming(struct vb2_queue *q)
{
	struct osm_node *n = vb2_get_drv_priv(q);
	struct osm_dev *d = n->d;
	bool was;

	mutex_lock(&n->fill);	/* waits for a fill in progress */
	was = n->meta_on;
	n->meta_on = false;
	mutex_unlock(&n->fill);
	osm_return_bufs(n, VB2_BUF_STATE_ERROR);
	if (was)
		module_put(d->be->owner);
}

static const struct vb2_ops osm_meta_vb2_ops = {
	.queue_setup = osm_queue_setup,
	.buf_prepare = osm_buf_prepare,
	.buf_queue = osm_buf_queue,
	.start_streaming = osm_meta_start_streaming,
	.stop_streaming = osm_meta_stop_streaming,
};

static bool osm_nv12_fmt_ok(u32 fmt)
{
	return fmt == V4L2_PIX_FMT_NV12 || fmt == V4L2_PIX_FMT_NV12M;
}

static void osm_fill_fmt(struct v4l2_pix_format_mplane *p, u32 fmt, u32 w, u32 h)
{
	memset(p, 0, sizeof(*p));
	p->width = w;
	p->height = h;
	p->pixelformat = fmt;
	p->field = V4L2_FIELD_NONE;
	p->colorspace = V4L2_COLORSPACE_REC709;
	p->plane_fmt[0].bytesperline = w;
	if (fmt == V4L2_PIX_FMT_NV12M) {
		p->num_planes = 2;
		p->plane_fmt[0].sizeimage = OSM_Y_BUFSIZE(w, h);
		p->plane_fmt[1].bytesperline = w;
		p->plane_fmt[1].sizeimage = OSM_UV_BUFSIZE(w, h);
	} else {
		p->num_planes = 1;
		p->plane_fmt[0].sizeimage = OSM_Y_BUFSIZE(w, h) + OSM_UV_BUFSIZE(w, h);
	}
}

static int osm_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "osm_v4l2", sizeof(cap->driver));
	strscpy(cap->card, "SSC338Q camera", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:osm_v4l2", sizeof(cap->bus_info));
	return 0;
}

static int osm_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	static const u32 fmts[] = { V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_NV12M };

	if (f->index >= ARRAY_SIZE(fmts))
		return -EINVAL;
	f->pixelformat = fmts[f->index];
	return 0;
}

static int osm_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct osm_node *n = video_drvdata(file);

	osm_fill_fmt(&f->fmt.pix_mp, n->fmt, n->w, n->h);
	return 0;
}

static int osm_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *p = &f->fmt.pix_mp;
	u32 w = p->width, h = p->height;
	u32 fmt = osm_nv12_fmt_ok(p->pixelformat) ? p->pixelformat : V4L2_PIX_FMT_NV12;

	osm_clamp_size(&w, &h);
	osm_fill_fmt(p, fmt, w, h);
	return 0;
}

static int osm_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct osm_node *n = video_drvdata(file);
	struct v4l2_pix_format_mplane *p = &f->fmt.pix_mp;

	osm_try_fmt(file, priv, f);
	if ((p->pixelformat != n->fmt || p->width != n->w ||
	     p->height != n->h) && vb2_is_busy(&n->q))
		return -EBUSY;
	n->fmt = p->pixelformat;
	n->w = p->width;
	n->h = p->height;
	return 0;
}

/* stats node: one fixed format */
static int osm_meta_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_META_FMT_SSIS;
	return 0;
}

static int osm_meta_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.meta.dataformat = V4L2_META_FMT_SSIS;
	f->fmt.meta.buffersize = sizeof(struct osm_isp_stats);
	return 0;
}

static int osm_enum_input(struct file *file, void *priv, struct v4l2_input *i)
{
	if (i->index)
		return -EINVAL;
	i->type = V4L2_INPUT_TYPE_CAMERA;
	strscpy(i->name, "IMX415", sizeof(i->name));
	return 0;
}

static int osm_g_input(struct file *file, void *priv, unsigned int *i)
{
	*i = 0;
	return 0;
}

static int osm_s_input(struct file *file, void *priv, unsigned int i)
{
	return i ? -EINVAL : 0;
}

static int osm_enum_framesizes(struct file *file, void *priv,
			       struct v4l2_frmsizeenum *fs)
{
	if (fs->index || !osm_nv12_fmt_ok(fs->pixel_format))
		return -EINVAL;
	fs->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fs->stepwise.min_width = OSM_MINW;
	fs->stepwise.max_width = OSM_MAXW;
	fs->stepwise.step_width = 8;
	fs->stepwise.min_height = OSM_MINH;
	fs->stepwise.max_height = OSM_MAXH;
	fs->stepwise.step_height = 2;
	return 0;
}

static int osm_enum_frameintervals(struct file *file, void *priv,
				   struct v4l2_frmivalenum *fi)
{
	u32 w = fi->width, h = fi->height;

	if (fi->index || !osm_nv12_fmt_ok(fi->pixel_format))
		return -EINVAL;
	osm_clamp_size(&w, &h);
	if (w != fi->width || h != fi->height)
		return -EINVAL;
	fi->type = V4L2_FRMIVAL_TYPE_DISCRETE;
	fi->discrete.numerator = 1;
	fi->discrete.denominator = OSM_FPS;
	return 0;
}

static int osm_g_parm(struct file *file, void *priv, struct v4l2_streamparm *p)
{
	struct osm_node *n = video_drvdata(file);

	if (p->type != n->q.type)
		return -EINVAL;
	p->parm.capture.capability = 0;
	p->parm.capture.timeperframe.numerator = 1;
	p->parm.capture.timeperframe.denominator = OSM_FPS;
	p->parm.capture.readbuffers = 2;
	return 0;
}

#define OSM_COMMON_IOCTLS						\
	.vidioc_querycap = osm_querycap,				\
	.vidioc_enum_input = osm_enum_input,				\
	.vidioc_g_input = osm_g_input,					\
	.vidioc_s_input = osm_s_input,					\
	.vidioc_enum_framesizes = osm_enum_framesizes,			\
	.vidioc_enum_frameintervals = osm_enum_frameintervals,		\
	.vidioc_g_parm = osm_g_parm,					\
	.vidioc_s_parm = osm_g_parm,					\
	.vidioc_reqbufs = vb2_ioctl_reqbufs,				\
	.vidioc_create_bufs = vb2_ioctl_create_bufs,			\
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,			\
	.vidioc_querybuf = vb2_ioctl_querybuf,				\
	.vidioc_qbuf = vb2_ioctl_qbuf,					\
	.vidioc_dqbuf = vb2_ioctl_dqbuf,				\
	.vidioc_expbuf = vb2_ioctl_expbuf,				\
	.vidioc_streamon = vb2_ioctl_streamon,				\
	.vidioc_streamoff = vb2_ioctl_streamoff

static const struct v4l2_ioctl_ops osm_ioctl_ops = {
	OSM_COMMON_IOCTLS,
	.vidioc_enum_fmt_vid_cap = osm_enum_fmt,
	.vidioc_g_fmt_vid_cap_mplane = osm_g_fmt,
	.vidioc_s_fmt_vid_cap_mplane = osm_s_fmt,
	.vidioc_try_fmt_vid_cap_mplane = osm_try_fmt,
};

static const struct v4l2_ioctl_ops osm_meta_ioctl_ops = {
	.vidioc_querycap = osm_querycap,
	.vidioc_enum_fmt_meta_cap = osm_meta_enum_fmt,
	.vidioc_g_fmt_meta_cap = osm_meta_g_fmt,
	.vidioc_s_fmt_meta_cap = osm_meta_g_fmt,
	.vidioc_try_fmt_meta_cap = osm_meta_g_fmt,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations osm_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.read = vb2_fop_read,
	.poll = vb2_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
};

static int osm_init_node(struct osm_dev *d, int idx, int nr);

int osm_v4l2_register(const struct osm_v4l2_backend *be)
{
	struct osm_dev *d = odev;
	int ret = 0;

	if (!d)
		return -ENODEV;
	mutex_lock(&d->be_lock);
	if (d->be)
		ret = -EBUSY;
	else
		d->be = be;
	mutex_unlock(&d->be_lock);
	if (ret)
		return ret;
	pr_info("osm_v4l2: backend %s\n", be->name);
	if (be->read_stats && osm_init_node(d, OSM_N_META, video_nr < 0 ? -1 :
					    video_nr + OSM_PORTS_REG))
		pr_warn("osm_v4l2: no stats node\n");
	else if (be->read_stats)
		d->meta_registered = true;
	return 0;
}
EXPORT_SYMBOL(osm_v4l2_register);

void osm_v4l2_unregister(const struct osm_v4l2_backend *be)
{
	struct osm_dev *d = odev;

	if (!d)
		return;
	if (d->meta_registered && d->be == be) {
		video_unregister_device(&d->node[OSM_N_META].vdev);
		d->meta_registered = false;
	}
	/* streaming holds a module reference on the backend: not running here */
	mutex_lock(&d->be_lock);
	if (d->be == be)
		d->be = NULL;
	mutex_unlock(&d->be_lock);
}
EXPORT_SYMBOL(osm_v4l2_unregister);

static int osm_init_node(struct osm_dev *d, int idx, int nr)
{
	struct osm_node *n = &d->node[idx];
	struct vb2_queue *q = &n->q;
	int ret;

	memset(n, 0, sizeof(*n));	/* the node can be registered again */
	n->d = d;
	n->meta = idx == OSM_N_META;
	if (!n->meta) {
		n->port = idx;
		n->fmt = V4L2_PIX_FMT_NV12;
		n->w = idx ? OSM_PORT1_W : OSM_WIDTH;
		n->h = idx ? OSM_PORT1_H : OSM_HEIGHT;
	}
	mutex_init(&n->lock);
	mutex_init(&n->fill);
	spin_lock_init(&n->qlock);
	INIT_LIST_HEAD(&n->bufs);
	init_waitqueue_head(&n->wq);

	q->type = n->meta ? V4L2_BUF_TYPE_META_CAPTURE : V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	/*
	 * No USERPTR on the dma-contig NV12 node: vb2_dc_vaddr() maps it via
	 * page_address() of the first page (only valid for contiguous lowmem)
	 * and the CPU writes would not be cache-synced for the device.
	 */
	q->io_modes = VB2_MMAP | VB2_READ | VB2_DMABUF;
	if (n->meta)
		q->io_modes |= VB2_USERPTR;
	q->drv_priv = n;
	q->buf_struct_size = sizeof(struct osm_buf);
	q->ops = n->meta ? &osm_meta_vb2_ops : &osm_vb2_ops;
	/*
	 * The NV12 node is physically contiguous so that the frames can be
	 * exported and imported by the wave5 encoder (no IOMMU). The buffers are
	 * coherent (uncached) mappings, so the CPU copy done by the thread is in
	 * RAM when userspace or the VPU reads it, no explicit cache sync needed.
	 */
	q->mem_ops = n->meta ? &vb2_vmalloc_memops : &vb2_dma_contig_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->min_queued_buffers = 1;
	q->lock = &n->lock;
	q->dev = &d->pdev->dev;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	if (n->meta)
		strscpy(n->vdev.name, "osm_v4l2 stats", sizeof(n->vdev.name));
	else
		snprintf(n->vdev.name, sizeof(n->vdev.name), "osm_v4l2 port%u", n->port);
	n->vdev.fops = &osm_fops;
	n->vdev.ioctl_ops = n->meta ? &osm_meta_ioctl_ops : &osm_ioctl_ops;
	n->vdev.release = video_device_release_empty;
	n->vdev.v4l2_dev = &d->v4l2;
	/* image controls are pipeline-wide: every NV12 node shares the handler */
	if (!n->meta)
		n->vdev.ctrl_handler = &d->hdl;
	n->vdev.queue = q;
	n->vdev.lock = &n->lock;
	n->vdev.vfl_dir = VFL_DIR_RX;
	n->vdev.device_caps = (n->meta ? V4L2_CAP_META_CAPTURE : V4L2_CAP_VIDEO_CAPTURE_MPLANE) |
			      V4L2_CAP_STREAMING | V4L2_CAP_READWRITE;
	video_set_drvdata(&n->vdev, n);
	ret = video_register_device(&n->vdev, VFL_TYPE_VIDEO, nr);
	if (ret)
		return ret;
	pr_info("osm_v4l2: /dev/video%d (%s)\n", n->vdev.num, n->vdev.name);
	return 0;
}

static int __init osm_v4l2_init(void)
{
	struct osm_dev *d;
	int ret, i;

	d = kzalloc(sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	mutex_init(&d->be_lock);

	d->pdev = platform_device_register_simple("osm_v4l2", -1, NULL, 0);
	if (IS_ERR(d->pdev)) {
		ret = PTR_ERR(d->pdev);
		goto err_free;
	}
	ret = dma_set_mask_and_coherent(&d->pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		goto err_pdev;
	vb2_dma_contig_set_max_seg_size(&d->pdev->dev, UINT_MAX);
	strscpy(d->v4l2.name, "osm_v4l2", sizeof(d->v4l2.name));
	ret = v4l2_device_register(&d->pdev->dev, &d->v4l2);
	if (ret)
		goto err_pdev;

	ret = osm_init_ctrls(d);
	if (ret)
		goto err_ctrls;

	for (i = 0; i < OSM_PORTS_REG; i++) {
		ret = osm_init_node(d, i, video_nr < 0 ? -1 : video_nr + i);
		if (ret)
			goto err_nodes;
	}
	d->registered = true;
	odev = d;
	return 0;
err_nodes:
	while (i--)
		video_unregister_device(&d->node[i].vdev);
err_ctrls:
	v4l2_ctrl_handler_free(&d->hdl);
	v4l2_device_unregister(&d->v4l2);
err_pdev:
	platform_device_unregister(d->pdev);
err_free:
	kfree(d);
	return ret;
}

static void __exit osm_v4l2_exit(void)
{
	struct osm_dev *d = odev;
	int i;

	odev = NULL;
	if (d->meta_registered)
		video_unregister_device(&d->node[OSM_N_META].vdev);
	for (i = OSM_PORTS_REG; i--;)
		video_unregister_device(&d->node[i].vdev);
	v4l2_ctrl_handler_free(&d->hdl);
	v4l2_device_unregister(&d->v4l2);
	platform_device_unregister(d->pdev);
	kfree(d);
}

module_init(osm_v4l2_init);
module_exit(osm_v4l2_exit);
MODULE_DESCRIPTION("V4L2 capture device front for the SSC338Q camera pipeline");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
