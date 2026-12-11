// SPDX-License-Identifier: GPL-2.0
/*
 * osm_v4l2 backend: sensor -> VIF -> VPE (ISP + SCL) over the vendor MI
 * modules, called in the kernel like the MI userspace libraries call them
 * through the ioctls (the kernel entry points take the same arguments
 * and structures; struct layouts below were checked against what the mi_*
 * modules read, offsets are noted where they matter). Frames are taken from
 * the VPE output port with mi_sys and copied into the V4L2 buffer.
 *
 * Needs the vendor stack loaded (scripts/osm-load.sh, no userspace
 * libraries): the kernel 3A in mhal runs the exposure, the ISP tuning bin
 * is applied with osm_isp_load_bin() once the pipeline runs.
 *
 * Two pipelines, chosen at load time with vpe=: "vendor" (default, the code in
 * this file: mi_sys/mi_vif/mi_vpe) or "own" (osm_vpe.c: the same hardware
 * driven through the mhal entry points only, no mi_* module needed; ports 0..2
 * NV12, no statistics node). The image controls below are shared.
 */
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/string.h>
#include "osm_compat.h"
#include "osm_isp.h"
#include "osm_sstar.h"
#include "osm_v4l2.h"
#include "osm_v4l2_meta.h"
#include "osm_vpe.h"

static uint sensor;
module_param(sensor, uint, 0444);
MODULE_PARM_DESC(sensor, "sensor pad (default 0)");
static char isp_bin[128];
module_param_string(isp_bin, isp_bin, sizeof(isp_bin), 0444);
MODULE_PARM_DESC(isp_bin, "ISP tuning bin (firmware name) applied at stream start, e.g. sstar/imx415.bin");
static char vpe_mode[8] = "vendor";
module_param_string(vpe, vpe_mode, sizeof(vpe_mode), 0444);
MODULE_PARM_DESC(vpe, "pipeline: vendor (default, needs mi_sys/mi_vif/mi_vpe loaded) or own (mhal only: ports 0..2 NV12, ports 1 and 2 zero-copy only, no stats node)");
static bool own;	/* vpe=own */
static uint dump_frames = 2;
module_param(dump_frames, uint, 0644);
MODULE_PARM_DESC(dump_frames, "log the raw mi_sys buffer info of the first N frames");

/*
 * vendor entry points: MI kernel API (exported), MI_*_IMPL (osm exports), MHal_SNR_* (mhal).
 * The MI symbols are weak so that the module also loads without the mi_* modules (vpe=own);
 * with vpe=vendor osm_pipe_init() checks that they were resolved (mi_present()).
 */
extern int MI_VIF_SetDevAttr(u32 dev, const void *attr) __weak;
extern int MI_VIF_EnableDev(u32 dev) __weak;
extern int MI_VIF_DisableDev(u32 dev) __weak;
extern int MI_VIF_SetChnPortAttr(u32 chn, u32 port, const void *attr) __weak;
extern int MI_VIF_EnableChnPort(u32 chn, u32 port) __weak;
extern int MI_VIF_DisableChnPort(u32 chn, u32 port) __weak;
extern int MI_VPE_CreateChannel(u32 chn, const void *attr) __weak;
extern int MI_VPE_DestroyChannel(u32 chn) __weak;
extern int MI_VPE_SetChannelParam(u32 chn, const void *param) __weak;
extern int MI_VPE_StartChannel(u32 chn) __weak;
extern int MI_VPE_StopChannel(u32 chn) __weak;
extern int MI_VPE_SetPortMode(u32 chn, u32 port, const void *mode) __weak;
extern int MI_VPE_EnablePort(u32 chn, u32 port) __weak;
extern int MI_VPE_DisablePort(u32 chn, u32 port) __weak;
extern int MI_SYS_IMPL_Init(void) __weak;
extern int MI_SYS_IMPL_Exit(void) __weak;
extern int MI_VIF_IMPL_Init(void) __weak;
extern int MI_VIF_IMPL_DeInit(void) __weak;
extern int MI_VPE_IMPL_Init(void) __weak;
extern int MI_VPE_IMPL_DeInit(void) __weak;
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
extern int MI_SYS_IMPL_BindChnPort2(const void *src, const void *dst, u32 sfps,
				    u32 dfps, u32 link, u32 param) __weak;
extern int MI_SYS_IMPL_UnBindChnPort(const void *src, const void *dst) __weak;
extern int MI_SYS_IMPL_SetChnOutputPortDepth(const void *port, u32 user, u32 buf) __weak;
extern int mi_sys_ChnOutputPortGetBufPa(const void *port, void *info, int *handle) __weak;
extern int mi_sys_ChnOutputPortPutBuf(int handle) __weak;

#define MI_ERR_NOBUF		0xa009200d	/* no buffer on the port */

/* enums of the MI API used here */
#define MOD_VIF			6
#define MOD_VPE			7
#define INTF_MIPI		4
#define VIF_WORK_RGB_REALTIME	3
#define EDGE_DOUBLE		2
#define PIXFMT_YUV420SP		11
#define PIXFMT_RGB_BAYER	20
#define BAYER_END		12
#define VPE_MODE_REALTIME	0x18
#define LINK_REALTIME		4

/* MHal sensor pixel formats are 0x28 + bayer id (0..11); anything else is BAYER_END */
#define MHAL_PIXEL_BAYER_BASE	0x28

/* MI_SYS_ChnPort: module, device, channel, port */
struct chn_port {
	u32 module, dev, chn, port;
};

/* VIF device attribute (52 bytes read by the vendor code, 13 words) */
struct vif_dev_attr {
	u32 intf, work, hdr, edge, input, bitswap;
	u32 sync[6];
	u32 ext;
};

/* VIF port attribute (32 bytes) */
struct vif_port_attr {
	u16 x, y, w, h;
	u16 dest_w, dest_h;
	u32 field, interlace, pixfmt, frate, line_cnt;
};

/* VPE channel attribute for this chip (192 bytes) */
struct vpe_chn_attr {
	u16 w, h;
	u32 pixfmt, hdr, sensor;
	u8 nr, edge, edge_smooth, contrast, invert, rotate;
	u8 pad0[2];
	u32 mode;
	u8 rest[192 - 28];
};

/* VPE channel parameter (100 bytes); hdr at 88, 3DNR level at 92 */
struct vpe_chn_param {
	u8 raw[88];
	u32 hdr;
	u32 level_3dnr;
	u8 mirror, flip, reserved, lens_adj;
};

/* VPE port mode (16 bytes) */
struct vpe_port_mode {
	u16 w, h;
	u8 mirror, flip;
	u8 pad[2];
	u32 pixfmt, compress;
};

/* MHal_SNR_GetRes result (64 bytes): mode size, frame rate range, crop origin */
struct snr_res {
	u32 w, h, max_fps, min_fps, x, y;
	u32 rest[10];
};

/* MHal_SNR_GetInfo result (80 bytes): interface at 0, MIPI input format at 20 */
struct snr_pad {
	u32 intf, rsvd[4], input;
	u32 rest[14];
};

/* MHal_SNR_GetPlaneInfo result (72 bytes): capture rect, pixel format, precision, sensor name */
struct snr_plane {
	u16 x, y, w, h;
	u32 pixel, prec, rsvd[2];
	char name[32];
	u32 rest[4];
};

#define VPE_NPORTS		3
/* own SCL limits: at most 6:1 down-scale per axis, 1:1 only in both axes */
#define VPE_MAX_DOWN		6

struct pipe {
	struct mutex lock;
	bool up;		/* sensor, VIF and the VPE channel run */
	bool snr_on;		/* sensor streaming (MHal_SNR_SensorEnable done) */
	bool bound;		/* VIF -> VPE bound */
	u32 ports;		/* VPE ports in use (bit per port) */
	u32 size_w[VPE_NPORTS], size_h[VPE_NPORTS];	/* size of the running ports */
	u32 base_w, base_h;	/* VPE input size (sensor mode), set by the first user */
	u32 snr;
	struct chn_port vif, vpe;
	struct mutex first_lock;
	u32 frames;
	struct mutex ctl_lock;	/* ctl_* below and ISP API access */
	bool ctl_ready;		/* the 3A accepts API calls (after the bin) */
	u32 ctl_mask;		/* values waiting for ctl_ready */
	s32 ctl_val[OSM_CTRL_NUM];
	u8 *iq_orig[3];		/* IQ structs as the bin left them (brightness, contrast, saturation) */
	u8 *awb_attr;		/* AWB_SetAttr struct as last written */
	int inits;		/* IMPL_Init calls done: 0..3 */
};

static struct pipe pipe_state;

/* ctl_lock held: forget the cached IQ structs (the next start loads the bin again) */
static void iq_orig_drop(struct pipe *p)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(p->iq_orig); i++) {
		kfree(p->iq_orig[i]);
		p->iq_orig[i] = NULL;
	}
	kfree(p->awb_attr);
	p->awb_attr = NULL;
}

#define MI(ret_var, call) do {			\
	struct osm_entry _e;			\
	osm_enter(&_e);				\
	ret_var = (call);			\
	osm_leave(&_e);				\
} while (0)

static int mi_check(const char *what, int ret)
{
	if (ret)
		pr_err("osm_pipe: %s failed: 0x%x\n", what, ret);
	return ret ? -EIO : 0;
}

#define STEP(ret, what, call) do {		\
	MI(ret, call);				\
	ret = mi_check(what, ret);		\
	if (ret)				\
		goto fail;			\
} while (0)

#define DOWN(what, call) do {			\
	int _r;					\
	MI(_r, call);				\
	mi_check(what, _r);			\
} while (0)

/* start of a pipeline: the 3A does not take controls yet, forget what the last run cached */
static void ctl_reset(struct pipe *p)
{
	mutex_lock(&p->ctl_lock);
	p->ctl_ready = false;
	p->ctl_mask = 0;
	iq_orig_drop(p);
	mutex_unlock(&p->ctl_lock);
}

/* the sensor is only stopped when this driver started it */
static void snr_disable(struct pipe *p)
{
	int r;

	if (!p->snr_on)
		return;
	MI(r, MHal_SNR_SensorDisable(p->snr));
	if (!mi_check("SNR Disable", r))
		p->snr_on = false;
}

/* the "open" of the MI devices stays for the life of the module */
static void pipe_deinit(struct pipe *p)
{
	int r;

	if (p->inits > 2)
		MI(r, MI_VPE_IMPL_DeInit());
	if (p->inits > 1)
		MI(r, MI_VIF_IMPL_DeInit());
	if (p->inits > 0)
		MI(r, MI_SYS_IMPL_Exit());
	p->inits = 0;
}

/* p->lock held. Sensor, VIF and the VPE channel; the first port follows. */
static int base_up(struct pipe *p, u32 width, u32 height, u32 fps)
{
	struct scratch {
		struct snr_pad pad;
		struct snr_plane plane;
		struct snr_res res;
		struct vif_dev_attr dev;
		struct vif_port_attr port;
		struct vpe_chn_attr chn;
		struct vpe_chn_param param;
	} *sc;
	struct snr_pad *pad;
	struct snr_plane *plane;
	struct snr_res *res;
	struct vif_dev_attr *dev;
	struct vif_port_attr *port;
	struct vpe_chn_attr *chn;
	struct vpe_chn_param *param;
	u32 count = 0, i, pixfmt;
	int idx = -1, ret;

	sc = kzalloc(sizeof(*sc), GFP_KERNEL);
	if (!sc)
		return -ENOMEM;
	pad = &sc->pad;
	plane = &sc->plane;
	res = &sc->res;
	dev = &sc->dev;
	port = &sc->port;
	chn = &sc->chn;
	param = &sc->param;

	p->snr = sensor;
	p->vif = (struct chn_port){ MOD_VIF, 0, 0, 0 };
	p->vpe = (struct chn_port){ MOD_VPE, 0, 0, 0 };
	p->frames = 0;
	ctl_reset(p);

	/* what the MI device layer does when a process opens the devices */
	if (!p->inits) {
		STEP(ret, "SYS Init", MI_SYS_IMPL_Init());
		p->inits = 1;
		STEP(ret, "VIF Init", MI_VIF_IMPL_Init());
		p->inits = 2;
		STEP(ret, "VPE Init", MI_VPE_IMPL_Init());
		p->inits = 3;
	}
	STEP(ret, "SNR SetPlaneMode", MHal_SNR_SetPlaneMode(p->snr, 0));
	STEP(ret, "SNR QueryResCount", MHal_SNR_QueryResCount(p->snr, &count));
	/* first sensor mode that covers the output size at this frame rate */
	for (i = 0; i < count; i++) {
		STEP(ret, "SNR GetRes", MHal_SNR_GetRes(p->snr, i, res));
		if (res->w >= width && res->h >= height && res->max_fps >= fps) {
			idx = i;
			break;
		}
	}
	if (idx < 0) {
		pr_err("osm_pipe: no sensor mode for %ux%u@%u\n", width, height, fps);
		ret = -EINVAL;
		goto out;
	}
	STEP(ret, "SNR SetRes", MHal_SNR_SetRes(p->snr, idx));
	STEP(ret, "SNR SetFps", MHal_SNR_SetFPS(p->snr, fps));
	STEP(ret, "SNR SetOrien", MHal_SNR_SetOrien(p->snr, 0, 0));
	STEP(ret, "SNR GetPadInfo", MHal_SNR_GetInfo(p->snr, pad));
	STEP(ret, "SNR GetPlaneInfo", MHal_SNR_GetPlaneInfo(p->snr, 0, plane));
	STEP(ret, "SNR Enable", MHal_SNR_SensorEnable(p->snr));
	p->snr_on = true;

	{
		u32 off = plane->pixel - MHAL_PIXEL_BAYER_BASE;
		u32 bayer = off < BAYER_END ? off : BAYER_END;

		pixfmt = PIXFMT_RGB_BAYER + plane->prec * BAYER_END + bayer;
		port->x = plane->x;
		port->y = plane->y;
		port->w = plane->w;
		port->h = plane->h;
		port->dest_w = plane->w;
		port->dest_h = plane->h;
		chn->w = plane->w;
		chn->h = plane->h;
		p->base_w = plane->w;
		p->base_h = plane->h;
		pr_info("osm_pipe: sensor %.32s %ux%u bayer %u prec %u\n", plane->name,
			plane->w, plane->h, bayer, plane->prec);
	}
	dev->intf = INTF_MIPI;
	dev->work = VIF_WORK_RGB_REALTIME;
	dev->edge = EDGE_DOUBLE;
	dev->input = pad->input;
	STEP(ret, "VIF SetDevAttr", MI_VIF_SetDevAttr(0, dev));
	STEP(ret, "VIF EnableDev", MI_VIF_EnableDev(0));
	port->pixfmt = pixfmt;
	STEP(ret, "VIF SetChnPortAttr", MI_VIF_SetChnPortAttr(0, 0, port));
	STEP(ret, "VIF EnableChnPort", MI_VIF_EnableChnPort(0, 0));

	chn->pixfmt = pixfmt;
	chn->sensor = p->snr + 1;
	chn->mode = VPE_MODE_REALTIME;
	STEP(ret, "VPE CreateChannel", MI_VPE_CreateChannel(0, chn));
	param->level_3dnr = 1;
	STEP(ret, "VPE SetChannelParam", MI_VPE_SetChannelParam(0, param));
	STEP(ret, "VPE StartChannel", MI_VPE_StartChannel(0));
	p->up = true;
	ret = 0;
	goto out;
fail:
	/* the steps above run in the order of the teardown below */
	DOWN("VPE StopChannel", MI_VPE_StopChannel(0));
	DOWN("VPE DestroyChannel", MI_VPE_DestroyChannel(0));
	DOWN("VIF DisableChnPort", MI_VIF_DisableChnPort(0, 0));
	DOWN("VIF DisableDev", MI_VIF_DisableDev(0));
	snr_disable(p);
out:
	kfree(sc);
	return ret;
}

/* p->lock held, no VPE port in use any more */
static void base_down(struct pipe *p)
{
	if (p->bound)
		DOWN("SYS UnBind", MI_SYS_IMPL_UnBindChnPort(&p->vif, &p->vpe));
	p->bound = false;
	DOWN("VPE StopChannel", MI_VPE_StopChannel(0));
	DOWN("VPE DestroyChannel", MI_VPE_DestroyChannel(0));
	DOWN("VIF DisableChnPort", MI_VIF_DisableChnPort(0, 0));
	DOWN("VIF DisableDev", MI_VIF_DisableDev(0));
	snr_disable(p);
	p->up = false;
}

/* p->lock held, base up: enable one VPE output port */
static int vpe_port_on(struct pipe *p, u32 port, u32 w, u32 h, u32 pixfmt, u32 fps)
{
	struct vpe_port_mode pm = { .w = w, .h = h, .pixfmt = pixfmt };
	int ret;

	STEP(ret, "VPE SetPortMode", MI_VPE_SetPortMode(0, port, &pm));
	STEP(ret, "VPE EnablePort", MI_VPE_EnablePort(0, port));
	p->ports |= BIT(port);
	ret = 0;
fail:
	return ret;
}

static void vpe_port_off(struct pipe *p, u32 port)
{
	DOWN("VPE DisablePort", MI_VPE_DisablePort(0, port));
	p->ports &= ~BIT(port);
}

/* p->lock held: connect the sensor to the VPE (after the first port) */
static int vif_bind(struct pipe *p, u32 fps)
{
	int ret;

	if (p->bound)
		return 0;
	STEP(ret, "SYS Bind", MI_SYS_IMPL_BindChnPort2(&p->vif, &p->vpe, fps, fps,
						       LINK_REALTIME, 0));
	p->bound = true;
	ret = 0;
fail:
	return ret;
}

/* is w x h a size the own SCL makes from a sw x sh source */
static bool size_ok(u32 w, u32 h, u32 sw, u32 sh)
{
	return w && h && !(w & 1) && !(h & 1) && w <= sw && h <= sh &&
	       sw <= w * VPE_MAX_DOWN && sh <= h * VPE_MAX_DOWN &&
	       (w == sw) == (h == sh);
}

/*
 * SCL cascade: scaler 2 is hard-wired behind scaler 1. With port 1 on, port 2 scales the OUTPUT
 * of port 1 (size2 <= size1, same down-scale rules against the port 1 size); with port 1 off it
 * scales the sensor output (base). The own SCL composes the per-frame program from the enabled
 * ports of every frame (mhal_scl_own.c fix_sizes: HVSP 2 / crop 3 input = port 1 output size when
 * ports 1 and 2 are on, else the full input), so the source of port 2 follows port 1 starting or
 * stopping without any reprogramming here; it only rejects (returns 0 every frame) a port 2 that
 * is not a down-scale of port 1. Therefore:
 *  - port 2 start: validated against port 1's size when port 1 runs, else against base.
 *  - port 1 start while port 2 runs: allowed if the running port 2 size is valid behind the new
 *    port 1 size (else -EINVAL, port 2 would get no frames).
 *  - port 1 stop while port 2 runs: always fine, port 2 size <= port 1 size <= base and the
 *    minimum node size (640x360, 6:1 limit of 3840x2160) keeps the 6:1 limit against base.
 */
/* p->lock held, base up: is w x h valid for port */
static bool port_size_ok(struct pipe *p, u32 port, u32 w, u32 h)
{
	u32 sw = p->base_w, sh = p->base_h;

	if (port == 2 && (p->ports & BIT(1))) {
		sw = p->size_w[1];
		sh = p->size_h[1];
	}
	if (!size_ok(w, h, sw, sh))
		return false;
	/* a running port 2 must stay a valid down-scale of the new port 1 */
	if (port == 1 && (p->ports & BIT(2)) && !size_ok(p->size_w[2], p->size_h[2], w, h))
		return false;
	return true;
}

static void size_warn(struct pipe *p, u32 port, u32 w, u32 h)
{
	pr_warn_ratelimited("osm_pipe: port %u %ux%u is not a valid down-scale of its source (%ux%u sensor output, port 2: port 1 when running; even, at most %u:1, 1:1 in both axes only; a running port 2 must stay a down-scale of port 1)\n",
			    port, w, h, p->base_w, p->base_h, VPE_MAX_DOWN);
}

/*
 * vpe=own: the same size rules as above (the base is the fixed 3840x2160 the own SCL takes).
 * The pipeline base comes up with the first port and goes down with the last one; the ports
 * are started and stopped by osm_vpe independently.
 */
static int own_start(struct pipe *p, u32 port, u32 width, u32 height, u32 fps)
{
	bool was_up;
	int ret;

	if (port >= VPE_NPORTS)
		return -EINVAL;
	mutex_lock(&p->lock);
	if (p->ports & BIT(port)) {
		ret = -EBUSY;
		goto unlock;
	}
	p->base_w = OSM_VPE_IN_W;
	p->base_h = OSM_VPE_IN_H;
	if (!port_size_ok(p, port, width, height)) {
		size_warn(p, port, width, height);
		ret = -EINVAL;
		goto unlock;
	}
	was_up = p->up;
	if (!was_up) {
		p->snr = sensor;
		p->frames = 0;
		ctl_reset(p);
		ret = osm_vpe_up(p->snr, isp_bin, fps);
		if (ret)
			goto unlock;
		p->up = true;
	}
	ret = osm_vpe_port_start(port, width, height);
	if (ret) {
		if (!was_up) {
			osm_vpe_down();
			p->up = false;
		}
		goto unlock;
	}
	p->size_w[port] = width;
	p->size_h[port] = height;
	p->ports |= BIT(port);
unlock:
	mutex_unlock(&p->lock);
	return ret;
}

static int pipe_start(void *priv, u32 port, u32 width, u32 height, u32 fps)
{
	struct pipe *p = priv;
	struct chn_port vpe_port;
	bool was_up;
	int ret;

	if (own)
		return own_start(p, port, width, height, fps);
	if (port >= VPE_NPORTS)
		return -EINVAL;
	mutex_lock(&p->lock);
	if (p->ports & BIT(port)) {
		ret = -EBUSY;
		goto unlock;
	}
	was_up = p->up;
	if (!was_up) {
		ret = base_up(p, width, height, fps);
		if (ret)
			goto unlock;
	}
	if (!port_size_ok(p, port, width, height)) {
		size_warn(p, port, width, height);
		ret = -EINVAL;
		goto fail;
	}
	ret = vpe_port_on(p, port, width, height, PIXFMT_YUV420SP, fps);
	if (ret)
		goto fail;
	p->size_w[port] = width;
	p->size_h[port] = height;
	vpe_port = p->vpe;
	vpe_port.port = port;
	STEP(ret, "SYS SetOutputDepth", MI_SYS_IMPL_SetChnOutputPortDepth(&vpe_port, 2, 4));
	ret = vif_bind(p, fps);
	if (ret)
		goto fail;
	goto unlock;
fail:
	if (p->ports & BIT(port))
		vpe_port_off(p, port);
	if (!was_up && !p->ports)
		base_down(p);
unlock:
	mutex_unlock(&p->lock);
	return ret;
}

static void pipe_stop(void *priv, u32 port)
{
	struct pipe *p = priv;

	mutex_lock(&p->lock);
	if (own) {
		if (port < VPE_NPORTS && p->ports & BIT(port)) {
			osm_vpe_port_stop(port);
			p->ports &= ~BIT(port);
			if (!p->ports) {
				osm_vpe_down();
				p->up = false;
			}
		}
	} else if (port < VPE_NPORTS && p->ports & BIT(port)) {
		vpe_port_off(p, port);
		if (!p->ports)
			base_down(p);
	}
	mutex_unlock(&p->lock);
}

/*
 * MI_SYS_BufInfo (272 bytes) of a frame buffer, offsets from a live dump of
 * a 1920x1080 NV12 VPE buffer: type (1 = frame) at 0x10, width/height u16
 * at 0x38, plane addresses (u64, MIU offsets without the DRAM base) at
 * 0x48 (Y) and 0x50 (UV), strides u32 at 0x60 / 0x64, size at 0x6c.
 */
#define BI_TYPE			0x10
#define BI_W			0x38
#define BI_H			0x3a
#define BI_PHYS(p)		(0x48 + 8 * (p))
#define BI_STRIDE(p)		(0x60 + 4 * (p))
#define BI_SIZE			0x6c
#define BI_TYPE_FRAME		1
#define MIU0_BASE		0x20000000UL	/* DRAM base, MIU offset 0 */

static u32 bi32(const u8 *bi, u32 off)
{
	return *(const u32 *)(bi + off);
}

static int copy_plane(const u8 *bi, int plane, void *dst, u32 w, u32 rows)
{
	unsigned long pa = MIU0_BASE + bi32(bi, BI_PHYS(plane));
	u32 stride = bi32(bi, BI_STRIDE(plane)), r;
	const u8 *src;

	if (!bi32(bi, BI_PHYS(plane) + 4) && stride >= w) {
		src = __va(pa);
		/* the ISP/SCL wrote the frame by DMA: drop stale cache lines */
		dma_sync_single_for_cpu(osm_msys_device(), pa, (size_t)stride * rows,
					DMA_FROM_DEVICE);
		for (r = 0; r < rows; r++)
			memcpy(dst + (size_t)r * w, src + (size_t)r * stride, w);
		return 0;
	}
	return -EINVAL;
}

static void ctl_replay(struct pipe *p);

/* the ISP channel exists once frames flow: load the tuning bin, replay controls */
static void pipe_first_frame(struct pipe *p)
{
	if (p->ctl_ready)
		return;
	mutex_lock(&p->first_lock);
	if (!p->ctl_ready) {
		/* vpe=own loaded the bin when the pipeline came up */
		if (!own && isp_bin[0]) {
			int r = osm_isp_load_bin(0, isp_bin);

			if (r)
				pr_warn("osm_pipe: ISP bin %s: %d\n", isp_bin, r);
		}
		ctl_replay(p);
	}
	mutex_unlock(&p->first_lock);
}

static int pipe_read_frame(void *priv, u32 port, void *y, u32 ysize, void *uv,
			   u32 uvsize, u64 *ts_ns)
{
	struct pipe *p = priv;
	struct chn_port vpe_port = p->vpe;
	u8 *info;
	int handle = -1, ret, tries;
	u32 w, h;

	if (own) {
		ret = osm_vpe_read(port, y, ysize, uv, uvsize);
		*ts_ns = 0;
		if (!ret) {
			p->frames++;
			pipe_first_frame(p);
		}
		return ret;
	}
	info = kzalloc(272, GFP_KERNEL);
	if (!info)
		return -ENOMEM;
	vpe_port.port = port;
	for (tries = 0; tries < 50; tries++) {
		MI(ret, mi_sys_ChnOutputPortGetBufPa(&vpe_port, info, &handle));
		if (!ret)
			break;
		if (ret != MI_ERR_NOBUF) {
			ret = mi_check("GetBuf", ret);
			goto out;
		}
		msleep(4);
	}
	if (ret) {
		ret = -EAGAIN;
		goto out;
	}

	if (p->frames < dump_frames)
		print_hex_dump(KERN_INFO, "osm_pipe buf: ", DUMP_PREFIX_OFFSET, 16, 4,
			       info, 272, false);
	w = *(u16 *)(info + BI_W);
	h = *(u16 *)(info + BI_H);
	if (bi32(info, BI_TYPE) != BI_TYPE_FRAME || w * h > ysize || w * h / 2 > uvsize) {
		pr_warn_ratelimited("osm_pipe: unexpected buffer type %u %ux%u\n",
				    bi32(info, BI_TYPE), w, h);
		ret = -EIO;
	} else {
		ret = copy_plane(info, 0, y, w, h);
		if (!ret)
			ret = copy_plane(info, 1, uv, w, h / 2);
	}
	{
		int r;

		MI(r, mi_sys_ChnOutputPortPutBuf(handle));
	}
	*ts_ns = 0;
	if (!ret) {
		p->frames++;
		pipe_first_frame(p);
	}
out:
	kfree(info);
	return ret;
}


/*
 * Image controls: the 3A of mhal (kernel AE) is driven over the ISP API
 * (MHalIspApiGet/Set, structs of libmi_isp's MI_ISP_AE_*, ids 0x14xx).
 * Layouts and enums decoded from the vendor code and checked on the stream:
 *   0x1404 ExpoMode  u32: 0 auto, 2 gain fixed (shutter auto), 3 shutter
 *                    fixed (gain auto), 4 manual (1 behaves like 0)
 *   0x1405 ManualExpo {fn_x10, sensor gain, isp gain, shutter us}; used by
 *                    the fixed modes, gains 1024 = 1.0x
 *   0x1409 ExposureLimit {min us, max us, min fn, max fn, min sensor gain,
 *                    min isp gain, max sensor gain, max isp gain}
 *   0x1403 EVComp    {ev, grid 1..20}: bias ev / grid in vendor units
 *   0x140e Flicker   u32: 0 off, 1 60 Hz, 2 50 Hz, 3 auto
 *   0x1402 ExpoInfo  (read only, 0x23c bytes): u32 stable, at-limit, then
 *                    {fn_x10, sensor gain, isp gain, us} of the long frame
 */
#define API_EXPO_INFO		0x1402
#define API_EV_COMP		0x1403
#define API_EXPO_MODE		0x1404
#define API_MANUAL_EXPO		0x1405
#define API_EXPO_LIMIT		0x1409
#define API_FLICKER		0x140e
#define EXPO_INFO_SIZE		0x23c
/*
 * AWB (docs/ISP-CONTROLS.md):
 *   0x1802 AWB_SetAttr (1464 B): u32 mode (0 auto, 1 manual gains, 2 CT) at 4;
 *                    manual gains u16 {R, Gr, Gb, B} at 8, 1024 = 1.0x
 *   0x1806 CTMwb     u32 colour temperature in K of mode 2
 *   0x2e09 AWB status (read only, 41 B): u32 {?, grid w, grid h, R, G, B, ...}
 * IQ (u32 enable, u32 op (0 auto, 1 manual), the auto part (16 ISO steps),
 * then the manual part):
 *   0x1006 brightness 76 B, 0x1005 contrast 76 B: manual level u32 at 72
 *   0x100a saturation 416 B: manual level u8 at 392 (first byte of the last
 *   24 B entry)
 */
#define API_AWB_ATTR		0x1802
#define API_AWB_CT		0x1806
#define API_AWB_STATUS		0x2e09
#define AWB_ATTR_SIZE		1464
#define AWB_STATUS_SIZE		41
#define AWB_GAIN_OFF		8
#define AWB_MODE_WORD		1
#define BIAS_GRID		2
#define BIAS_MEV_PER_EV		(1000 / BIAS_GRID)

static const u32 expo_mode_hw[] = {
	[OSM_EXPO_AUTO] = 0, [OSM_EXPO_GAIN] = 2,
	[OSM_EXPO_SHUTTER] = 3, [OSM_EXPO_MANUAL] = 4,
};
static const u32 flicker_hw[] = {
	[OSM_FLICKER_OFF] = 0, [OSM_FLICKER_50HZ] = 2,
	[OSM_FLICKER_60HZ] = 1, [OSM_FLICKER_AUTO] = 3,
};

static int api_get(u32 id, u32 size, void *buf)
{
	int r = osm_isp_api_get(0, id, size, buf);

	return r ? -EIO : 0;
}

static int api_set(u32 id, u32 size, void *buf)
{
	int r = osm_isp_api_set(0, id, size, buf);

	return r ? -EIO : 0;
}

/* 3A hardware statistics (docs/ISP-STATS.md): API ids and exact sizes */
#define API_AE_HW_AVG		0x2e01
#define API_AWB_HW_AVG		0x2e07
#define API_HISTO0		0x2e02
#define API_HISTO1		0x2e03
#define AE_HW_SIZE		(8 + OSM_STATS_AE_MAX_W * OSM_STATS_AE_MAX_H * 4)
#define AWB_HW_SIZE		(8 + OSM_STATS_AWB_MAX_W * OSM_STATS_AWB_MAX_H * 3)

/* preallocated bounce buffers (the API wants the exact container size) */
static u8 *stat_ae, *stat_awb;

static int pipe_read_stats(void *priv, void *dst, u32 size)
{
	struct osm_isp_stats *s = dst;
	u32 w, h;
	int ret;

	if (size < sizeof(*s) || !stat_ae || !stat_awb)
		return -EINVAL;
	ret = api_get(API_AE_HW_AVG, AE_HW_SIZE, stat_ae);
	if (!ret)
		ret = api_get(API_AWB_HW_AVG, AWB_HW_SIZE, stat_awb);
	if (!ret)
		ret = api_get(API_HISTO0, sizeof(s->hist[0]), s->hist[0]);
	if (!ret)
		ret = api_get(API_HISTO1, sizeof(s->hist[1]), s->hist[1]);
	if (ret)
		return ret;
	s->version = OSM_STATS_VERSION;
	s->flags = 0;
	w = le32_to_cpup((__le32 *)stat_ae);
	h = le32_to_cpup((__le32 *)(stat_ae + 4));
	if (!w || !h || w > OSM_STATS_AE_MAX_W || h > OSM_STATS_AE_MAX_H)
		return -EIO;
	s->ae_w = w;
	s->ae_h = h;
	memset(s->ae, 0, sizeof(s->ae));
	memcpy(s->ae, stat_ae + 8, w * h * 4);
	w = le32_to_cpup((__le32 *)stat_awb);
	h = le32_to_cpup((__le32 *)(stat_awb + 4));
	if (!w || !h || w > OSM_STATS_AWB_MAX_W || h > OSM_STATS_AWB_MAX_H)
		return -EIO;
	s->awb_w = w;
	s->awb_h = h;
	memset(s->awb, 0, sizeof(s->awb));
	memcpy(s->awb, stat_awb + 8, w * h * 3);
	return 0;
}

static int manual_field(u32 field, u32 lo_idx, u32 hi_idx, u32 val)
{
	u32 lim[8], man[4];
	int ret = api_get(API_EXPO_LIMIT, sizeof(lim), lim);

	if (!ret)
		ret = api_get(API_MANUAL_EXPO, sizeof(man), man);
	if (ret)
		return ret;
	man[field] = clamp(val, lim[lo_idx], lim[hi_idx]);
	return api_set(API_MANUAL_EXPO, sizeof(man), man);
}

/*
 * Edit of AWB_SetAttr: mode < 0 keeps the mode, gains <= 0 keep the gains.
 * The ISP applies a set later (a get right after it still returns the old
 * struct), so the struct is read once per run and kept; ctl_lock held.
 */
static int awb_attr_edit(struct pipe *p, s32 mode, s32 red, s32 blue)
{
	__le16 *g;
	int ret;

	if (!p->awb_attr) {
		p->awb_attr = kzalloc(AWB_ATTR_SIZE, GFP_KERNEL);
		if (!p->awb_attr)
			return -ENOMEM;
		ret = api_get(API_AWB_ATTR, AWB_ATTR_SIZE, p->awb_attr);
		if (ret) {
			kfree(p->awb_attr);
			p->awb_attr = NULL;
			return ret;
		}
	}
	g = (__le16 *)(p->awb_attr + AWB_GAIN_OFF);
	if (red > 0)
		g[0] = cpu_to_le16(red);
	if (blue > 0)
		g[3] = cpu_to_le16(blue);
	if (mode >= 0)
		((__le32 *)p->awb_attr)[AWB_MODE_WORD] = cpu_to_le32(mode);
	return api_set(API_AWB_ATTR, AWB_ATTR_SIZE, p->awb_attr);
}

static const struct {
	u32 id, size;
	u32 off;	/* manual level (the manual part follows the 16 ISO steps of the auto part) */
	bool wide;	/* the level is a u32, else a u8 */
	s32 max;
} iq_api[] = {
	[0] = { 0x1006, 76, 72, true, OSM_IQ_MAX },	/* brightness */
	[1] = { 0x1005, 76, 72, true, OSM_IQ_MAX },	/* contrast */
	[2] = { 0x100a, 416, 392, false, OSM_SAT_MAX },	/* saturation */
};

/* the default restores the bin's struct, the rest selects manual at that level */
static int iq_write(struct pipe *p, u32 idx, s32 val)
{
	u32 id = iq_api[idx].id, size = iq_api[idx].size;
	u32 *w;
	u8 *b;
	int ret;

	if (val < 0 || val > iq_api[idx].max)
		return -EINVAL;
	if (!p->iq_orig[idx]) {
		if (val == OSM_IQ_DEFAULT)
			return 0;	/* untouched */
		p->iq_orig[idx] = kzalloc(size, GFP_KERNEL);
		if (!p->iq_orig[idx])
			return -ENOMEM;
		ret = api_get(id, size, p->iq_orig[idx]);
		if (ret) {
			kfree(p->iq_orig[idx]);
			p->iq_orig[idx] = NULL;
			return ret;
		}
	}
	if (val == OSM_IQ_DEFAULT)
		return api_set(id, size, p->iq_orig[idx]);
	b = kmemdup(p->iq_orig[idx], size, GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	w = (u32 *)b;
	w[0] = cpu_to_le32(1);
	w[1] = cpu_to_le32(1);
	if (iq_api[idx].wide)
		*(__le32 *)(b + iq_api[idx].off) = cpu_to_le32(val);
	else
		b[iq_api[idx].off] = val;
	ret = api_set(id, size, b);
	kfree(b);
	return ret;
}

/* ctl_lock held, 3A up */
static int ctl_write(struct pipe *p, u32 id, s32 val)
{
	u32 w[2];

	switch (id) {
	case OSM_CTRL_WB_MODE:
		if (val < 0 || val > OSM_WB_CT)
			return -EINVAL;
		return awb_attr_edit(p, val, 0, 0);
	case OSM_CTRL_WB_RED:
		return awb_attr_edit(p, -1, clamp(val, 1, 0xffff), 0);
	case OSM_CTRL_WB_BLUE:
		return awb_attr_edit(p, -1, 0, clamp(val, 1, 0xffff));
	case OSM_CTRL_WB_CT:
		w[0] = max(val, 1);
		return api_set(API_AWB_CT, 4, w);
	case OSM_CTRL_BRIGHTNESS:
	case OSM_CTRL_CONTRAST:
	case OSM_CTRL_SATURATION:
		return iq_write(p, id - OSM_CTRL_BRIGHTNESS, val);
	case OSM_CTRL_EXPO_MODE:
		if (val < 0 || val >= ARRAY_SIZE(expo_mode_hw))
			return -EINVAL;
		w[0] = expo_mode_hw[val];
		return api_set(API_EXPO_MODE, 4, w);
	case OSM_CTRL_EXPO_US:
		return manual_field(3, 0, 1, max(val, 0));
	case OSM_CTRL_GAIN:
		return manual_field(1, 4, 6, max(val, 0));
	case OSM_CTRL_BIAS:
		w[0] = DIV_ROUND_CLOSEST(val, BIAS_MEV_PER_EV);
		w[1] = BIAS_GRID;
		return api_set(API_EV_COMP, 8, w);
	case OSM_CTRL_FLICKER:
		if (val < 0 || val >= ARRAY_SIZE(flicker_hw))
			return -EINVAL;
		w[0] = flicker_hw[val];
		return api_set(API_FLICKER, 4, w);
	}
	return -EINVAL;
}

/* the first frame is out and the bin is applied: apply what was set before */
static void ctl_replay(struct pipe *p)
{
	/* values first, the mode last */
	static const u8 order[] = { OSM_CTRL_EXPO_US, OSM_CTRL_GAIN, OSM_CTRL_BIAS,
				    OSM_CTRL_FLICKER, OSM_CTRL_BRIGHTNESS, OSM_CTRL_CONTRAST,
				    OSM_CTRL_SATURATION, OSM_CTRL_WB_RED, OSM_CTRL_WB_BLUE,
				    OSM_CTRL_WB_CT, OSM_CTRL_WB_MODE, OSM_CTRL_EXPO_MODE };
	int i;

	mutex_lock(&p->ctl_lock);
	p->ctl_ready = true;
	for (i = 0; i < ARRAY_SIZE(order); i++) {
		if (!(p->ctl_mask & BIT(order[i])))
			continue;
		if (ctl_write(p, order[i], p->ctl_val[order[i]]))
			pr_warn("osm_pipe: control %u not applied\n", order[i]);
	}
	p->ctl_mask = 0;
	mutex_unlock(&p->ctl_lock);
}

static int pipe_set_ctrl(void *priv, enum osm_ctrl id, s32 val)
{
	struct pipe *p = priv;
	int ret;

	if (id >= OSM_CTRL_NUM)
		return -EINVAL;
	mutex_lock(&p->ctl_lock);
	if (p->ctl_ready) {
		ret = ctl_write(p, id, val);
	} else {
		p->ctl_val[id] = val;
		p->ctl_mask |= BIT(id);
		ret = 0;
	}
	mutex_unlock(&p->ctl_lock);
	return ret;
}

static int pipe_get_ctrl(void *priv, enum osm_ctrl id, s32 *val)
{
	struct pipe *p = priv;
	u32 w[EXPO_INFO_SIZE / 4];
	int ret, i;

	mutex_lock(&p->ctl_lock);
	if (!p->ctl_ready) {
		ret = -EAGAIN;
		goto out;
	}
	switch (id) {
	case OSM_CTRL_EXPO_MODE:
		ret = api_get(API_EXPO_MODE, 4, w);
		if (ret)
			break;
		for (i = 0; i < ARRAY_SIZE(expo_mode_hw); i++)
			if (expo_mode_hw[i] == w[0])
				break;
		/* 1 is an alias of 0 */
		*val = i < ARRAY_SIZE(expo_mode_hw) ? i : OSM_EXPO_AUTO;
		break;
	case OSM_CTRL_EXPO_US:
	case OSM_CTRL_GAIN:
		ret = api_get(API_EXPO_INFO, sizeof(w), w);
		if (!ret)
			*val = id == OSM_CTRL_GAIN ? w[3] : w[5];
		break;
	case OSM_CTRL_BIAS:
		ret = api_get(API_EV_COMP, 8, w);
		if (!ret)
			*val = (s32)w[0] * 1000 / (w[1] ? (s32)w[1] : 1);
		break;
	case OSM_CTRL_WB_RED:
	case OSM_CTRL_WB_BLUE:
		ret = api_get(API_AWB_STATUS, AWB_STATUS_SIZE, w);
		if (!ret)
			*val = w[id == OSM_CTRL_WB_RED ? 3 : 5];
		break;
	case OSM_CTRL_FLICKER:
		ret = api_get(API_FLICKER, 4, w);
		if (ret)
			break;
		for (i = 0; i < ARRAY_SIZE(flicker_hw); i++)
			if (flicker_hw[i] == w[0])
				break;
		*val = i < ARRAY_SIZE(flicker_hw) ? i : OSM_FLICKER_OFF;
		break;
	default:
		ret = -EINVAL;
	}
out:
	mutex_unlock(&p->ctl_lock);
	return ret;
}

/* zero-copy into the front's buffers: vpe=own, every port */
static int pipe_queue_buf(void *priv, u32 port, u32 idx, u64 y_dma, u64 uv_dma)
{
	if (!own)
		return -EOPNOTSUPP;
	return osm_vpe_queue(port, idx, y_dma, uv_dma);
}

static int pipe_dequeue_buf(void *priv, u32 port, u32 *idx, u64 *ts_ns)
{
	struct pipe *p = priv;
	int ret;

	if (!own)
		return -EOPNOTSUPP;
	ret = osm_vpe_dequeue(port, idx);
	*ts_ns = 0;
	if (!ret) {
		p->frames++;
		pipe_first_frame(p);
	}
	return ret;
}

static const struct osm_v4l2_backend pipe_be = {
	.name = "osm_pipe",
	.priv = &pipe_state,
	.start = pipe_start,
	.stop = pipe_stop,
	.read_frame = pipe_read_frame,
	.queue_buf = pipe_queue_buf,
	.dequeue_buf = pipe_dequeue_buf,
	.set_ctrl = pipe_set_ctrl,
	.get_ctrl = pipe_get_ctrl,
	.read_stats = pipe_read_stats,
};

static struct osm_v4l2_backend be;

/* vpe=vendor: every MI symbol of this file must have been resolved by the module loader */
static bool mi_present(void)
{
	return MI_VIF_SetDevAttr && MI_VIF_EnableDev && MI_VIF_DisableDev && MI_VIF_SetChnPortAttr &&
	       MI_VIF_EnableChnPort && MI_VIF_DisableChnPort && MI_VPE_CreateChannel &&
	       MI_VPE_DestroyChannel && MI_VPE_SetChannelParam && MI_VPE_StartChannel &&
	       MI_VPE_StopChannel && MI_VPE_SetPortMode && MI_VPE_EnablePort && MI_VPE_DisablePort &&
	       MI_SYS_IMPL_Init && MI_SYS_IMPL_Exit && MI_VIF_IMPL_Init && MI_VIF_IMPL_DeInit &&
	       MI_VPE_IMPL_Init && MI_VPE_IMPL_DeInit && MI_SYS_IMPL_BindChnPort2 &&
	       MI_SYS_IMPL_UnBindChnPort && MI_SYS_IMPL_SetChnOutputPortDepth &&
	       mi_sys_ChnOutputPortGetBufPa && mi_sys_ChnOutputPortPutBuf;
}

static int __init osm_pipe_init(void)
{
	int ret;

	if (!strcmp(vpe_mode, "own")) {
		own = true;
	} else if (strcmp(vpe_mode, "vendor")) {
		pr_err("osm_pipe: vpe=%s: want vendor or own\n", vpe_mode);
		return -EINVAL;
	} else if (!mi_present()) {
		pr_err("osm_pipe: vpe=vendor needs mi_sys, mi_vif and mi_vpe loaded (or load with vpe=own)\n");
		return -ENODEV;
	}
	mutex_init(&pipe_state.lock);
	mutex_init(&pipe_state.ctl_lock);
	mutex_init(&pipe_state.first_lock);
	be = pipe_be;
	be.owner = THIS_MODULE;
	stat_ae = kmalloc(AE_HW_SIZE, GFP_KERNEL);
	stat_awb = kmalloc(AWB_HW_SIZE, GFP_KERNEL);
	/* vpe=own: the statistics node is not offered (the ISP API path itself does not use MI, but it is untested there) */
	if (!stat_ae || !stat_awb || own)
		be.read_stats = NULL;
	if (own)
		be.name = "osm_pipe (own VPE, mhal only)";
	else
		be.name = "osm_pipe (vendor MI)";
	ret = osm_v4l2_register(&be);
	if (ret) {
		kfree(stat_ae);
		kfree(stat_awb);
	}
	return ret;
}

static void __exit osm_pipe_exit(void)
{
	osm_v4l2_unregister(&be);
	if (own && pipe_state.up)
		osm_vpe_down();
	pipe_deinit(&pipe_state);
	kfree(stat_ae);
	kfree(stat_awb);
}

module_init(osm_pipe_init);
module_exit(osm_pipe_exit);
MODULE_DESCRIPTION("osm_v4l2 backend over the SigmaStar MI modules");
MODULE_LICENSE("GPL");
