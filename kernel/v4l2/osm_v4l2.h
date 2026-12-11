/* SPDX-License-Identifier: GPL-2.0 */
#ifndef OSM_V4L2_H
#define OSM_V4L2_H

#include <linux/types.h>

/*
 * Image controls of the backend (3A of the kernel ISP). Units are the
 * backend's own, not V4L2's: exposure in us, gain as a fixed-point
 * multiplier with 1024 = 1.0x, bias in nominal milli-EV (see osm_pipe_main.c),
 * flicker as a mode. Values are accepted only while the pipeline runs.
 */
enum osm_ctrl {
	OSM_CTRL_EXPO_MODE,	/* enum osm_expo_mode */
	OSM_CTRL_EXPO_US,	/* shutter time used by the fixed-shutter modes */
	OSM_CTRL_GAIN,		/* sensor gain used by the fixed-gain modes */
	OSM_CTRL_BIAS,		/* auto exposure bias, milli-EV */
	OSM_CTRL_FLICKER,	/* enum osm_flicker */
	OSM_CTRL_WB_MODE,	/* enum osm_wb_mode */
	OSM_CTRL_WB_RED,	/* red gain of the manual gain mode, 1024 = 1.0x (get: AWB result) */
	OSM_CTRL_WB_BLUE,	/* blue gain, same unit */
	OSM_CTRL_WB_CT,		/* colour temperature of the CT mode, Kelvin */
	OSM_CTRL_BRIGHTNESS,	/* IQ level, the vendor "manual" scale (OSM_IQ_*) */
	OSM_CTRL_CONTRAST,
	OSM_CTRL_SATURATION,
	OSM_CTRL_NUM
};

enum osm_wb_mode {
	OSM_WB_AUTO,		/* AWB runs */
	OSM_WB_GAINS,		/* fixed red/blue gains */
	OSM_WB_CT,		/* fixed colour temperature */
};

/*
 * IQ levels: the default value restores what the tuning bin has set (its
 * ISO dependent "auto" curves), any other value selects the manual level.
 */
#define OSM_IQ_DEFAULT		50
#define OSM_IQ_MAX		100
#define OSM_SAT_MAX		127

enum osm_expo_mode {
	OSM_EXPO_AUTO,		/* shutter and gain automatic */
	OSM_EXPO_SHUTTER,	/* shutter fixed, gain automatic */
	OSM_EXPO_GAIN,		/* gain fixed, shutter automatic */
	OSM_EXPO_MANUAL,	/* both fixed */
};

enum osm_flicker {
	OSM_FLICKER_OFF,	/* no avoidance, shutter not quantized */
	OSM_FLICKER_50HZ,
	OSM_FLICKER_60HZ,
	OSM_FLICKER_AUTO,
};

/*
 * Backend of the osm_v4l2 capture device (osm_pipe.ko registers one).
 * Split in two modules because a module that uses symbols of the
 * proprietary vendor modules cannot use GPL-only symbols (V4L2, vb2), and
 * a module using symbols of such a module is tainted the same way: the
 * front only knows this callback table, it never links to the backend.
 * All callbacks run in process context.
 */
struct osm_v4l2_backend {
	struct module *owner;
	const char *name;
	void *priv;
	/*
	 * Start VPE output port `port` with NV12 frames of width x height at
	 * fps. The ports run independently; the backend brings the shared
	 * pipeline up for the first user (which picks the sensor mode) and
	 * down with the last one. -EBUSY when the port is in use (by another
	 * start()), -EINVAL when the size is not a valid
	 * down-scale of the running pipeline's output.
	 */
	int (*start)(void *priv, u32 port, u32 width, u32 height, u32 fps);
	void (*stop)(void *priv, u32 port);
	/*
	 * Copy one NV12 frame (stride = width) of port into y (ysize bytes: luma) and
	 * uv (uvsize bytes: interleaved chroma, half the rows). -EAGAIN when no frame arrived within about
	 * 200 ms, other errors are fatal for that buffer. *ts_ns is the
	 * capture time (ktime_get_ns() timebase) or 0 for "now" (the front stamps it;
	 * a backend using vendor symbols cannot call ktime_get()).
	 */
	int (*read_frame)(void *priv, u32 port, void *y, u32 ysize, void *uv,
			  u32 uvsize, u64 *ts_ns);
	/*
	 * Optional zero-copy pair (pull model), used instead of read_frame when
	 * the first queue_buf of a node does not return -EOPNOTSUPP.
	 *
	 * queue_buf: hand vb2 buffer idx (its index in the queue) to the
	 * backend, which DMAs one NV12 frame (stride = width) into it: luma at
	 * y_dma, chroma at uv_dma (bus addresses of the front's device, the
	 * front checked the plane sizes for the node's format). 0, or
	 * -EOPNOTSUPP (zero-copy not possible for this port/mode: the front
	 * uses read_frame for the node), -ENODEV (pipeline down), -ENOSPC (the
	 * backend holds as many buffers as it can), -EBUSY (idx is held
	 * already). On an error the buffer is not held.
	 *
	 * dequeue_buf: wait up to about 200 ms for the oldest filled buffer
	 * (completion order, none is dropped). 0 with *idx = the buffer and
	 * *ts_ns = capture time (as read_frame; 0 = the front stamps it).
	 * -EAGAIN: timeout, -ENODEV: pipeline down; both leave *idx unset.
	 * Any other error is fatal for the buffer named by *idx (the front
	 * returns it to vb2 with an error) or, with *idx == U32_MAX, for no
	 * buffer in particular (the front retries after a pause).
	 *
	 * After stop() returns the backend holds none of the buffers and the
	 * hardware does not write them any more; buffers it still held are
	 * forgotten (the front returns them to vb2). Both callbacks are
	 * called from the capture thread of the node only, never after stop().
	 */
	int (*queue_buf)(void *priv, u32 port, u32 idx, u64 y_dma, u64 uv_dma);
	int (*dequeue_buf)(void *priv, u32 port, u32 *idx, u64 *ts_ns);
	/*
	 * Image controls (pipeline-wide). set_ctrl may be called right after start(): the
	 * backend keeps the value until the 3A accepts it. get_ctrl returns
	 * the value in effect (EXPO_US/GAIN: the current exposure) or
	 * -EAGAIN while the 3A is not up yet.
	 */
	int (*set_ctrl)(void *priv, enum osm_ctrl id, s32 val);
	int (*get_ctrl)(void *priv, enum osm_ctrl id, s32 *val);
	/*
	 * Optional: fill dst (size bytes, a struct osm_isp_stats of
	 * osm_v4l2_meta.h) with the ISP 3A statistics of the latest frame.
	 * Called from the capture thread of one streaming NV12 port after each
	 * of its frames, only while the stats node streams.
	 */
	int (*read_stats)(void *priv, void *dst, u32 size);
};

int osm_v4l2_register(const struct osm_v4l2_backend *be);
void osm_v4l2_unregister(const struct osm_v4l2_backend *be);

#endif
