/* SPDX-License-Identifier: GPL-2.0 */
#ifndef OSM_VPE_BACKEND_H
#define OSM_VPE_BACKEND_H

#include <linux/types.h>

/*
 * Own VPE backend of osm_pipe (osm_pipe.ko parameter vpe=own, docs/MISYS-PLAN.md step 4):
 * sensor -> VIF -> ISP (3A) -> SCL ports 0..2 driven with the mhal entry points only, no
 * mi_sys/mi_vif/mi_vpe. The ports are NV12 (stride = width) of any size the own SCL makes
 * from the 3840x2160 ISP output; port 2 is wired behind port 1 (osm_pipe_main.c checks the
 * sizes). Zero-copy into the buffers of the front, per port; the copy path (own_zc=0) is
 * port 0 only.
 */
#define OSM_VPE_IN_W	3840
#define OSM_VPE_IN_H	2160

/*
 * Bring the pipeline base up: sensor (pad snr) at fps, VIF, ISP + 3A (the tuning bin
 * isp_bin, may be empty, is applied after the camera opened), SCL instance. No port
 * runs yet. 0 or a negative errno; on error everything is unwound.
 */
int osm_vpe_up(u32 snr, const char *isp_bin, u32 fps);
/* Ports still started are dropped; SCL first, then ISP, sensor, VIF; releases cmdq1. Idempotent. */
void osm_vpe_down(void);
/*
 * Start / stop a port (0..2) of the running pipeline: width x height NV12. Ports run
 * independently of each other; stop drains only the frames of that port. Errors of
 * start: -ENODEV (down), -EBUSY (started), -EOPNOTSUPP (own_zc=0 and port > 0), -EINVAL
 * (port, size), -ENOMEM.
 */
int osm_vpe_port_start(u32 port, u32 width, u32 height);
void osm_vpe_port_stop(u32 port);
/*
 * Zero-copy (module parameter own_zc=1): SCL frames are DMAed straight into the
 * buffers the caller queues. y_dma/uv_dma are bus addresses of the buffer's planes
 * (stride = width). Errors: -EOPNOTSUPP (own_zc=0), -ENODEV (port not started),
 * -ENOSPC (all slots used), -EBUSY (idx queued already). A port without a queued
 * buffer is left out of the frame, no memory is written.
 */
int osm_vpe_queue(u32 port, u32 idx, u64 y_dma, u64 uv_dma);
/*
 * Oldest filled buffer of the port in completion order (none is dropped): 0 and *idx,
 * -EAGAIN when none arrived within about 200 ms, -ENODEV when the port is stopped.
 * *idx is U32_MAX on errors.
 */
int osm_vpe_dequeue(u32 port, u32 *idx);
/*
 * Copy the newest completed frame of the port (Y plane, UV plane, stride = width) out of
 * its SCL ring (own_zc=0). -EAGAIN when none arrived within about 200 ms, -ENODEV when
 * the port is stopped.
 */
int osm_vpe_read(u32 port, void *y, u32 ysize, void *uv, u32 uvsize);

#endif
