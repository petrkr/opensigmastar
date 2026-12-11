/* SPDX-License-Identifier: GPL-2.0 */
#ifndef OSM_VPE_BACKEND_H
#define OSM_VPE_BACKEND_H

#include <linux/types.h>

/*
 * Own VPE backend of osm_pipe (osm_pipe.ko parameter vpe=own, docs/MISYS-PLAN.md
 * stage 4a): sensor -> VIF -> ISP (3A) -> SCL port 0 driven with the mhal entry
 * points only, no mi_sys/mi_vif/mi_vpe. Port 0, NV12, 1920x1080.
 */
#define OSM_VPE_W	1920
#define OSM_VPE_H	1080

/*
 * Bring the pipeline up: sensor (pad snr) at fps, VIF, ISP + 3A (the tuning bin
 * isp_bin, may be empty, is applied after the camera opened), SCL, frames start to
 * arrive. 0 or a negative errno; on error everything is unwound.
 */
int osm_vpe_up(u32 snr, const char *isp_bin, u32 fps);
/* SCL first, then ISP, sensor, VIF; releases cmdq1 and the buffers. Idempotent. */
void osm_vpe_down(void);
/*
 * Zero-copy (module parameter own_zc=1): SCL frames are DMAed straight into the
 * buffers the caller queues. y_dma/uv_dma are bus addresses of the buffer's planes
 * (stride = width). Errors: -EOPNOTSUPP (own_zc=0), -ENODEV (down), -ENOSPC (all
 * slots used), -EBUSY (idx queued already).
 */
int osm_vpe_queue(u32 idx, u64 y_dma, u64 uv_dma);
/*
 * Oldest filled buffer in completion order (none is dropped): 0 and *idx, -EAGAIN when
 * none arrived within about 200 ms, -ENODEV when down. *idx is U32_MAX on errors.
 */
int osm_vpe_dequeue(u32 *idx);
/*
 * Copy the newest completed frame (Y plane, UV plane, stride = width) out of the
 * SCL ring. -EAGAIN when none arrived within about 200 ms, -ENODEV when down.
 */
int osm_vpe_read(void *y, u32 ysize, void *uv, u32 uvsize);

#endif
