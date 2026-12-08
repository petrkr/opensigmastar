/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Metadata format SSIS of the osm_v4l2 stats node (V4L2_BUF_TYPE_META_CAPTURE):
 * the 3A hardware statistics of the SigmaStar ISP, one buffer per NV12 frame
 * with the sequence and timestamp of that frame. Driver private, not in
 * videodev2.h. Little endian, layout and units: docs/ISP-STATS.md.
 */
#ifndef OSM_V4L2_META_H
#define OSM_V4L2_META_H

#include <linux/types.h>
#include <linux/videodev2.h>

#define V4L2_META_FMT_SSIS	v4l2_fourcc('S', 'S', 'I', 'S')

#define OSM_STATS_VERSION	1
#define OSM_STATS_AE_MAX_W	128	/* the AE container holds up to 128 x 90 zones */
#define OSM_STATS_AE_MAX_H	90
#define OSM_STATS_AWB_MAX_W	128
#define OSM_STATS_AWB_MAX_H	90
#define OSM_STATS_HIST_BINS	128

struct osm_isp_stats {
	__u32 version;		/* 0x00 OSM_STATS_VERSION */
	__u32 flags;		/* 0x04 reserved, 0 */
	__u16 ae_w, ae_h;	/* 0x08 valid AE grid (32 x 32) */
	__u16 awb_w, awb_h;	/* 0x0c valid AWB grid (128 x 90) */
	/* 0x10: ae_h rows of ae_w zones, 4 B each: R, G, B, Y (after WB gain) */
	__u8 ae[OSM_STATS_AE_MAX_W * OSM_STATS_AE_MAX_H * 4];
	/* 0xb410: awb_h rows of awb_w zones, 3 B each: R, G, B (before WB gain) */
	__u8 awb[OSM_STATS_AWB_MAX_W * OSM_STATS_AWB_MAX_H * 3];
	/* 0x13b10: two windows of 128 bins */
	__u16 hist[2][OSM_STATS_HIST_BINS];
};	/* 0x13d10 = 81168 B */

#endif
