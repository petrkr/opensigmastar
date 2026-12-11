// SPDX-License-Identifier: GPL-2.0
/*
 * VENC (H.264/H.265 encoder host interface) tripwires, linked into mhal.ko
 * with scripts/relink.py --venc own (make VENC=own): the 16 MHAL_MFE_* (H.264)
 * and 16 MHAL_MHE_* (H.265) entry points of VENC_CUT are undefined in the blob
 * and defined here. The default path encodes with the mainline wave5 driver
 * and the vendor venc platform driver is patched away (osm,novenc), so nobody
 * should call them. A call logs once per symbol and returns the failure the
 * blob itself returns without a device (movs r0, #8 in the vendor
 * MHAL_*_CreateDevice etc.; IsrProc returns 0 there).
 *
 * Part of the proprietary-tainted mhal module: only _printk (EXPORT_SYMBOL) is
 * used; the symbols are exported with plain EXPORT_SYMBOL (as the shim does,
 * mi_venc imports them).
 */
#include <linux/module.h>
#include <linux/printk.h>
#include <linux/types.h>

#define OSM_VENC_FAIL	8	/* what the vendor entry points return without a device */

#define X(E, F, RET) \
	u32 MHAL_##E##_##F(void) \
	{ \
		pr_warn_once("osm tripwire: MHAL_" #E "_" #F " called (caller %pS)\n", \
			     __builtin_return_address(0)); \
		return RET; \
	} \
	EXPORT_SYMBOL(MHAL_##E##_##F);

#define VENC_FUNCS(E) \
	X(E, CheckInstanceStatus, OSM_VENC_FAIL) X(E, CreateDevice, OSM_VENC_FAIL) \
	X(E, CreateInstance, OSM_VENC_FAIL) X(E, DestroyDevice, OSM_VENC_FAIL) \
	X(E, DestroyInstance, OSM_VENC_FAIL) X(E, EncodeAddOutBuff, OSM_VENC_FAIL) \
	X(E, EncodeCancel, OSM_VENC_FAIL) X(E, EncodeFrameDone, OSM_VENC_FAIL) \
	X(E, EncodeOneFrame, OSM_VENC_FAIL) X(E, GetDevConfig, OSM_VENC_FAIL) \
	X(E, GetEngStatus, OSM_VENC_FAIL) X(E, GetParam, OSM_VENC_FAIL) \
	X(E, IsrProc, 0) X(E, QueryBufSize, OSM_VENC_FAIL) \
	X(E, SetDevConfig, OSM_VENC_FAIL) X(E, SetParam, OSM_VENC_FAIL)

VENC_FUNCS(MFE)
VENC_FUNCS(MHE)
