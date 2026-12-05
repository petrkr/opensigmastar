// SPDX-License-Identifier: GPL-2.0
/*
 * Own scaler (SCL) code for the mhal blob, linked into mhal.ko with
 * scripts/relink.py --scl own (make SCL=own). It provides the MHalVpe*Scl*
 * entry points that mi_vpe imports (SCL_CUT in relink.py). The blob's SCL
 * init (MHalVpeInit: clocks, default registers) is kept, everything that
 * mi_vpe calls per channel and per frame is done here.
 *
 * What the hardware needs (measured on the running stream, see KNOWHOW "SCL spec"):
 *  - per frame, queued into the CMDQ engine 1 of mi_sys (interface handed in by
 *    Process/SetWaitDone): the register program of the port (prog0..2), a wait for
 *    the SC_TRIG0 event (the ISP frame end), then the frame bookkeeping (prog3..5).
 *    Only the DMA addresses and the frame counter change from frame to frame.
 *  - the interrupt: the vendor mask 0x7feb of bank 0x1218 and the decode of the flag
 *    word into the types mi_vpe's ISR expects (1 = 0x10, 2 = 0x04, 8 = 0x8000)
 *  - the QP histogram counter read.
 *
 * Only the verified configurations are supported: ISP output 3840x2160, ports
 * NV12 or YUYV with any even down-scale (up to 6:1 per axis) or 1:1 in both axes, any port set;
 * with ports 1 and 2 on, port 2 scales the port 1 output (Divinus: port 0 H.264, port 1 MJPEG
 * stream or JPEG snapshot, port 2 JPEG snapshot with MJPEG on; V4L2 H.264 node = port 1 NV12,
 * V4L2 MJPEG node = port 2 YUYV). Ports 1 + 2 without port 0 are composed but not measured.
 * Everything else warns and returns 0 (MHAL boolean failure; success is 1).
 * Mirror/flip/rotation are not used.
 *
 * Part of the proprietary-tainted mhal module: no GPL-only kernel symbols.
 */
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <linux/types.h>

extern void __iomem *osm_riu;
/* blob helper: IRQ number of SCL instance (handle id) */
extern unsigned int DrvSclIfGetIrqNum(unsigned int id);

struct scl_reg { u32 addr; u16 val; u16 mask; };

/* ISP output = scaler input (the only one verified) and the supported scaling range */
#define SCL_IN_W	3840
#define SCL_IN_H	2160
#define SCL_MAX_RATIO	6	/* in / out per axis, verified up to 6 */

static int sclown_log;
module_param(sclown_log, int, 0644);

/* register of the vendor notation: bank << 8 | byte offset (16 bit regs, 4 byte stride) */
static void __iomem *rp(u32 a)
{
	return osm_riu + (a >> 8) * 0x200 + ((a & 0xff) >> 1) * 4;
}

static u16 r16(u32 a) { return readw(rp(a)); }
static void w16m(u32 a, u16 v, u16 m) { writew((readw(rp(a)) & ~m) | (v & m), rp(a)); }

/*
 * Register map (vendor notation bank << 8 | byte offset, p = port 0..2). Names are ours; meaning
 * from the measured programs and the vendor code, [A] where only the correlation is known.
 */
/* 0x1210/11/12: HVSP scaler of port p */
#define HVSP(p, r)		(0x121000 + 0x100 * (p) + (r))
#define  HVSP_HPHASE_LO		0x02	/* H initial phase, 8.16 fixed point: bits 15..0 */
#define  HVSP_HPHASE_HI		0x04	/* bits 23..16 */
#define  HVSP_VPHASE_LO		0x06
#define  HVSP_VPHASE_HI		0x08
#define  HVSP_HSTEP_LO		0x0e	/* H step in << 20 / out (4.16 of ratio * 16): bits 15..0 */
#define  HVSP_HSCALE		0x10	/* bit 8 H scaling enable, bits 7..0 = step bits 23..16 */
#define  HVSP_VSTEP_LO		0x12
#define  HVSP_VSCALE		0x14	/* bit 8 V scaling enable, bits 7..0 = step bits 23..16 */
#define  HVSP_FILTER		0x16	/* Y/C H/V filter mode (0x4343 scaling, 0x0800 1:1) */
#define  HVSP_DITHER		0x18	/* dither / coring enables (0xcfc3 scaling, 0x8080 1:1) */
#define  HVSP_IN_W		0x40
#define  HVSP_IN_H		0x42
#define  HVSP_OUT_W		0x44
#define  HVSP_OUT_H		0x46
#define  HVSP_HITCNT		0xa4	/* 32 bit output counter (MHAL QP histogram) */
/* 0x1213/14: DMA write channel of port p (port 1 shares the bank of port 0 at + 0x90) */
#define DMA_CH(p)		((p) == 2 ? 0x121400 : 0x121300 + 0x90 * (p))
#define  DMA_Y			0x10	/* Y base >> 3, 32 bit */
#define  DMA_C			0x20	/* C base >> 3 (YUYV: Y + 2) */
#define  DMA_RING		0x30	/* bits 4..3 ring buffer max index (0: single buffer) */
#define  DMA_W			0x34
#define  DMA_H			0x36
#define  DMA_FMT		0x3c	/* bit 3 422 -> 420 (NV12), bit 2 set */
#define DMA_CTRL(p)		((p) == 2 ? 0x121402 : 0x121302 + 6 * (p))
#define  DMA_CTRL_EN		0x8000
#define  DMA_CTRL_YUYV		0x4000	/* 422 packed */
#define  DMA_CTRL_FIRE		0x0040	/* write this frame [A: from the vendor flip program] */
#define DMA_V(p)		(0x122570 + 0x20 * (p))	/* V base for 3-plane formats, 0 here */
#define DMA_LINE_Y(p)		((p) == 0 ? 0x1215a8 : (p) == 1 ? 0x1215b0 : 0x1215e2)	/* [A] line size */
#define DMA_LINE_C(p)		((p) == 0 ? 0x1215b4 : (p) == 1 ? 0x1215bc : 0x1215e6)	/* [A], 0 for YUYV */
#define DMA_PORT_MASK		0x1215a6	/* [A] port bits 0x01, 0x10, 0x80: line != width */
#define DMA_PORT_EN		0x121566	/* [A] bit p = port enabled, bit 0 and 4 always set */
/* 0x1219: crop windows; window w at + 0x10 * w, the port uses window 0, 1 resp. 3 */
#define CROP(p, r)		(0x121900 + ((p) == 2 ? 0x30 : 0x10 * (p)) + (r))
#define  CROP_EN		0x00	/* bit 0 */
#define  CROP_IN_W		0x02
#define  CROP_IN_H		0x04
#define  CROP_X			0x06
#define  CROP_W			0x08
#define  CROP_Y			0x0a
#define  CROP_H			0x0c
/* 0x1218: SC top: IRQ, CMDQ handshake */
#define SCL_HS_FORCE		0x121804	/* handshake force bits */
#define SCL_PORT_MASK		0x1218cc	/* [A] nibble per port, written 0 */
#define SCL_IRQ_MASK		0x121810
#define SCL_IRQ_CLEAR		0x121820
#define SCL_IRQ_FLAG		0x121826
#define SCL_IRQ_FLAG_HI		0x121828
#define SCL_IRQ_BITS		0x8014	/* types 0x10, 0x04, 0x8000 */
#define SCL_CMDQ_IRQ_MASK	0x121838	/* [A] */
#define SCL_CMDQ_IRQ_CLEAR	0x12183c
#define SCL_EV_TRIG0		0x18	/* logical CMDQ event SC_TRIG0 */
/* software state shared by the vendor driver and the CMDQ program, no hardware consumer */
#define SW_STATE		0x1210b0	/* bit 0 CMDQ idle, bit 1 blanking */
#define SW_FRAME_A		0x1210b4	/* frame number before the wait */
#define SW_FRAME_B		0x1210b6	/* frame number after the wait */
#define SW_FRAME		0x1210ba	/* frame number, written directly */
#define SW_PORT_REQ		0x1211b4	/* enabled ports of the frame */
#define SW_PORT_PEND		0x1211b6	/* per port request pending */

/* register program for 3840x2160 -> 1920x1080 NV12 (see KNOWHOW), the addresses
 * 0x121310/12 (Y) and 0x121320/22 (UV) are patched per frame, 0x1210b4/b6 hold the frame number */
static const struct scl_reg prog0[] = {
	{ 0x1210b0, 0x0000, 0x0001 }, { 0x1210b4, 0x0001, 0xffff }, { 0x1210b2, 0x0000, 0x0002 },
};

static const struct scl_reg prog1[] = {
	{ 0x121804, 0x0000, 0x4303 }, { 0x121302, 0x9f83, 0xd880 }, { 0x121308, 0x9f83, 0xd880 },
	{ 0x121402, 0x9f83, 0xd880 }, { 0x122fba, 0x0000, 0x0051 }, { 0x122f22, 0x0000, 0x0051 },
	{ 0x122fa2, 0x1000, 0x0007 }, { 0x121330, 0x0800, 0x0038 }, { 0x12133c, 0x000c, 0x000c },
	{ 0x122540, 0x7000, 0x0027 }, { 0x122fbe, 0x0000, 0x3303 }, { 0x122fc0, 0x0000, 0x3303 },
	{ 0x122fc2, 0x0000, 0x3303 }, { 0x122fc4, 0x0000, 0x00ff }, { 0x122fb8, 0x0000, 0x0051 },
	{ 0x122fbc, 0x0000, 0x0051 }, { 0x121900, 0x0003, 0x0001 }, { 0x121902, 0x0f00, 0x1fff },
	{ 0x121904, 0x0870, 0x1fff }, { 0x121906, 0x0000, 0x1fff }, { 0x121908, 0x0f00, 0x1fff },
	{ 0x12190a, 0x0000, 0x1fff }, { 0x12190c, 0x0870, 0x1fff }, { 0x121010, 0x0120, 0x01ff },
	{ 0x121016, 0x4343, 0xffff }, { 0x121018, 0xcfc3, 0xcfc3 }, { 0x12100e, 0x0000, 0xffff },
	{ 0x121002, 0x0000, 0xffff }, { 0x121004, 0x0008, 0x00ff }, { 0x121014, 0x0120, 0x01ff },
	{ 0x121012, 0x0000, 0xffff }, { 0x121006, 0x0000, 0xffff }, { 0x121008, 0x0008, 0x00ff },
	{ 0x121040, 0x0f00, 0x1fff }, { 0x121042, 0x0870, 0x0fff }, { 0x121044, 0x0780, 0x3fff },
	{ 0x121046, 0x0438, 0x1fff }, { 0x121334, 0x0780, 0xffff }, { 0x121336, 0x0438, 0xffff },
	{ 0x1213c0, 0x0800, 0x0038 }, { 0x1213cc, 0x000c, 0x000c }, { 0x122548, 0x7000, 0x0027 },
	{ 0x122fc8, 0x0000, 0x00ff }, { 0x121910, 0x0002, 0x0001 }, { 0x121912, 0x0f00, 0x1fff },
	{ 0x121914, 0x0870, 0x1fff }, { 0x121916, 0x0000, 0x1fff }, { 0x121918, 0x0f00, 0x1fff },
	{ 0x12191a, 0x0000, 0x1fff }, { 0x12191c, 0x0870, 0x1fff }, { 0x121110, 0x0000, 0x01ff },
	{ 0x121116, 0x0800, 0xffff }, { 0x121118, 0x8080, 0xcfc3 }, { 0x12110e, 0x0000, 0xffff },
	{ 0x121102, 0x0000, 0xffff }, { 0x121104, 0x0000, 0x00ff }, { 0x121114, 0x0000, 0x01ff },
	{ 0x121112, 0x0000, 0xffff }, { 0x121106, 0x0000, 0xffff }, { 0x121108, 0x0000, 0x00ff },
	{ 0x121140, 0x0f00, 0x1fff }, { 0x121142, 0x0870, 0x0fff }, { 0x121144, 0x0f00, 0x3fff },
	{ 0x121146, 0x0870, 0x1fff }, { 0x1213c4, 0x0f00, 0xffff }, { 0x1213c6, 0x0870, 0xffff },
	{ 0x121430, 0x0800, 0x0038 }, { 0x12143c, 0x000c, 0x000c }, { 0x122550, 0x7000, 0x0027 },
	{ 0x122fca, 0x0000, 0x00ff }, { 0x121930, 0x0002, 0x0001 }, { 0x121932, 0x0f00, 0x1fff },
	{ 0x121934, 0x0870, 0x1fff }, { 0x121936, 0x0000, 0x1fff }, { 0x121938, 0x0f00, 0x1fff },
	{ 0x12193a, 0x0000, 0x1fff }, { 0x12193c, 0x0870, 0x1fff }, { 0x121210, 0x0000, 0x01ff },
	{ 0x121216, 0x0800, 0xffff }, { 0x121218, 0x8080, 0xcfc3 }, { 0x12120e, 0x0000, 0xffff },
	{ 0x121202, 0x0000, 0xffff }, { 0x121204, 0x0000, 0x00ff }, { 0x121214, 0x0000, 0x01ff },
	{ 0x121212, 0x0000, 0xffff }, { 0x121206, 0x0000, 0xffff }, { 0x121208, 0x0000, 0x00ff },
	{ 0x121240, 0x0f00, 0x1fff }, { 0x121242, 0x0870, 0x0fff }, { 0x121244, 0x0f00, 0x3fff },
	{ 0x121246, 0x0870, 0x1fff }, { 0x121434, 0x0f00, 0xffff }, { 0x121436, 0x0870, 0xffff },
	{ 0x121310, 0x8e00, 0xffff }, { 0x121312, 0x00c5, 0xffff }, { 0x121320, 0x8a00, 0xffff },
	{ 0x121322, 0x00c9, 0xffff }, { 0x122570, 0x0000, 0xffff }, { 0x122572, 0x0000, 0xffff },
	{ 0x1215a6, 0x0000, 0x0001 }, { 0x1215a8, 0x0780, 0xffff }, { 0x1215b4, 0x0780, 0xffff },
	{ 0x1218ca, 0x0003, 0xffff }, { 0x1218cc, 0x0000, 0x000f }, { 0x1218d0, 0x0000, 0xffff },
	{ 0x1218d2, 0x0000, 0xffff }, { 0x1218d4, 0x0000, 0xffff }, { 0x1218d6, 0x0000, 0xffff },
	{ 0x1218d8, 0x0000, 0xffff }, { 0x1218da, 0x0000, 0xffff }, { 0x1218dc, 0x0000, 0xffff },
	{ 0x1218de, 0x0000, 0xffff }, { 0x121566, 0x0011, 0x0001 },
};

/* the same with the second port (JPEG, 1920x1080 YUYV 4:2:2) enabled */
static const struct scl_reg prog1b[] = {
	{ 0x121804, 0x0000, 0x4303 }, { 0x121302, 0x9f83, 0xd880 }, { 0x121308, 0xdf83, 0xd880 },
	{ 0x121402, 0x9f83, 0xd880 }, { 0x122fba, 0x0000, 0x0051 }, { 0x122f22, 0x0000, 0x0051 },
	{ 0x122fa2, 0x1000, 0x0007 }, { 0x121330, 0x0800, 0x0038 }, { 0x12133c, 0x000c, 0x000c },
	{ 0x122540, 0x7000, 0x0027 }, { 0x122fbe, 0x0000, 0x3303 }, { 0x122fc0, 0x0000, 0x3303 },
	{ 0x122fc2, 0x0000, 0x3303 }, { 0x122fc4, 0x0000, 0x00ff }, { 0x122fb8, 0x0000, 0x0051 },
	{ 0x122fbc, 0x0000, 0x0051 }, { 0x121900, 0x0003, 0x0001 }, { 0x121902, 0x0f00, 0x1fff },
	{ 0x121904, 0x0870, 0x1fff }, { 0x121906, 0x0000, 0x1fff }, { 0x121908, 0x0f00, 0x1fff },
	{ 0x12190a, 0x0000, 0x1fff }, { 0x12190c, 0x0870, 0x1fff }, { 0x121010, 0x0120, 0x01ff },
	{ 0x121016, 0x4343, 0xffff }, { 0x121018, 0xcfc3, 0xcfc3 }, { 0x12100e, 0x0000, 0xffff },
	{ 0x121002, 0x0000, 0xffff }, { 0x121004, 0x0008, 0x00ff }, { 0x121014, 0x0120, 0x01ff },
	{ 0x121012, 0x0000, 0xffff }, { 0x121006, 0x0000, 0xffff }, { 0x121008, 0x0008, 0x00ff },
	{ 0x121040, 0x0f00, 0x1fff }, { 0x121042, 0x0870, 0x0fff }, { 0x121044, 0x0780, 0x3fff },
	{ 0x121046, 0x0438, 0x1fff }, { 0x121334, 0x0780, 0xffff }, { 0x121336, 0x0438, 0xffff },
	{ 0x1213c0, 0x0800, 0x0038 }, { 0x1213cc, 0x0004, 0x000c }, { 0x122548, 0x7000, 0x0027 },
	{ 0x122fc8, 0x0000, 0x00ff }, { 0x121910, 0x0002, 0x0001 }, { 0x121912, 0x0f00, 0x1fff },
	{ 0x121914, 0x0870, 0x1fff }, { 0x121916, 0x0000, 0x1fff }, { 0x121918, 0x0f00, 0x1fff },
	{ 0x12191a, 0x0000, 0x1fff }, { 0x12191c, 0x0870, 0x1fff }, { 0x121110, 0x0120, 0x01ff },
	{ 0x121116, 0x4343, 0xffff }, { 0x121118, 0xcfc3, 0xcfc3 }, { 0x12110e, 0x0000, 0xffff },
	{ 0x121102, 0x0000, 0xffff }, { 0x121104, 0x0008, 0x00ff }, { 0x121114, 0x0120, 0x01ff },
	{ 0x121112, 0x0000, 0xffff }, { 0x121106, 0x0000, 0xffff }, { 0x121108, 0x0008, 0x00ff },
	{ 0x121140, 0x0f00, 0x1fff }, { 0x121142, 0x0870, 0x0fff }, { 0x121144, 0x0780, 0x3fff },
	{ 0x121146, 0x0438, 0x1fff }, { 0x1213c4, 0x0780, 0xffff }, { 0x1213c6, 0x0438, 0xffff },
	{ 0x121430, 0x0800, 0x0038 }, { 0x12143c, 0x000c, 0x000c }, { 0x122550, 0x7000, 0x0027 },
	{ 0x122fca, 0x0000, 0x00ff }, { 0x121930, 0x0002, 0x0001 }, { 0x121932, 0x0780, 0x1fff },
	{ 0x121934, 0x0438, 0x1fff }, { 0x121936, 0x0000, 0x1fff }, { 0x121938, 0x0f00, 0x1fff },
	{ 0x12193a, 0x0000, 0x1fff }, { 0x12193c, 0x0870, 0x1fff }, { 0x121210, 0x0108, 0x01ff },
	{ 0x121216, 0x4b43, 0xffff }, { 0x121218, 0x8f83, 0xcfc3 }, { 0x12120e, 0x0000, 0xffff },
	{ 0x121202, 0x0000, 0xffff }, { 0x121204, 0x0000, 0x00ff }, { 0x121214, 0x0108, 0x01ff },
	{ 0x121212, 0x0000, 0xffff }, { 0x121206, 0x0000, 0xffff }, { 0x121208, 0x0000, 0x00ff },
	{ 0x121240, 0x0780, 0x1fff }, { 0x121242, 0x0438, 0x0fff }, { 0x121244, 0x0f00, 0x3fff },
	{ 0x121246, 0x0870, 0x1fff }, { 0x121434, 0x0f00, 0xffff }, { 0x121436, 0x0870, 0xffff },
	{ 0x121310, 0x8e00, 0xffff }, { 0x121312, 0x00c5, 0xffff }, { 0x121320, 0x8a00, 0xffff },
	{ 0x121322, 0x00c9, 0xffff }, { 0x122570, 0x0000, 0xffff }, { 0x122572, 0x0000, 0xffff },
	{ 0x1215a6, 0x0000, 0x0011 }, { 0x1215a8, 0x0780, 0xffff }, { 0x1215b4, 0x0780, 0xffff },
	{ 0x1218ca, 0x0003, 0xffff }, { 0x1218cc, 0x0000, 0x00ff }, { 0x1218d0, 0x0000, 0xffff },
	{ 0x1218d2, 0x0000, 0xffff }, { 0x1218d4, 0x0000, 0xffff }, { 0x1218d6, 0x0000, 0xffff },
	{ 0x1218d8, 0x0000, 0xffff }, { 0x1218da, 0x0000, 0xffff }, { 0x1218dc, 0x0000, 0xffff },
	{ 0x1218de, 0x0000, 0xffff }, { 0x121566, 0x0013, 0x0003 }, { 0x1213a0, 0xaa00, 0xffff },
	{ 0x1213a2, 0x0106, 0xffff }, { 0x1213b0, 0xaa02, 0xffff }, { 0x1213b2, 0x0106, 0xffff },
	{ 0x122590, 0x0000, 0xffff }, { 0x122592, 0x0000, 0xffff }, { 0x1215b0, 0x0780, 0xffff },
	{ 0x1215bc, 0x0000, 0xffff },
};

/* port 2 alone (V4L2 MJPEG node, 1920x1080 YUYV 4:2:2), measured with the vendor code: the port 0
 * program with HVSP 0x1212 / DMA 0x1214 in the roles of 0x1210 / 0x1213, Y at 0x121410/12 and Y + 2
 * at 0x121420/22 patched per frame. Sizes are the measured 3840x2160 -> 1920x1080 constants. */
static const struct scl_reg prog1c[] = {
	{ 0x121804, 0x0000, 0x4303 }, { 0x121302, 0x9f83, 0xd880 }, { 0x121308, 0x9f83, 0xd880 },
	{ 0x121402, 0xdf83, 0xd880 }, { 0x122fba, 0x0000, 0x0051 }, { 0x122f22, 0x0000, 0x0051 },
	{ 0x122fa2, 0x1000, 0x0007 }, { 0x121330, 0x0800, 0x0038 }, { 0x12133c, 0x000c, 0x000c },
	{ 0x122540, 0x7000, 0x0027 }, { 0x122fbe, 0x0000, 0x3303 }, { 0x122fc0, 0x0000, 0x3303 },
	{ 0x122fc2, 0x0000, 0x3303 }, { 0x122fc4, 0x0000, 0x00ff }, { 0x122fb8, 0x0000, 0x0051 },
	{ 0x122fbc, 0x0000, 0x0051 }, { 0x121900, 0x0002, 0x0001 }, { 0x121902, 0x0f00, 0x1fff },
	{ 0x121904, 0x0870, 0x1fff }, { 0x121906, 0x0000, 0x1fff }, { 0x121908, 0x0f00, 0x1fff },
	{ 0x12190a, 0x0000, 0x1fff }, { 0x12190c, 0x0870, 0x1fff }, { 0x121010, 0x0000, 0x01ff },
	{ 0x121016, 0x0800, 0xffff }, { 0x121018, 0x8080, 0xcfc3 }, { 0x12100e, 0x0000, 0xffff },
	{ 0x121002, 0x0000, 0xffff }, { 0x121004, 0x0000, 0x00ff }, { 0x121014, 0x0000, 0x01ff },
	{ 0x121012, 0x0000, 0xffff }, { 0x121006, 0x0000, 0xffff }, { 0x121008, 0x0000, 0x00ff },
	{ 0x121040, 0x0f00, 0x1fff }, { 0x121042, 0x0870, 0x0fff }, { 0x121044, 0x0f00, 0x3fff },
	{ 0x121046, 0x0870, 0x1fff }, { 0x121334, 0x0f00, 0xffff }, { 0x121336, 0x0870, 0xffff },
	{ 0x1213c0, 0x0800, 0x0038 }, { 0x1213cc, 0x000c, 0x000c }, { 0x122548, 0x7000, 0x0027 },
	{ 0x122fc8, 0x0000, 0x00ff }, { 0x121910, 0x0002, 0x0001 }, { 0x121912, 0x0f00, 0x1fff },
	{ 0x121914, 0x0870, 0x1fff }, { 0x121916, 0x0000, 0x1fff }, { 0x121918, 0x0f00, 0x1fff },
	{ 0x12191a, 0x0000, 0x1fff }, { 0x12191c, 0x0870, 0x1fff }, { 0x121110, 0x0000, 0x01ff },
	{ 0x121116, 0x0800, 0xffff }, { 0x121118, 0x8080, 0xcfc3 }, { 0x12110e, 0x0000, 0xffff },
	{ 0x121102, 0x0000, 0xffff }, { 0x121104, 0x0000, 0x00ff }, { 0x121114, 0x0000, 0x01ff },
	{ 0x121112, 0x0000, 0xffff }, { 0x121106, 0x0000, 0xffff }, { 0x121108, 0x0000, 0x00ff },
	{ 0x121140, 0x0f00, 0x1fff }, { 0x121142, 0x0870, 0x0fff }, { 0x121144, 0x0f00, 0x3fff },
	{ 0x121146, 0x0870, 0x1fff }, { 0x1213c4, 0x0f00, 0xffff }, { 0x1213c6, 0x0870, 0xffff },
	{ 0x121430, 0x0800, 0x0038 }, { 0x12143c, 0x0004, 0x000c }, { 0x122550, 0x7000, 0x0027 },
	{ 0x122fca, 0x0000, 0x00ff }, { 0x121930, 0x0002, 0x0001 }, { 0x121932, 0x0f00, 0x1fff },
	{ 0x121934, 0x0870, 0x1fff }, { 0x121936, 0x0000, 0x1fff }, { 0x121938, 0x0f00, 0x1fff },
	{ 0x12193a, 0x0000, 0x1fff }, { 0x12193c, 0x0870, 0x1fff }, { 0x121210, 0x0120, 0x01ff },
	{ 0x121216, 0x4343, 0xffff }, { 0x121218, 0xcfc3, 0xcfc3 }, { 0x12120e, 0x0000, 0xffff },
	{ 0x121202, 0x0000, 0xffff }, { 0x121204, 0x0008, 0x00ff }, { 0x121214, 0x0120, 0x01ff },
	{ 0x121212, 0x0000, 0xffff }, { 0x121206, 0x0000, 0xffff }, { 0x121208, 0x0008, 0x00ff },
	{ 0x121240, 0x0f00, 0x1fff }, { 0x121242, 0x0870, 0x0fff }, { 0x121244, 0x0780, 0x3fff },
	{ 0x121246, 0x0438, 0x1fff }, { 0x121434, 0x0780, 0xffff }, { 0x121436, 0x0438, 0xffff },
	{ 0x121410, 0x1c00, 0xffff }, { 0x121412, 0x00b8, 0xffff }, { 0x121420, 0x1c02, 0xffff },
	{ 0x121422, 0x00b8, 0xffff }, { 0x1225b0, 0x0000, 0xffff }, { 0x1225b2, 0x0000, 0xffff },
	{ 0x1215a6, 0x0000, 0x0080 }, { 0x1215e2, 0x0780, 0xffff }, { 0x1215e6, 0x0000, 0xffff },
	{ 0x1218ca, 0x0003, 0xffff }, { 0x1218cc, 0x0000, 0x0f00 }, { 0x1218d0, 0x0000, 0xffff },
	{ 0x1218d2, 0x0000, 0xffff }, { 0x1218d4, 0x0000, 0xffff }, { 0x1218d6, 0x0000, 0xffff },
	{ 0x1218d8, 0x0000, 0xffff }, { 0x1218da, 0x0000, 0xffff }, { 0x1218dc, 0x0000, 0xffff },
	{ 0x1218de, 0x0000, 0xffff }, { 0x121566, 0x0015, 0x0004 },
};

static struct {
	bool created;
	u32 frame;
	bool in_ok, crop_ok;
	bool dma[3], size[3], nv12[3];	/* per port: DmaPortConfig / PortSizeConfig done, format */
	u16 pmask;		/* ports enabled in the current frame */
	u16 in_w, in_h, out_w[3], out_h[3];	/* ISP output = scaler input, per port output size */
	bool warned;
} c;

/*
 * The per-frame program of any port set, composed like the vendor RegFlip output (all measured
 * programs above are reproduced exactly, see KNOWHOW): entries 0..92 hold one section per port,
 * taken from a template where the port is on or off, entries 93..112 the DMA block of the first
 * enabled port and the common tail, then the DMA blocks of the other enabled ports.
 * Port sections (template entries): port 0 16..38, port 1 39..65, port 2 66..92 (crop window,
 * HVSP, DMA size, format) plus DMA_CTRL at 1..3; the format bits are set per port. With port 1
 * on, the port 2 section holds the values the vendor writes then (prog1b, HVSP 2 programmed
 * 1920x1080 -> 3840x2160 although port 2 is off). With ports 1 and 2 on, scaler 2 takes the
 * output of scaler 1: HVSP 2 and crop window 3 input = port 1 output size (measured 0+1+2).
 */
#define PROG_MAX	(ARRAY_SIZE(prog1) + 2 * 8)
#define PROG_HDR	93		/* entries before the first DMA block */

static struct scl_reg *find(struct scl_reg *p, int n, u32 addr)
{
	while (n--)
		if ((p++)->addr == addr)
			return p - 1;
	return NULL;
}

static void copy_range(struct scl_reg *p, const struct scl_reg *src, int from, int to)
{
	memcpy(p + from, src + from, (to - from + 1) * sizeof(*p));
}

/* DMA block of a port: Y, C (NV12) or Y + 2 (YUYV) and V, in 8 byte units */
static int dma_block(struct scl_reg *p, int i, int port, u32 y, u32 uv, bool nv12)
{
	u32 ch = DMA_CH(port), a2 = nv12 ? uv : y + 2;

	p[i++] = (struct scl_reg){ ch + DMA_Y, y, 0xffff };
	p[i++] = (struct scl_reg){ ch + DMA_Y + 2, y >> 16, 0xffff };
	p[i++] = (struct scl_reg){ ch + DMA_C, a2, 0xffff };
	p[i++] = (struct scl_reg){ ch + DMA_C + 2, a2 >> 16, 0xffff };
	p[i++] = (struct scl_reg){ DMA_V(port), 0, 0xffff };
	p[i++] = (struct scl_reg){ DMA_V(port) + 2, 0, 0xffff };
	return i;
}

/* pmask: enabled ports, nv12: per port NV12 (else YUYV), y/uv: addresses >> 3,
 * ys/cs: Y/C line strides in bytes (0 = use the port width); returns the count */
static int build_prog(struct scl_reg *p, u16 pmask, const bool *nv12, const u32 *y, const u32 *uv,
		      const u32 *ys, const u32 *cs)
{
	struct scl_reg *r;
	u16 a6 = 0, cc = 0;
	int n, port, first = -1;

	memcpy(p, prog1, sizeof(prog1));	/* port 0 on (NV12), ports 1 and 2 off */
	if (!(pmask & 1))
		copy_range(p, prog1c, 16, 38);
	if (pmask & 2)
		copy_range(p, prog1b, 39, 92);
	if (pmask & 4) {
		p[3] = prog1c[3];
		copy_range(p, prog1c, 66, 92);
	}
	for (port = 0; port < 3; port++) {
		struct scl_reg *r;

		if (!(pmask & BIT(port)))
			continue;
		r = find(p, PROG_HDR, DMA_CTRL(port));
		r->val = (r->val & ~DMA_CTRL_YUYV) | (nv12[port] ? 0 : DMA_CTRL_YUYV);
		find(p, PROG_HDR, DMA_CH(port) + DMA_FMT)->val = nv12[port] ? 0x000c : 0x0004;
		r = find(p, PROG_HDR, CROP(port, CROP_EN));
		/* the vendor enables the crop window of the NV12 ports and of port 1 (measured with
		 * port 1 YUYV: all variants); port 2 YUYV alone has it off */
		r->val = (r->val & ~1) | (nv12[port] || port == 1);
		a6 |= (u16[]){ 0x01, 0x10, 0x80 }[port];
		cc |= 0xf << 4 * port;
	}
	find(p, ARRAY_SIZE(prog1), DMA_PORT_MASK)->mask = a6;
	find(p, ARRAY_SIZE(prog1), SCL_PORT_MASK)->mask = cc;
	r = find(p, ARRAY_SIZE(prog1), DMA_PORT_EN);
	r->val = 0x11 | pmask;
	r->mask = pmask;
	n = ARRAY_SIZE(prog1);
	for (port = 0; port < 3; port++) {
		int at;
		u32 lw, lc;

		if (!(pmask & BIT(port)))
			continue;
		/* line registers are in pixels: NV12 = stride, YUYV = stride / 2 */
		lw = ys[port] ? (nv12[port] ? ys[port] : ys[port] / 2) : c.out_w[port];
		lc = nv12[port] ? (cs[port] ? cs[port] : c.out_w[port]) : 0;
		at = dma_block(p, first < 0 ? PROG_HDR : n, port, y[port], uv[port], nv12[port]);
		if (first < 0)
			at++;	/* DMA_PORT_MASK */
		p[at++] = (struct scl_reg){ DMA_LINE_Y(port), lw, 0xffff };
		p[at++] = (struct scl_reg){ DMA_LINE_C(port), lc, 0xffff };
		/* the port bit of DMA_PORT_MASK is set when the line is longer than the port width
		 * (measured: port 1 YUYV 1000 wide, line 1008 -> 0x10; 0 with line == width) */
		if (lw != c.out_w[port])
			find(p, ARRAY_SIZE(prog1), DMA_PORT_MASK)->val |= (u16[]){ 0x01, 0x10, 0x80 }[port];
		if (first < 0)
			first = port;
		else
			n = at;
	}
	return n;
}

/* Per-port DMA fire bit 0x40 of 0x121302/308/402 and request flag 0x1211b6 for the ports enabled
 * in this frame (vendor HalSclHwRegFlip): Process builds them, only the IRQ pulse tail is used. */
static const struct scl_reg prog2[] = {
	{ 0x121302, 0x0040, 0x0040 }, { 0x1211b6, 0x0001, 0x0001 }, { 0x121308, 0x0000, 0x0040 },
	{ 0x121402, 0x0000, 0x0040 }, { 0x121838, 0xfffd, 0x0002 }, { 0x12183c, 0x0002, 0x0002 },
	{ 0x12183c, 0xfffd, 0x0002 },
};

static const struct scl_reg prog3[] = {
	{ 0x1210b6, 0x0001, 0xffff },
};

static const struct scl_reg prog4[] = {
	{ 0x12183c, 0x0002, 0x0002 }, { 0x1210b0, 0x0001, 0x0001 },
};

static const struct scl_reg prog5[] = {
	{ 0x1211b4, 0x0001, 0x000f }, { 0x1211b6, 0x0000, 0x0001 }, { 0x1210b2, 0x0002, 0x0002 },
};


typedef long (*cq_chk_t)(void *, long);
typedef long (*cq_multi_t)(void *, const void *, long);
typedef long (*cq_ev_t)(void *, long);

static long cq_chk(void *q, long n) { return ((cq_chk_t)((u32 *)q)[3])(q, n); }
static long cq_multi(void *q, const struct scl_reg *r, int n)
{
	long rc;

	if (cq_chk(q, n + 10) <= 0)
		return -1;
	rc = ((cq_multi_t)((u32 *)q)[7])(q, r, n);
	return rc == n ? 0 : -1;
}

static int unsupported(const char *what)
{
	pr_warn("scl: %s not supported by the own SCL code\n", what);
	return 0;
}

int MHalVpeCreateSclInstance(void *alloc, const u32 *cfg, void **ctx)
{
	if (!ctx)
		return 0;
	memset(&c, 0, sizeof(c));
	c.created = true;
	c.in_w = SCL_IN_W;	/* port 2 alone gets no input size configuration */
	c.in_h = SCL_IN_H;
	*ctx = &c;
	return 1;
}
EXPORT_SYMBOL(MHalVpeCreateSclInstance);

int MHalVpeDestroySclInstance(void *ctx)
{
	w16m(SCL_IRQ_MASK, 0xffff, 0xffff);
	c.created = false;
	return 1;
}
EXPORT_SYMBOL(MHalVpeDestroySclInstance);

int MHalVpeSclGetIrqNum(u32 *irq, const u32 *h)
{
	u32 id = h ? h[1] : 0;
	unsigned int n = DrvSclIfGetIrqNum(id);

	if (irq)
		*irq = n;
	return n ? 1 : 0;
}
EXPORT_SYMBOL(MHalVpeSclGetIrqNum);

int MHalVpeSclEnableIrq(const u32 *h)
{
	if (((const u8 *)h)[16]) {
		w16m(SCL_IRQ_MASK, (u16)~SCL_IRQ_BITS, 0xffff);
		w16m(SCL_IRQ_CLEAR, SCL_IRQ_BITS, SCL_IRQ_BITS);
		w16m(SCL_IRQ_CLEAR, 0, SCL_IRQ_BITS);
	} else {
		w16m(SCL_IRQ_MASK, 0xffff, 0xffff);
	}
	return 1;
}
EXPORT_SYMBOL(MHalVpeSclEnableIrq);

/* returns the types that fired: 1 = frame start/trigger (flag 0x10), 2 = frame done
 * (0x04), 8 = flag 0x8000; the pending flags are acknowledged */
int MHalVpeSclCheckIrq(const u32 *h)
{
	static int lg;

	u16 pend = r16(SCL_IRQ_FLAG) & ~r16(SCL_IRQ_MASK) & SCL_IRQ_BITS;
	int ret = 0;

	if (pend & 0x10)
		ret |= 1;
	if (pend & 0x04) {
		ret |= 2;
		w16m(SW_PORT_REQ, 0, 0xf);	/* set by the frame program */
	}
	if (pend & 0x8000)
		ret |= 8;
	if (sclown_log && (r16(SCL_IRQ_FLAG_HI) & 0x180) && lg++ < 20)
		pr_info("scl: irq pend %#x hi %#x ret %d\n", pend, r16(SCL_IRQ_FLAG_HI), ret);
	if (pend) {
		w16m(SCL_IRQ_CLEAR, pend, pend);
		w16m(SCL_IRQ_CLEAR, 0, pend);
	}
	return ret;
}
EXPORT_SYMBOL(MHalVpeSclCheckIrq);

int MHalVpeSclClearIrq(long a, long b) { return 1; }
EXPORT_SYMBOL(MHalVpeSclClearIrq);

int MHalVpeSclDbgLevel(long l) { return 1; }
EXPORT_SYMBOL(MHalVpeSclDbgLevel);

int MHalVpeSclGetActiveBuf(void *p) { return 1; }
EXPORT_SYMBOL(MHalVpeSclGetActiveBuf);

int MHalVpeSclReset(void *p) { return 1; }
EXPORT_SYMBOL(MHalVpeSclReset);

int MHalVpeSclInputConfig(void *ctx, const u32 *cfg)
{
	c.in_ok = true;	/* the input is the ISP output, size from the pre-crop */
	return 1;
}
EXPORT_SYMBOL(MHalVpeSclInputConfig);

/* one axis: 1:1 or down-scaling by up to SCL_MAX_RATIO, even size */
static bool axis_ok(u32 in, u32 out)
{
	return out && !(out & 1) && out <= in && in <= SCL_MAX_RATIO * out;
}

/* cfg word 1 = height << 16 | width of the port output */
int MHalVpeSclPortSizeConfig(void *ctx, const u32 *cfg)
{
	u32 w = cfg[1] & 0xffff, h = cfg[1] >> 16;

	if (cfg[0] > 2)
		return unsupported("port other than 0..2");
	if (!axis_ok(SCL_IN_W, w) || !axis_ok(SCL_IN_H, h))
		return unsupported("port size that is not a down-scale (or 1:1) of 3840x2160");
	if ((w == SCL_IN_W) != (h == SCL_IN_H))
		return unsupported("1:1 in one axis only");
	c.size[cfg[0]] = true;
	c.out_w[cfg[0]] = w;
	c.out_h[cfg[0]] = h;
	return 1;
}
EXPORT_SYMBOL(MHalVpeSclPortSizeConfig);

int MHalVpeSclDmaPortConfig(void *ctx, const u32 *cfg)
{
	/* cfg word 1 = format: 0xb NV12, 0 YUYV */
	if (cfg[0] > 2 || (cfg[1] != 0xb && cfg[1] != 0))
		return unsupported("DMA port other than port 0..2 NV12 / YUYV");
	c.dma[cfg[0]] = true;
	c.nv12[cfg[0]] = cfg[1] == 0xb;
	return 1;
}
EXPORT_SYMBOL(MHalVpeSclDmaPortConfig);

/* the third argument is unused by the vendor code; cfg: u8 enable @4, u16 x @6, y @8, w @0xa, h @0xc */
int MHalVpeSclPreCropConfig(void *ctx, const u32 *cfg, u32 size)
{
	const u8 *b = (const u8 *)cfg;
	u16 x = *(const u16 *)(b + 6), y = *(const u16 *)(b + 8);
	u16 w = *(const u16 *)(b + 0xa), h = *(const u16 *)(b + 0xc);

	if (b[4] && (x || y || w != SCL_IN_W || h != SCL_IN_H))
		return unsupported("input crop other than the full 3840x2160");
	/* no crop or the whole frame: the full ISP output */
	c.in_w = SCL_IN_W;
	c.in_h = SCL_IN_H;
	c.crop_ok = true;
	return 1;
}
EXPORT_SYMBOL(MHalVpeSclPreCropConfig);

int MHalVpeSclPortMirrorFlipConfig(void *ctx, const u32 *cfg)
{
	return unsupported("mirror/flip");
}
EXPORT_SYMBOL(MHalVpeSclPortMirrorFlipConfig);


/* One scaling axis of a port: step and initial phase, as measured with the vendor code (ratio r =
 * in / out): step = (in << 20) / out, phase = 8 * (r - 1) in 8.16, but H only for r < 3; 1:1 = 0 */
static void axis_prog(struct scl_reg *p, int n, int port, bool h, u32 in, u32 out)
{
	u32 step = in == out ? 0 : div_u64((u64)in << 20, out);
	u32 phase = in == out || (h && in >= 3 * out) ? 0 : div_u64((u64)8 * (in - out) << 16, out);
	u32 steplo = HVSP(port, h ? HVSP_HSTEP_LO : HVSP_VSTEP_LO), sc = HVSP(port, h ? HVSP_HSCALE : HVSP_VSCALE);
	u32 ph = HVSP(port, h ? HVSP_HPHASE_LO : HVSP_VPHASE_LO);
	int i;

	for (i = 0; i < n; i++) {
		if (p[i].addr == steplo)
			p[i].val = step;
		else if (p[i].addr == sc)
			p[i].val = step ? 0x100 | step >> 16 : 0;
		else if (p[i].addr == ph)
			p[i].val = phase;
		else if (p[i].addr == ph + 2)
			p[i].val = phase >> 16;
	}
}

/* Fill the size dependent registers of a program from the configuration: the template holds the
 * 3840x2160 -> 1920x1080 values; HVSP, DMA and crop sizes carry the input window (0xf00 x 0x870 in
 * the template) or the port output size (0x780 x 0x438). Scale step / phase: see axis_prog.
 * With port 1 on and port 2 off the vendor programs HVSP 2 (size and window 3) from the port 1
 * output size and the factor (out1 << 20) / in. */
static void fix_sizes(struct scl_reg *p, int n, u16 pmask)
{
	u16 ow[3], oh[3];
	int i, port;

	for (port = 0; port < 3; port++) {
		ow[port] = c.out_w[port];
		oh[port] = c.out_h[port];
	}
	if ((pmask & 2) && !(pmask & 4)) {
		ow[2] = ow[1];
		oh[2] = oh[1];
	}
	for (port = 0; port < 3; port++) {
		u32 iw = c.in_w, ih = c.in_h;

		if (port == 2 && (pmask & 6) == 6) {	/* scaler 2 behind scaler 1 */
			iw = ow[1];
			ih = oh[1];
		}

		if (pmask & BIT(port)) {
			axis_prog(p, n, port, true, iw, ow[port]);
			axis_prog(p, n, port, false, ih, oh[port]);
			if (iw == ow[port]) {	/* 1:1 (both axes): no scaling filters */
				for (i = 0; i < n; i++) {
					if (p[i].addr == HVSP(port, HVSP_FILTER))
						p[i].val = 0x0800;
					else if (p[i].addr == HVSP(port, HVSP_DITHER))
						p[i].val = 0x8080;
				}
			}
		} else if (port == 2 && (pmask & 2)) {
			for (i = 0; i < n; i++) {
				u32 a = p[i].addr, f;

				if (a != HVSP(2, HVSP_HSCALE) && a != HVSP(2, HVSP_VSCALE) &&
				    a != HVSP(2, HVSP_HSTEP_LO) && a != HVSP(2, HVSP_VSTEP_LO))
					continue;
				f = a == HVSP(2, HVSP_HSCALE) || a == HVSP(2, HVSP_HSTEP_LO) ?
				    div_u64((u64)ow[2] << 20, iw) : div_u64((u64)oh[2] << 20, ih);
				p[i].val = a == HVSP(2, HVSP_HSCALE) || a == HVSP(2, HVSP_VSCALE) ? 0x100 | f >> 16 : f;
			}
		}
	}
	for (i = 0; i < n; i++) {
		u32 a = p[i].addr;

		if ((pmask & 6) == 6 && (a == HVSP(2, HVSP_IN_W) || a == CROP(2, CROP_IN_W))) {
			p[i].val = ow[1];
			continue;
		}
		if ((pmask & 6) == 6 && (a == HVSP(2, HVSP_IN_H) || a == CROP(2, CROP_IN_H))) {
			p[i].val = oh[1];
			continue;
		}
		for (port = 0; port < 3; port++) {
			u32 ch = DMA_CH(port);

			if (a == HVSP(port, HVSP_IN_W) || a == HVSP(port, HVSP_OUT_W) ||
			    a == ch + DMA_W || a == CROP(port, CROP_IN_W) || a == CROP(port, CROP_W))
				p[i].val = p[i].val == 0x0f00 ? c.in_w : ow[port];
			else if (a == HVSP(port, HVSP_IN_H) || a == HVSP(port, HVSP_OUT_H) ||
				 a == ch + DMA_H || a == CROP(port, CROP_IN_H) || a == CROP(port, CROP_H))
				p[i].val = p[i].val == 0x0870 ? c.in_h : oh[port];
		}
	}
}

/* buf: 4 entries of 0x70 bytes, one per port: u64 Y address @0, u64 UV address @8 (MIU offsets,
 * 8 byte units in the registers), enable byte @0x68 */
int MHalVpeSclProcess(void *ctx, void *q, const u32 *buf, int n)
{
	static struct scl_reg p1[PROG_MAX];	/* single instance (c), too big for the stack */
	struct scl_reg p0[ARRAY_SIZE(prog0)], p2[ARRAY_SIZE(prog2) + 3];
	u32 y[3], uv[3], ys[3], cs[3];
	u16 pmask = 0;
	int i, n1, n2 = 0;

	for (i = 0; i < 3; i++) {
		const u32 *e = buf + i * 0x70 / 4;

		if (!((const u8 *)e)[0x68])
			continue;
		if (!(c.dma[i] && c.size[i]))
			return unsupported("a port without its configuration");
		pmask |= BIT(i);
		y[i] = e[0] >> 3;
		uv[i] = e[2] >> 3;
		ys[i] = e[6];	/* strides in bytes @0x18, @0x1c */
		cs[i] = e[7];
	}
	if (!pmask)
		return unsupported("a frame without ports");
	/* ports 1 + 2: scaler 2 takes the output of scaler 1 (vendor programs, measured) */
	if ((pmask & 6) == 6 && (!axis_ok(c.out_w[1], c.out_w[2]) || !axis_ok(c.out_h[1], c.out_h[2]) ||
				 (c.out_w[1] == c.out_w[2]) != (c.out_h[1] == c.out_h[2])))
		return unsupported("port 2 that is not a down-scale (or 1:1) of port 1");
	if (!c.in_ok || ((pmask & 3) && !c.crop_ok))
		return unsupported("a configuration other than the verified one");
	c.frame++;
	w16m(SW_STATE, 0, 1);		/* direct writes of the frame bookkeeping, as the vendor Process */
	w16m(SW_FRAME, c.frame, 0xffff);
	memcpy(p0, prog0, sizeof(p0));
	for (i = 0; i < ARRAY_SIZE(p0); i++)
		if (p0[i].addr == SW_FRAME_A)
			p0[i].val = c.frame;
	c.pmask = pmask;
	n1 = build_prog(p1, pmask, c.nv12, y, uv, ys, cs);
	fix_sizes(p1, n1, pmask);
	for (i = 0; i < 3; i++) {	/* fire bit of the enabled ports, as vendor HalSclHwRegFlip */
		bool on = c.pmask & BIT(i);

		p2[n2++] = (struct scl_reg){ DMA_CTRL(i), on ? DMA_CTRL_FIRE : 0, DMA_CTRL_FIRE };
		if (on)
			p2[n2++] = (struct scl_reg){ SW_PORT_PEND, BIT(i), BIT(i) };
	}
	for (i = 0; i < ARRAY_SIZE(prog2); i++)
		if (prog2[i].addr == SCL_CMDQ_IRQ_MASK || prog2[i].addr == SCL_CMDQ_IRQ_CLEAR)
			p2[n2++] = prog2[i];
	if (cq_multi(q, p0, ARRAY_SIZE(p0)) || cq_multi(q, p1, n1) || cq_multi(q, p2, n2))
		return 0;
	return 1;
}
EXPORT_SYMBOL(MHalVpeSclProcess);

int MHalVpeSclSetWaitDone(void *ctx, void *q, int flag)
{
	struct scl_reg p3[ARRAY_SIZE(prog3)], p5[ARRAY_SIZE(prog5)];

	memcpy(p3, prog3, sizeof(p3));
	memcpy(p5, prog5, sizeof(p5));
	if (c.pmask) {		/* SW_PORT_REQ = enabled ports, SW_PORT_PEND cleared for them */
		p5[0].val = c.pmask;
		p5[1].mask = c.pmask;
	}
	if (p3[0].addr == SW_FRAME_B)
		p3[0].val = c.frame;
	if (((cq_ev_t)((u32 *)q)[11])(q, SCL_EV_TRIG0) != 0)
		return 0;
	if (cq_multi(q, p3, ARRAY_SIZE(p3)) || cq_multi(q, prog4, ARRAY_SIZE(prog4)) ||
	    cq_multi(q, p5, ARRAY_SIZE(p5)))
		return 0;
	return 1;
}
EXPORT_SYMBOL(MHalVpeSclSetWaitDone);

/* output counter of the port */
int MHalVpeSclGetQpHistogram(void *ctx, int port, u32 *out)
{
	u32 a = HVSP(port & 3, HVSP_HITCNT);

	if (out)
		*out = r16(a) | (u32)r16(a + 2) << 16;
	return 1;
}
EXPORT_SYMBOL(MHalVpeSclGetQpHistogram);
