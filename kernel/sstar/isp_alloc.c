// SPDX-License-Identifier: GPL-2.0
/*
 * DMA buffer callbacks of the vendor ISP (mhal MhalCamera*), the part of mi_vpe
 * that hands them to MHalVpeCreateIspInstance.
 *
 * The table (Alloc, Free, Map, UnMap, FlushCache) is copied by mhal into its camera
 * context and the allocator is cached there across MhalCameraClose, so the code must
 * stay loaded as long as mhal: a table in a short-lived module oopses on the next
 * CameraOpen (_MloadAllocMemAllocator). mhal depends on osm_sstar, hence this lives here.
 *
 * mhal calls the callbacks from CameraAllocDmaBuffer (mhal 0x2b1ae) and
 * CameraFreeDmaBuffer (0x2b75c); the signatures follow those two functions and
 * mi_vpe's _MI_VPE_IMPL_MiSys*:
 *   int   alloc(const char *name, u32 size, u64 *miu_addr)   0 = ok, stores a MIU address
 *   int   free(u64 miu_addr)
 *   void *map(u64 miu_addr, u32 size, u32 cached)            returns the kernel address
 *   void  unmap(void *vaddr)
 *   void  flush(void *vaddr, u32 size)                       flush + invalidate
 * Memory is CMA (dma_alloc_coherent on the msys device, like msys_request_dmem; the 3DNR
 * buffer is ~8 MB). Addresses are MIU addresses: mhal converts them itself with
 * CamOsDirectMemMiuToPhys when it needs a CPU address (0x2b240).
 */
#include <linux/dma-mapping.h>
#include <linux/gfp.h>
#include <linux/irqflags.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/preempt.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include "osm_isp_alloc.h"
#include "osm_sstar.h"

/* cam_os_wrapper.c (same module) */
extern void *CamOsMemMap(void *phys, u32 size, u8 cache);
extern void CamOsMemUnmap(void *vaddr, u32 size);
extern void CamOsMemFlush(void *vaddr, u32 size);
extern void CamOsMemInvalidate(void *vaddr, u32 size);

struct isp_buf {
	struct list_head node;
	void *virt;
	dma_addr_t dma;
	u32 size;		/* page aligned */
	u32 miu;
};

static LIST_HEAD(isp_bufs);
static DEFINE_SPINLOCK(isp_lock);
static uint bufs_live, bufs_total;
module_param(bufs_live, uint, 0444);
MODULE_PARM_DESC(bufs_live, "ISP DMA buffers currently allocated through the mhal callbacks");
module_param(bufs_total, uint, 0444);

static int isp_cb_alloc(const char *name, u32 size, u64 *out)
{
	gfp_t gfp = (in_atomic() || irqs_disabled()) ? GFP_ATOMIC : GFP_KERNEL;
	struct isp_buf *b;
	unsigned long flags;

	if (!out || !size)
		return -EINVAL;
	b = kzalloc(sizeof(*b), gfp);
	if (!b)
		return -ENOMEM;
	b->size = PAGE_ALIGN(size);
	b->virt = dma_alloc_coherent(osm_msys_device(), b->size, &b->dma, gfp);
	if (!b->virt) {
		pr_err("osm_sstar: isp alloc \"%s\" %u B failed\n", name ? name : "?", size);
		kfree(b);
		return -ENOMEM;
	}
	b->miu = (u32)Chip_Phys_to_MIU(b->dma);
	spin_lock_irqsave(&isp_lock, flags);
	list_add(&b->node, &isp_bufs);
	bufs_live++;
	bufs_total++;
	spin_unlock_irqrestore(&isp_lock, flags);
	*out = b->miu;
	pr_debug("osm_sstar: isp alloc \"%s\" %u B -> MIU %#x (dma %pad virt %p)\n", name ? name : "?", size,
		 b->miu, &b->dma, b->virt);
	return 0;
}

static void isp_buf_free(struct isp_buf *b)
{
	dma_free_coherent(osm_msys_device(), b->size, b->virt, b->dma);
	kfree(b);
}

static int isp_cb_free(u64 addr)
{
	struct isp_buf *b, *hit = NULL;
	unsigned long flags;

	spin_lock_irqsave(&isp_lock, flags);
	list_for_each_entry(b, &isp_bufs, node) {
		if (b->miu == (u32)addr) {
			hit = b;
			list_del(&b->node);
			bufs_live--;
			break;
		}
	}
	spin_unlock_irqrestore(&isp_lock, flags);
	if (!hit) {
		pr_err("osm_sstar: isp free of unknown MIU %#llx\n", addr);
		return -EINVAL;
	}
	pr_debug("osm_sstar: isp free MIU %#x\n", hit->miu);
	isp_buf_free(hit);
	return 0;
}

/* tracked buffer containing a kernel address (virt != NULL) or a MIU address, NULL if none */
static struct isp_buf *isp_find(u64 miu, const void *virt)
{
	struct isp_buf *b, *hit = NULL;
	unsigned long flags;

	spin_lock_irqsave(&isp_lock, flags);
	list_for_each_entry(b, &isp_bufs, node) {
		if ((virt && virt >= b->virt && virt < b->virt + b->size) ||
		    (!virt && miu >= b->miu && miu < (u64)b->miu + b->size)) {
			hit = b;
			break;
		}
	}
	spin_unlock_irqrestore(&isp_lock, flags);
	return hit;
}

/* our buffers are coherent (write-combined) mappings already: hand out that mapping */
static void *isp_cb_map(u64 addr, u32 size, u32 cached)
{
	struct isp_buf *b = isp_find(addr, NULL);

	if (b)
		return b->virt + (addr - b->miu);
	/* not ours: CamOsMemMap takes a CPU physical address, mhal hands out MIU addresses */
	return CamOsMemMap((void *)(uintptr_t)Chip_MIU_to_Phys(addr), size, cached);
}

static void isp_cb_unmap(void *vaddr)
{
	if (isp_find(0, vaddr))
		return;
	CamOsMemUnmap(vaddr, 0);	/* size not used */
}

static void isp_cb_flush(void *vaddr, u32 size)
{
	if (isp_find(0, vaddr))
		return;
	CamOsMemFlush(vaddr, size);
	CamOsMemInvalidate(vaddr, size);
}

/* same order as the table mi_vpe passes */
static const void *const isp_alloc_cb[5] = { isp_cb_alloc, isp_cb_free, isp_cb_map, isp_cb_unmap, isp_cb_flush };

const void *osm_isp_alloc_table(void)
{
	return isp_alloc_cb;
}
EXPORT_SYMBOL(osm_isp_alloc_table);

/* mhal (depends on osm_sstar) is already unloaded here: whatever is left is unreachable */
void osm_isp_alloc_exit(void)
{
	while (!list_empty(&isp_bufs)) {
		struct isp_buf *b = list_first_entry(&isp_bufs, struct isp_buf, node);

		pr_warn("osm_sstar: leftover ISP buffer MIU %#x, freed\n", b->miu);
		list_del(&b->node);
		bufs_live--;
		isp_buf_free(b);
	}
}
