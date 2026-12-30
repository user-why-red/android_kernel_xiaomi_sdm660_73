// SPDX-License-Identifier: GPL-2.0-only
/*
 * Protected memory of the QSEECOM TEE driver
 *
 * An app that decrypts a video or draws a dialog for a PIN puts the result into
 * memory that Linux can't read. The hypervisor has virtual machines for each kind
 * of such content, and the hardware that is meant to read it, a video decoder for
 * example, belongs to the same one. Memory of these heaps is assigned to such a
 * machine when it is allocated, and given back to us when it is freed.
 *
 * Copyright (c) 2026, Santhosh <santhosh.user.why.red@gmail.com>
 */
#include <linux/dma-mapping.h>
#include <linux/mm.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/string.h>

#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/firmware/qcom/qcom_tzmem.h>

#include "qseecom_tee.h"

/**
 * struct qseecom_tee_protmem - The memory behind a heap.
 * @base:    The generic part.
 * @dma_dev: Device that the memory is allocated for.
 * @vm:      Who gets the memory, and what it may do with it.
 */
struct qseecom_tee_protmem {
	struct tee_protmem_pool base;
	struct device *dma_dev;
	struct qcom_scm_vmperm vm;
};

/* The virtual machines and permissions are those of the downstream kernel. */
static const struct {
	enum tee_dma_heap_id id;
	struct qcom_scm_vmperm vm;
} qseecom_tee_heaps[] = {
	{ TEE_DMA_HEAP_SECURE_VIDEO_PLAY, { QCOM_SCM_VMID_CP_BITSTREAM, QCOM_SCM_PERM_RW } },
	{ TEE_DMA_HEAP_TRUSTED_UI, { QCOM_SCM_VMID_CP_SEC_DISPLAY, QCOM_SCM_PERM_READ } },
};

static struct qseecom_tee_protmem *to_qseecom_tee_protmem(struct tee_protmem_pool *pool)
{
	return container_of(pool, struct qseecom_tee_protmem, base);
}

static int qseecom_tee_protmem_op_alloc(struct tee_protmem_pool *pool, struct sg_table *sgt,
					size_t size, size_t *offs)
{
	struct qseecom_tee_protmem *protmem = to_qseecom_tee_protmem(pool);
	u64 owner = BIT_ULL(QCOM_SCM_VMID_HLOS);
	struct page *page;
	dma_addr_t addr;
	int ret;

	/* The same limit as for shared memory */
	if (!size || size > SZ_1G)
		return -EINVAL;
	size = PAGE_ALIGN(size);

	ret = sg_alloc_table(sgt, 1, GFP_KERNEL);
	if (ret)
		return ret;

	/* In one piece and within the first 4 GiB, as 32-bit apps need it */
	page = dma_alloc_pages(protmem->dma_dev, size, &addr, DMA_BIDIRECTIONAL,
			       GFP_KERNEL | __GFP_ZERO | __GFP_NOWARN);
	if (!page) {
		ret = -ENOMEM;
		goto err_free_table;
	}

	/* A cache line that is written back later would be a forbidden access. */
	dma_sync_single_for_device(protmem->dma_dev, addr, size, DMA_BIDIRECTIONAL);

	ret = qcom_scm_assign_mem(page_to_phys(page), size, &owner, &protmem->vm, 1);
	if (ret)
		goto err_free_pages;

	sg_set_page(sgt->sgl, page, size, 0);
	sg_dma_address(sgt->sgl) = addr;
	*offs = 0;

	return 0;

err_free_pages:
	dma_free_pages(protmem->dma_dev, size, page, addr, DMA_BIDIRECTIONAL);
err_free_table:
	sg_free_table(sgt);
	return ret;
}

static void qseecom_tee_protmem_op_free(struct tee_protmem_pool *pool, struct sg_table *sgt)
{
	struct qseecom_tee_protmem *protmem = to_qseecom_tee_protmem(pool);
	const struct qcom_scm_vmperm hlos = { QCOM_SCM_VMID_HLOS, QCOM_SCM_PERM_RWX };
	dma_addr_t addr = sg_dma_address(sgt->sgl);
	struct page *page = sg_page(sgt->sgl);
	u64 owner = BIT_ULL(protmem->vm.vmid);
	size_t size = sgt->sgl->length;

	sg_free_table(sgt);

	if (qcom_scm_assign_mem(page_to_phys(page), size, &owner, &hlos, 1)) {
		/* Whoever got these pages next would crash. */
		dev_err(protmem->dma_dev, "lost %zu bytes of protected memory\n", size);
		return;
	}

	/* What was in there isn't for us either. */
	dma_sync_single_for_cpu(protmem->dma_dev, addr, size, DMA_BIDIRECTIONAL);
	memset(page_address(page), 0, size);
	dma_free_pages(protmem->dma_dev, size, page, addr, DMA_BIDIRECTIONAL);
}

static int qseecom_tee_protmem_op_update_shm(struct tee_protmem_pool *pool,
					     struct sg_table *sgt, size_t offs,
					     struct tee_shm *shm, struct tee_shm **parent_shm)
{
	shm->paddr = sg_phys(sgt->sgl);
	*parent_shm = NULL;

	return 0;
}

static void qseecom_tee_protmem_op_destroy(struct tee_protmem_pool *pool)
{
	kfree(to_qseecom_tee_protmem(pool));
}

static const struct tee_protmem_pool_ops qseecom_tee_protmem_ops = {
	.alloc = qseecom_tee_protmem_op_alloc,
	.free = qseecom_tee_protmem_op_free,
	.update_shm = qseecom_tee_protmem_op_update_shm,
	.destroy_pool = qseecom_tee_protmem_op_destroy,
};

/*
 * Register the heaps for protected memory. Everything else works without them, so
 * a failure isn't fatal.
 */
void qseecom_tee_register_heaps(struct qseecom_tee *qt)
{
	struct qseecom_tee_protmem *protmem;
	unsigned int i;

	/*
	 * With SHM bridges the secure world needs one for the new owner of the memory.
	 * qcom_tzmem_shm_bridge_create() only makes them for our own memory.
	 */
	if (!qcom_scm_assign_mem_available() || qcom_tzmem_has_shm_bridge())
		return;

	for (i = 0; i < ARRAY_SIZE(qseecom_tee_heaps); i++) {
		protmem = kzalloc_obj(*protmem);
		if (!protmem)
			return;

		protmem->base.ops = &qseecom_tee_protmem_ops;
		protmem->dma_dev = qt->dma_dev;
		protmem->vm = qseecom_tee_heaps[i].vm;

		if (tee_device_register_dma_heap(qt->teedev, qseecom_tee_heaps[i].id,
						 &protmem->base))
			kfree(protmem);
	}
}
