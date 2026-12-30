// SPDX-License-Identifier: GPL-2.0-only
/*
 * Shared memory of the QSEECOM TEE driver
 *
 * The secure world gets physical addresses. While it works on a page, nobody
 * else may write to that page, not even next to the data: on SDM636 it reports
 * an access violation then and stops all CPUs. Dirty cache lines that are written
 * back by themselves are enough for that, so memory that userspace has mapped
 * can't be handed over.
 *
 * All shared memory therefore exists twice. Userspace has one part, the secure
 * world gets the other one. Data is copied before and after a call. The secure
 * part is coherent DMA memory: contiguous, within the first 4 GiB, which is all
 * that 32-bit apps can reach, and not cached. It keeps its address, as an app may
 * remember that of a buffer.
 *
 * Copyright (c) 2026, Santhosh <santhosh.user.why.red@gmail.com>
 */
#include <linux/align.h>
#include <linux/cleanup.h>
#include <linux/dma-mapping.h>
#include <linux/mm.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/wait.h>
#include <linux/xarray.h>

#include <linux/firmware/qcom/qcom_tzmem.h>

#include <asm/barrier.h>

#include "qseecom_tee.h"

/**
 * struct qseecom_tee_pool - The pool.
 * @base:    The generic part.
 * @dma_dev: Device that the memory is allocated for.
 * @secure:  The secure part of all shared memory, by the page frame number of
 *           the other one.
 * @lock:    Protects the claims.
 * @wait:    Woken up when a claim ends.
 */
struct qseecom_tee_pool {
	struct tee_shm_pool base;
	struct device *dma_dev;
	struct xarray secure;
	spinlock_t lock;
	wait_queue_head_t wait;
};

/**
 * struct qseecom_tee_secure - The part of shared memory for the secure world.
 * @va:        Address for the kernel.
 * @addr:      Address for the secure world.
 * @user_addr: DMA address of the part for userspace, only needed to free it.
 * @owner:     Who uses the memory, or NULL.
 * @claims:    How often @owner has claimed it.
 * @kept:      It doesn't help to wait for @owner.
 */
struct qseecom_tee_secure {
	void *va;
	dma_addr_t addr;
	dma_addr_t user_addr;
	const void *owner;
	unsigned int claims;
	bool kept;
};

static struct qseecom_tee_pool *to_qseecom_tee_pool(struct tee_shm_pool *pool)
{
	return container_of(pool, struct qseecom_tee_pool, base);
}

static int qseecom_tee_pool_op_alloc(struct tee_shm_pool *base, struct tee_shm *shm,
				     size_t size, size_t align)
{
	struct qseecom_tee_pool *pool = to_qseecom_tee_pool(base);
	struct qseecom_tee_secure *secure;
	struct page *page;
	int ret;

	/* The secure world takes 32-bit sizes. Leave room to align this one. */
	if (!size || size > SZ_1G)
		return -EINVAL;
	size = PAGE_ALIGN(size);

	secure = kzalloc_obj(*secure);
	if (!secure)
		return -ENOMEM;

	secure->va = dma_alloc_coherent(pool->dma_dev, size, &secure->addr,
					GFP_KERNEL | __GFP_NOWARN);
	if (!secure->va) {
		ret = -ENOMEM;
		goto err_free_secure;
	}

	/* No device uses these, but they have to be contiguous to be mapped. */
	page = dma_alloc_pages(pool->dma_dev, size, &secure->user_addr, DMA_BIDIRECTIONAL,
			       GFP_KERNEL | __GFP_ZERO | __GFP_NOWARN);
	if (!page) {
		ret = -ENOMEM;
		goto err_free_coherent;
	}

	ret = xa_insert(&pool->secure, page_to_pfn(page), secure, GFP_KERNEL);
	if (ret)
		goto err_free_pages;

	ret = qcom_tzmem_shm_bridge_create(secure->addr, size, &shm->sec_world_id);
	if (ret)
		goto err_erase;

	shm->kaddr = page_address(page);
	shm->paddr = page_to_phys(page);
	shm->size = size;

	return 0;

err_erase:
	xa_erase(&pool->secure, page_to_pfn(page));
err_free_pages:
	dma_free_pages(pool->dma_dev, size, page, secure->user_addr, DMA_BIDIRECTIONAL);
err_free_coherent:
	dma_free_coherent(pool->dma_dev, size, secure->va, secure->addr);
err_free_secure:
	kfree(secure);
	return ret;
}

static void qseecom_tee_pool_op_free(struct tee_shm_pool *base, struct tee_shm *shm)
{
	struct qseecom_tee_pool *pool = to_qseecom_tee_pool(base);
	struct qseecom_tee_secure *secure;

	qcom_tzmem_shm_bridge_delete(shm->sec_world_id);

	secure = xa_erase(&pool->secure, PHYS_PFN(shm->paddr));
	dma_free_pages(pool->dma_dev, shm->size, virt_to_page(shm->kaddr), secure->user_addr,
		       DMA_BIDIRECTIONAL);
	dma_free_coherent(pool->dma_dev, shm->size, secure->va, secure->addr);
	kfree(secure);
	shm->kaddr = NULL;
}

static void qseecom_tee_pool_op_destroy(struct tee_shm_pool *base)
{
	struct qseecom_tee_pool *pool = to_qseecom_tee_pool(base);

	xa_destroy(&pool->secure);
	kfree(pool);
}

static const struct tee_shm_pool_ops qseecom_tee_pool_ops = {
	.alloc = qseecom_tee_pool_op_alloc,
	.free = qseecom_tee_pool_op_free,
	.destroy_pool = qseecom_tee_pool_op_destroy,
};

struct tee_shm_pool *qseecom_tee_pool_alloc(struct device *dma_dev)
{
	struct qseecom_tee_pool *pool;

	pool = kzalloc_obj(*pool);
	if (!pool)
		return ERR_PTR(-ENOMEM);

	pool->base.ops = &qseecom_tee_pool_ops;
	pool->dma_dev = dma_dev;
	xa_init(&pool->secure);
	spin_lock_init(&pool->lock);
	init_waitqueue_head(&pool->wait);

	return &pool->base;
}

/* Describe a piece of shared memory and take over the reference to it. */
int qseecom_tee_mem_init(struct qseecom_tee *qt, struct qseecom_tee_mem *mem,
			 struct tee_shm *shm, size_t offs, size_t size)
{
	mem->shm = shm;
	mem->offs = offs;
	mem->size = size;

	/* Other memory has no secure part. */
	if (!(shm->flags & TEE_SHM_POOL))
		return -EINVAL;
	mem->secure = xa_load(&to_qseecom_tee_pool(qt->pool)->secure, PHYS_PFN(shm->paddr));

	return 0;
}

/* The same for the memory of a parameter, which the TEE core has checked. */
int qseecom_tee_mem_get(struct qseecom_tee *qt, struct qseecom_tee_mem *mem,
			const struct tee_param *param)
{
	struct tee_shm *shm = param->u.memref.shm;

	if (!shm || !param->u.memref.size)
		return -EINVAL;

	refcount_inc(&shm->refcount);

	return qseecom_tee_mem_init(qt, mem, shm, param->u.memref.shm_offs,
				    param->u.memref.size);
}

/* The same for a buffer that a message refers to, which can be protected memory. */
int qseecom_tee_mem_get_buf(struct qseecom_tee *qt, struct qseecom_tee_mem *mem,
			    const struct tee_param *param)
{
	struct tee_shm *shm = param->u.memref.shm;

	if (!shm || !(shm->flags & TEE_SHM_DMA_BUF))
		return qseecom_tee_mem_get(qt, mem, param);

	if (!param->u.memref.size)
		return -EINVAL;

	refcount_inc(&shm->refcount);
	mem->shm = shm;
	mem->secure = NULL;
	mem->offs = param->u.memref.shm_offs;
	mem->size = param->u.memref.size;

	return 0;
}

void qseecom_tee_mem_put(struct qseecom_tee_mem *mem)
{
	if (mem->shm)
		tee_shm_put(mem->shm);
	mem->shm = NULL;
	mem->secure = NULL;
}

/* Check if a page of the secure world has something of both pieces. */
bool qseecom_tee_mem_shares_page(const struct qseecom_tee_mem *a,
				 const struct qseecom_tee_mem *b)
{
	size_t a_start = ALIGN_DOWN(a->offs, QSEECOM_TEE_PAGE_SIZE);
	size_t b_start = ALIGN_DOWN(b->offs, QSEECOM_TEE_PAGE_SIZE);

	return a->shm == b->shm && a_start < b->offs + b->size && b_start < a->offs + a->size;
}

/**
 * qseecom_tee_mem_try_claim() - Claim memory before the secure world gets it.
 * @qt:       The driver.
 * @mems:     The memory. Several pieces can be in the same shared memory.
 * @num_mems: Number of pieces.
 * @owner:    Who claims it.
 * @keep:     The memory is claimed until further notice, not just for a call.
 *
 * One owner at a time can use the secure part of shared memory, since another
 * one would write to it while the secure world does. Nothing has to be claimed of
 * protected memory, which only the secure world writes to.
 *
 * Return: Zero on success, -EAGAIN if another owner is going to release the
 * memory, -EBUSY if it keeps it.
 */
int qseecom_tee_mem_try_claim(struct qseecom_tee *qt, const struct qseecom_tee_mem *mems,
			      unsigned int num_mems, const void *owner, bool keep)
{
	struct qseecom_tee_pool *pool = to_qseecom_tee_pool(qt->pool);
	struct qseecom_tee_secure *secure;
	unsigned int i;

	guard(spinlock)(&pool->lock);

	for (i = 0; i < num_mems; i++) {
		secure = mems[i].secure;
		if (secure && secure->owner && secure->owner != owner)
			return secure->kept ? -EBUSY : -EAGAIN;
	}

	for (i = 0; i < num_mems; i++) {
		secure = mems[i].secure;
		if (!secure)
			continue;
		secure->owner = owner;
		secure->kept = keep;
		secure->claims++;
	}

	return 0;
}

/* Claim memory, and wait until it is free if that is going to happen. */
int qseecom_tee_mem_claim(struct qseecom_tee *qt, const struct qseecom_tee_mem *mems,
			  unsigned int num_mems, const void *owner, bool keep)
{
	struct qseecom_tee_pool *pool = to_qseecom_tee_pool(qt->pool);
	int ret;

	wait_event_idle(pool->wait,
			(ret = qseecom_tee_mem_try_claim(qt, mems, num_mems, owner,
							 keep)) != -EAGAIN);

	return ret;
}

/* The owner is about to release the memory, so others may wait for it. */
void qseecom_tee_mem_unkeep(struct qseecom_tee *qt, const struct qseecom_tee_mem *mems,
			    unsigned int num_mems)
{
	struct qseecom_tee_pool *pool = to_qseecom_tee_pool(qt->pool);
	unsigned int i;

	guard(spinlock)(&pool->lock);

	for (i = 0; i < num_mems; i++)
		if (mems[i].secure)
			mems[i].secure->kept = false;
}

/* Release what this owner has claimed, once for each piece. */
void qseecom_tee_mem_release(struct qseecom_tee *qt, const struct qseecom_tee_mem *mems,
			     unsigned int num_mems, const void *owner)
{
	struct qseecom_tee_pool *pool = to_qseecom_tee_pool(qt->pool);
	struct qseecom_tee_secure *secure;
	unsigned int i;

	scoped_guard(spinlock, &pool->lock) {
		for (i = 0; i < num_mems; i++) {
			secure = mems[i].secure;
			if (secure && secure->owner == owner && !--secure->claims)
				secure->owner = NULL;
		}
	}

	wake_up_all(&pool->wait);
}

/* The secure part of a piece, for the kernel and for the secure world */
void *qseecom_tee_mem_va(const struct qseecom_tee_mem *mem)
{
	return mem->secure->va + mem->offs;
}

phys_addr_t qseecom_tee_mem_pa(const struct qseecom_tee_mem *mem)
{
	return (mem->secure ? mem->secure->addr : mem->shm->paddr) + mem->offs;
}

/* Copy what userspace has written to the secure part, which has to be claimed. */
void qseecom_tee_mem_to_secure(const struct qseecom_tee_mem *mem)
{
	if (!mem->secure)
		return;

	memcpy(qseecom_tee_mem_va(mem), mem->shm->kaddr + mem->offs, mem->size);
	/* The secure world may have other memory attributes for it than we. */
	dma_wmb();
}

/* Show userspace what the secure world has written. */
void qseecom_tee_mem_from_secure(const struct qseecom_tee_mem *mem)
{
	if (!mem->secure)
		return;

	dma_rmb();
	memcpy(mem->shm->kaddr + mem->offs, qseecom_tee_mem_va(mem), mem->size);
}
