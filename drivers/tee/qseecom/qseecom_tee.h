/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2026, Santhosh <santhosh.user.why.red@gmail.com>
 */
#ifndef QSEECOM_TEE_H
#define QSEECOM_TEE_H

#include <linux/completion.h>
#include <linux/kref.h>
#include <linux/sizes.h>
#include <linux/tee_core.h>
#include <linux/tee_qseecom.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#include <linux/firmware/qcom/qcom_qseecom.h>
#include <linux/firmware/qcom/qcom_tzmem.h>

/* Page size of the secure world, whatever ours is */
#define QSEECOM_TEE_PAGE_SIZE	SZ_4K

/**
 * struct qseecom_tee - The driver.
 * @qseecom:     The QSEECOM interface.
 * @dma_dev:     Device that shared memory is allocated for.
 * @pool:        Shared memory of both devices.
 * @lists:       Memory for the lists that describe buffers.
 * @wq:          Runs everything that calls the secure world.
 * @teedev:      Device for clients.
 * @supp_teedev: Privileged device, for the services that apps need.
 */
struct qseecom_tee {
	struct qcom_qseecom *qseecom;
	struct device *dma_dev;
	struct tee_shm_pool *pool;
	struct qcom_tzmem_pool *lists;
	struct workqueue_struct *wq;
	struct tee_device *teedev;
	struct tee_device *supp_teedev;
};

struct qseecom_tee_secure;

/**
 * struct qseecom_tee_mem - A piece of shared memory, with a reference to it.
 * @shm:    The shared memory, or NULL.
 * @secure: The part of it that the secure world gets, or NULL for protected
 *          memory. That has only one part, and we can't access it.
 * @offs:   Start of the piece.
 * @size:   Size of the piece.
 */
struct qseecom_tee_mem {
	struct tee_shm *shm;
	struct qseecom_tee_secure *secure;
	size_t offs;
	size_t size;
};

struct qseecom_tee_listener;
struct qseecom_tee_session;

/*
 * What the memory of a call is for. A call that loads an image has only that,
 * the others have a request, a response and the buffers that the request refers
 * to.
 */
enum qseecom_tee_mem_index {
	QSEECOM_TEE_MEM_IMAGE = 0,
	QSEECOM_TEE_MEM_REQ = 0,
	QSEECOM_TEE_MEM_RSP,
	QSEECOM_TEE_MEM_BUFS,
	QSEECOM_TEE_NUM_MEMS = QSEECOM_TEE_MEM_BUFS + QCOM_QSEECOM_MAX_BUFS,
};

/**
 * struct qseecom_tee_call - A call to the secure world.
 * @work:     Runs @func.
 * @done:     Completed when @func has returned.
 * @ref:      One reference for the worker and one for the task that waits.
 * @qt:       The driver.
 * @func:     Makes the call.
 * @ret:      Return value of @func.
 * @session:  Session to open or to use.
 * @listener: Listener to register, which @func takes care of.
 * @name:     Name of the app to open.
 * @mdt_size: Size of the metadata of an image.
 * @keep:     The app to open has to stay loaded.
 * @mems:     Memory for the secure world, see &enum qseecom_tee_mem_index. It is
 *            claimed for the call, and filled before @func runs.
 * @num_mems: Number of used entries in @mems.
 * @request:  What the request is for.
 * @refs:     Where the request refers to its buffers.
 * @lists:    For each of these buffers the list that the app gets instead of the
 *            address, or NULL.
 * @num_bufs: Number of these buffers.
 *
 * A call that has been started has to be finished, and it can take as long as
 * a service in userspace likes. So that a task can be killed meanwhile, the
 * call is made by a worker and owns everything that it needs.
 */
struct qseecom_tee_call {
	struct work_struct work;
	struct completion done;
	struct kref ref;
	struct qseecom_tee *qt;
	int (*func)(struct qseecom_tee_call *call);
	int ret;

	struct qseecom_tee_session *session;
	struct qseecom_tee_listener *listener;
	char name[QCOM_QSEECOM_MAX_APP_NAME];
	u32 mdt_size;
	bool keep;
	struct qseecom_tee_mem mems[QSEECOM_TEE_NUM_MEMS];
	unsigned int num_mems;
	enum qcom_scm_qseecom_func request;
	struct qcom_qseecom_buf refs[QCOM_QSEECOM_MAX_BUFS];
	void *lists[QCOM_QSEECOM_MAX_BUFS];
	unsigned int num_bufs;
};

struct qseecom_tee_call *qseecom_tee_call_alloc(struct qseecom_tee *qt,
						int (*func)(struct qseecom_tee_call *call));
int qseecom_tee_call_run(struct qseecom_tee_call *call);
void qseecom_tee_call_put(struct qseecom_tee_call *call);
int qseecom_tee_call_set_image(struct qseecom_tee_call *call,
			       const struct tee_param *image,
			       const struct tee_param *mdt_size);
void qseecom_tee_call_get_image(struct qseecom_tee_call *call,
				struct qcom_qseecom_image *image);

int qseecom_tee_set_ref(struct qcom_qseecom_buf *refs, unsigned int num, size_t msg_size,
			u64 offset, u64 width, bool memref, const struct qseecom_tee_mem *mem);
void qseecom_tee_put_address(void *msg, const struct qcom_qseecom_buf *ref, phys_addr_t addr);

extern const struct tee_driver_ops qseecom_tee_client_ops;
extern const struct tee_driver_ops qseecom_tee_supp_ops;

int qseecom_tee_mem_init(struct qseecom_tee *qt, struct qseecom_tee_mem *mem,
			 struct tee_shm *shm, size_t offs, size_t size);
int qseecom_tee_mem_get(struct qseecom_tee *qt, struct qseecom_tee_mem *mem,
			const struct tee_param *param);
int qseecom_tee_mem_get_buf(struct qseecom_tee *qt, struct qseecom_tee_mem *mem,
			    const struct tee_param *param);
void qseecom_tee_mem_put(struct qseecom_tee_mem *mem);
bool qseecom_tee_mem_shares_page(const struct qseecom_tee_mem *a,
				 const struct qseecom_tee_mem *b);
int qseecom_tee_mem_try_claim(struct qseecom_tee *qt, const struct qseecom_tee_mem *mems,
			      unsigned int num_mems, const void *owner, bool keep);
int qseecom_tee_mem_claim(struct qseecom_tee *qt, const struct qseecom_tee_mem *mems,
			  unsigned int num_mems, const void *owner, bool keep);
void qseecom_tee_mem_unkeep(struct qseecom_tee *qt, const struct qseecom_tee_mem *mems,
			    unsigned int num_mems);
void qseecom_tee_mem_release(struct qseecom_tee *qt, const struct qseecom_tee_mem *mems,
			     unsigned int num_mems, const void *owner);
void *qseecom_tee_mem_va(const struct qseecom_tee_mem *mem);
phys_addr_t qseecom_tee_mem_pa(const struct qseecom_tee_mem *mem);
void qseecom_tee_mem_to_secure(const struct qseecom_tee_mem *mem);
void qseecom_tee_mem_from_secure(const struct qseecom_tee_mem *mem);

struct tee_shm_pool *qseecom_tee_pool_alloc(struct device *dma_dev);

#if IS_ENABLED(CONFIG_TEE_DMABUF_HEAPS)
void qseecom_tee_register_heaps(struct qseecom_tee *qt);
#else
static inline void qseecom_tee_register_heaps(struct qseecom_tee *qt)
{
}
#endif

#endif /* QSEECOM_TEE_H */
