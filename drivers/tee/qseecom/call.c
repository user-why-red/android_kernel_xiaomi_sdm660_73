// SPDX-License-Identifier: GPL-2.0-only
/*
 * Client device of the QSEECOM TEE driver
 *
 * Copyright (c) 2026, Santhosh <santhosh.user.why.red@gmail.com>
 */
#include <linux/align.h>
#include <linux/err.h>
#include <linux/limits.h>
#include <linux/sched.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/xarray.h>

#include "qseecom_tee.h"

/* What a message to a GlobalPlatform app has for each of its buffers */
struct qseecom_tee_memref {
	__le32 addr;
	__le32 size;
};

/* A buffer in pieces, of which there can be more than one */
struct qseecom_tee_list {
	__le32 num;
	__le32 addr;
	__le32 size;
};

#define QSEECOM_TEE_LIST_SIZE	SZ_4K

/**
 * struct qseecom_tee_session - An open app.
 * @ref:  One reference for the entry in the client, and one for each call.
 * @qt:   The driver.
 * @app:  The app, or NULL if it hasn't been opened.
 * @work: Releases the app, which may have to wait for other calls.
 */
struct qseecom_tee_session {
	struct kref ref;
	struct qseecom_tee *qt;
	struct qcom_qseecom_app *app;
	struct work_struct work;
};

static void qseecom_tee_session_free_work(struct work_struct *work)
{
	struct qseecom_tee_session *session =
		container_of(work, struct qseecom_tee_session, work);

	qcom_qseecom_app_put(session->app);
	kfree(session);
}

static struct qseecom_tee_session *qseecom_tee_session_alloc(struct qseecom_tee *qt)
{
	struct qseecom_tee_session *session;

	session = kzalloc_obj(*session);
	if (!session)
		return NULL;

	kref_init(&session->ref);
	session->qt = qt;
	INIT_WORK(&session->work, qseecom_tee_session_free_work);

	return session;
}

static void qseecom_tee_session_release(struct kref *ref)
{
	struct qseecom_tee_session *session =
		container_of(ref, struct qseecom_tee_session, ref);

	if (session->app)
		queue_work(session->qt->wq, &session->work);
	else
		kfree(session);
}

static void qseecom_tee_session_put(struct qseecom_tee_session *session)
{
	kref_put(&session->ref, qseecom_tee_session_release);
}

static void qseecom_tee_call_release(struct kref *ref)
{
	struct qseecom_tee_call *call = container_of(ref, struct qseecom_tee_call, ref);
	unsigned int i;

	if (call->session)
		qseecom_tee_session_put(call->session);
	for (i = 0; i < ARRAY_SIZE(call->mems); i++)
		qseecom_tee_mem_put(&call->mems[i]);
	for (i = 0; i < ARRAY_SIZE(call->lists); i++)
		if (call->lists[i])
			qcom_tzmem_free(call->lists[i]);

	kfree(call);
}

void qseecom_tee_call_put(struct qseecom_tee_call *call)
{
	kref_put(&call->ref, qseecom_tee_call_release);
}

static void qseecom_tee_call_work(struct work_struct *work)
{
	struct qseecom_tee_call *call = container_of(work, struct qseecom_tee_call, work);
	struct qseecom_tee *qt = call->qt;
	unsigned int i;

	call->ret = qseecom_tee_mem_claim(qt, call->mems, call->num_mems, call, false);
	if (!call->ret) {
		for (i = 0; i < call->num_mems; i++)
			qseecom_tee_mem_to_secure(&call->mems[i]);
		call->ret = call->func(call);
		qseecom_tee_mem_release(qt, call->mems, call->num_mems, call);
	}

	complete(&call->done);
	qseecom_tee_call_put(call);
}

struct qseecom_tee_call *qseecom_tee_call_alloc(struct qseecom_tee *qt,
						int (*func)(struct qseecom_tee_call *call))
{
	struct qseecom_tee_call *call;

	call = kzalloc_obj(*call);
	if (!call)
		return NULL;

	kref_init(&call->ref);
	init_completion(&call->done);
	INIT_WORK(&call->work, qseecom_tee_call_work);
	call->qt = qt;
	call->func = func;

	return call;
}

/*
 * Run a call and wait for it. If the task is killed, the call goes on without
 * it, and its results are dropped with the last reference.
 */
int qseecom_tee_call_run(struct qseecom_tee_call *call)
{
	int ret;

	kref_get(&call->ref);
	queue_work(call->qt->wq, &call->work);

	ret = wait_for_completion_state(&call->done, TASK_KILLABLE | TASK_FREEZABLE);
	if (ret)
		return ret;

	return call->ret;
}

/* Take the image of an app or a library from two parameters. */
int qseecom_tee_call_set_image(struct qseecom_tee_call *call,
			       const struct tee_param *image,
			       const struct tee_param *mdt_size)
{
	struct qseecom_tee_mem *mem = &call->mems[QSEECOM_TEE_MEM_IMAGE];
	int ret;

	if (image->attr != TEE_IOCTL_PARAM_ATTR_TYPE_MEMREF_INPUT ||
	    mdt_size->attr != TEE_IOCTL_PARAM_ATTR_TYPE_VALUE_INPUT ||
	    mdt_size->u.value.c)
		return -EINVAL;

	ret = qseecom_tee_mem_get(call->qt, mem, image);
	if (ret)
		return ret;

	if (!mdt_size->u.value.a || mdt_size->u.value.a > mem->size)
		return -EINVAL;

	call->num_mems = 1;
	call->mdt_size = mdt_size->u.value.a;
	return 0;
}

/* Describe the image for the secure world. */
void qseecom_tee_call_get_image(struct qseecom_tee_call *call,
				struct qcom_qseecom_image *image)
{
	const struct qseecom_tee_mem *mem = &call->mems[QSEECOM_TEE_MEM_IMAGE];

	image->addr = qseecom_tee_mem_pa(mem);
	image->mdt_size = call->mdt_size;
	image->size = mem->size;
}

/*
 * Check and note where a message has the address of its buffer number @num. With
 * @memref it isn't just an address, but a &struct qseecom_tee_memref.
 *
 * The secure world gives an app access to whole pages, and only if the driver has
 * allowed all of each page. So a buffer has to start at a page, and the rest of its
 * last page, which is part of the same shared memory, goes with it.
 */
int qseecom_tee_set_ref(struct qcom_qseecom_buf *refs, unsigned int num, size_t msg_size,
			u64 offset, u64 width, bool memref, const struct qseecom_tee_mem *mem)
{
	size_t room = memref ? sizeof(struct qseecom_tee_memref) : width;
	size_t size = ALIGN(mem->size, QSEECOM_TEE_PAGE_SIZE);
	unsigned int i;
	u32 end;

	if (width != sizeof(u32) && (memref || width != sizeof(u64)))
		return -EINVAL;
	if (msg_size < room || offset > msg_size - room)
		return -EINVAL;
	if (!IS_ALIGNED(qseecom_tee_mem_pa(mem), QSEECOM_TEE_PAGE_SIZE))
		return -EINVAL;
	if (width == sizeof(u32) && qseecom_tee_mem_pa(mem) + size - 1 > U32_MAX)
		return -ERANGE;

	/* Two that overlap would make up an address that isn't of any buffer. */
	for (i = 0; i < num; i++) {
		end = refs[i].offset + (memref || refs[i].is_64 ? sizeof(u64) : sizeof(u32));
		if (offset < end && refs[i].offset < offset + room)
			return -EINVAL;
	}

	refs[num].offset = offset;
	refs[num].size = size;
	refs[num].is_64 = width == sizeof(u64);

	return 0;
}

/* Write the address of a buffer, or zero, to the secure part of a message. */
void qseecom_tee_put_address(void *msg, const struct qcom_qseecom_buf *ref, phys_addr_t addr)
{
	if (ref->is_64)
		put_unaligned_le64(addr, msg + ref->offset);
	else
		put_unaligned_le32(addr, msg + ref->offset);
	dma_wmb();
}

static int qseecom_tee_do_open(struct qseecom_tee_call *call)
{
	struct qcom_qseecom_image image;
	struct qcom_qseecom_app *app;

	if (call->num_mems)
		qseecom_tee_call_get_image(call, &image);

	app = qcom_qseecom_app_get(call->qt->qseecom, call->name,
				   call->num_mems ? &image : NULL);
	if (IS_ERR(app))
		return PTR_ERR(app);

	if (call->keep)
		qcom_qseecom_app_keep(app);
	call->session->app = app;
	return 0;
}

static int qseecom_tee_open_session(struct tee_context *ctx,
				    struct tee_ioctl_open_session_arg *arg,
				    struct tee_param *param)
{
	struct qseecom_tee *qt = tee_get_drvdata(ctx->teedev);
	struct xarray *sessions = ctx->data;
	struct qseecom_tee_call *call;
	size_t len;
	int ret;

	if ((arg->num_params != 1 && arg->num_params != 3) ||
	    param[0].attr != TEE_IOCTL_PARAM_ATTR_TYPE_UBUF_INPUT)
		return -EINVAL;

	/* Apps go by name, and there is no way to tell them who the client is. */
	if (memchr_inv(arg->uuid, 0, sizeof(arg->uuid)) ||
	    arg->clnt_login != TEE_IOCTL_LOGIN_PUBLIC)
		return -EINVAL;

	call = qseecom_tee_call_alloc(qt, qseecom_tee_do_open);
	if (!call)
		return -ENOMEM;

	len = param[0].u.ubuf.size;
	if (!len || len >= sizeof(call->name)) {
		ret = -EINVAL;
		goto out;
	}
	if (copy_from_user(call->name, param[0].u.ubuf.uaddr, len)) {
		ret = -EFAULT;
		goto out;
	}
	if (strlen(call->name) != len) {
		ret = -EINVAL;
		goto out;
	}

	if (arg->num_params == 3) {
		ret = qseecom_tee_call_set_image(call, &param[1], &param[2]);
		if (ret)
			goto out;
		if (param[2].u.value.b & ~TEE_QSEECOM_OPEN_KEEP_LOADED) {
			ret = -EINVAL;
			goto out;
		}
		call->keep = param[2].u.value.b & TEE_QSEECOM_OPEN_KEEP_LOADED;
	}

	call->session = qseecom_tee_session_alloc(qt);
	if (!call->session) {
		ret = -ENOMEM;
		goto out;
	}

	ret = qseecom_tee_call_run(call);
	if (ret)
		goto out;

	kref_get(&call->session->ref);
	ret = xa_alloc(sessions, &arg->session, call->session, xa_limit_31b, GFP_KERNEL);
	if (ret) {
		qseecom_tee_session_put(call->session);
		goto out;
	}

	arg->ret = 0;
	arg->ret_origin = 0;
out:
	qseecom_tee_call_put(call);
	return ret;
}

static int qseecom_tee_close_session(struct tee_context *ctx, u32 id)
{
	struct qseecom_tee_session *session;

	session = xa_erase(ctx->data, id);
	if (!session)
		return -EINVAL;

	qseecom_tee_session_put(session);
	return 0;
}

/*
 * Have an app get a list of the pieces that a buffer consists of, as it expects it
 * for memory that only the secure world can access. Ours is always in one piece.
 */
static int qseecom_tee_set_list(struct qseecom_tee_call *call, unsigned int num,
				const struct qseecom_tee_mem *mem)
{
	struct qseecom_tee_list *list;

	list = qcom_tzmem_alloc(call->qt->lists, QSEECOM_TEE_LIST_SIZE, GFP_KERNEL);
	if (!list)
		return -ENOMEM;
	call->lists[num] = list;

	if (upper_32_bits(qcom_tzmem_to_phys(list)))
		return -ERANGE;

	list->num = cpu_to_le32(1);
	list->addr = cpu_to_le32(qseecom_tee_mem_pa(mem));
	list->size = cpu_to_le32(call->refs[num].size);

	return 0;
}

/* Tell the app where its buffers are, in our copy of the request. */
static void qseecom_tee_put_bufs(struct qseecom_tee_call *call)
{
	const struct qseecom_tee_mem *bufs = &call->mems[QSEECOM_TEE_MEM_BUFS];
	void *msg = qseecom_tee_mem_va(&call->mems[QSEECOM_TEE_MEM_REQ]);
	struct qseecom_tee_memref memref;
	unsigned int i;

	for (i = 0; i < call->num_bufs; i++) {
		if (!call->lists[i]) {
			qseecom_tee_put_address(msg, &call->refs[i], qseecom_tee_mem_pa(&bufs[i]));
			continue;
		}

		memref.addr = cpu_to_le32(qcom_tzmem_to_phys(call->lists[i]));
		memref.size = cpu_to_le32(QSEECOM_TEE_LIST_SIZE);
		memcpy(msg + call->refs[i].offset, &memref, sizeof(memref));
	}
	dma_wmb();
}

/* Userspace gets the request back, but has no use for the addresses. */
static void qseecom_tee_clear_bufs(struct qseecom_tee_call *call)
{
	void *msg = qseecom_tee_mem_va(&call->mems[QSEECOM_TEE_MEM_REQ]);
	unsigned int i;

	for (i = 0; i < call->num_bufs; i++) {
		if (call->lists[i])
			memset(msg + call->refs[i].offset, 0, sizeof(struct qseecom_tee_memref));
		else
			qseecom_tee_put_address(msg, &call->refs[i], 0);
	}
}

static int qseecom_tee_do_send(struct qseecom_tee_call *call)
{
	const struct qseecom_tee_mem *req = &call->mems[QSEECOM_TEE_MEM_REQ];
	const struct qseecom_tee_mem *rsp = &call->mems[QSEECOM_TEE_MEM_RSP];
	unsigned int i;
	int ret;

	/*
	 * An app trusts the addresses that it gets. Userspace can't change them
	 * here, and it doesn't need to know them either.
	 */
	qseecom_tee_put_bufs(call);

	ret = qcom_qseecom_send(call->session->app, call->request,
				qseecom_tee_mem_pa(req), req->size,
				qseecom_tee_mem_pa(rsp), rsp->size,
				call->refs, call->num_bufs);

	qseecom_tee_clear_bufs(call);
	for (i = 0; i < call->num_mems; i++)
		qseecom_tee_mem_from_secure(&call->mems[i]);

	return ret;
}

static int qseecom_tee_set_bufs(struct qseecom_tee_call *call, const struct tee_param *param,
				unsigned int num_bufs)
{
	const struct qseecom_tee_mem *req = &call->mems[QSEECOM_TEE_MEM_REQ];
	struct qseecom_tee_mem *bufs = &call->mems[QSEECOM_TEE_MEM_BUFS];
	bool memref = call->request != QSEECOM_FUNC_SEND;
	unsigned int i;
	int ret;

	for (i = 0; i < num_bufs; i++, param += 2) {
		if (param[0].attr != TEE_IOCTL_PARAM_ATTR_TYPE_MEMREF_INOUT ||
		    param[1].attr != TEE_IOCTL_PARAM_ATTR_TYPE_VALUE_INPUT ||
		    param[1].u.value.c & ~TEE_QSEECOM_BUF_LIST ||
		    (param[1].u.value.c && !memref))
			return -EINVAL;

		ret = qseecom_tee_mem_get_buf(call->qt, &bufs[i], &param[0]);
		if (ret)
			return ret;

		/* An app that fills the buffer must not change an address with that. */
		if (qseecom_tee_mem_shares_page(&bufs[i], req))
			return -EINVAL;

		ret = qseecom_tee_set_ref(call->refs, i, req->size, param[1].u.value.a,
					  param[1].u.value.b, memref, &bufs[i]);
		if (ret)
			return ret;

		if (param[1].u.value.c & TEE_QSEECOM_BUF_LIST) {
			ret = qseecom_tee_set_list(call, i, &bufs[i]);
			if (ret)
				return ret;
		}
	}
	call->num_bufs = num_bufs;
	call->num_mems = QSEECOM_TEE_MEM_BUFS + num_bufs;

	return 0;
}

static int qseecom_tee_invoke(struct tee_context *ctx, struct tee_ioctl_invoke_arg *arg,
			      struct tee_param *param)
{
	struct qseecom_tee *qt = tee_get_drvdata(ctx->teedev);
	struct xarray *sessions = ctx->data;
	enum qcom_scm_qseecom_func request;
	struct qseecom_tee_call *call;
	int ret;

	switch (arg->func) {
	case TEE_QSEECOM_CMD_SEND:
		request = QSEECOM_FUNC_SEND;
		break;
	case TEE_QSEECOM_CMD_GP_OPEN_SESSION:
		request = QSEECOM_FUNC_GP_OPEN;
		break;
	case TEE_QSEECOM_CMD_GP_CLOSE_SESSION:
		request = QSEECOM_FUNC_GP_CLOSE;
		break;
	case TEE_QSEECOM_CMD_GP_INVOKE:
		request = QSEECOM_FUNC_GP_INVOKE;
		break;
	case TEE_QSEECOM_CMD_GP_CANCEL:
		request = QSEECOM_FUNC_GP_CANCEL;
		break;
	default:
		return -EINVAL;
	}

	/* There is nothing to operate on when a session is closed. */
	if (request == QSEECOM_FUNC_GP_CLOSE && arg->num_params != 2)
		return -EINVAL;

	if (arg->num_params < 2 || arg->num_params % 2 ||
	    arg->num_params > 2 + 2 * TEE_QSEECOM_MAX_BUFS ||
	    param[0].attr != TEE_IOCTL_PARAM_ATTR_TYPE_MEMREF_INOUT ||
	    param[1].attr != TEE_IOCTL_PARAM_ATTR_TYPE_MEMREF_INOUT)
		return -EINVAL;

	call = qseecom_tee_call_alloc(qt, qseecom_tee_do_send);
	if (!call)
		return -ENOMEM;
	call->request = request;

	xa_lock(sessions);
	call->session = xa_load(sessions, arg->session);
	if (call->session)
		kref_get(&call->session->ref);
	xa_unlock(sessions);
	if (!call->session) {
		ret = -EINVAL;
		goto out;
	}

	ret = qseecom_tee_mem_get(qt, &call->mems[QSEECOM_TEE_MEM_REQ], &param[0]);
	if (ret)
		goto out;

	ret = qseecom_tee_mem_get(qt, &call->mems[QSEECOM_TEE_MEM_RSP], &param[1]);
	if (ret)
		goto out;

	ret = qseecom_tee_set_bufs(call, param + 2, arg->num_params / 2 - 1);
	if (ret)
		goto out;

	ret = qseecom_tee_call_run(call);
	if (ret)
		goto out;

	arg->ret = 0;
	arg->ret_origin = 0;
out:
	qseecom_tee_call_put(call);
	return ret;
}

static void qseecom_tee_client_get_version(struct tee_device *teedev,
					   struct tee_ioctl_version_data *vers)
{
	*vers = (struct tee_ioctl_version_data) {
		.impl_id = TEE_IMPL_ID_QSEECOM,
	};
}

static int qseecom_tee_client_open(struct tee_context *ctx)
{
	struct xarray *sessions;

	sessions = kzalloc_obj(*sessions);
	if (!sessions)
		return -ENOMEM;

	xa_init_flags(sessions, XA_FLAGS_ALLOC1);
	ctx->data = sessions;

	return 0;
}

static void qseecom_tee_client_close(struct tee_context *ctx)
{
	struct qseecom_tee_session *session;
	struct xarray *sessions = ctx->data;
	unsigned long id;

	xa_for_each(sessions, id, session) {
		xa_erase(sessions, id);
		qseecom_tee_session_put(session);
	}
}

static void qseecom_tee_client_release(struct tee_context *ctx)
{
	struct xarray *sessions = ctx->data;

	xa_destroy(sessions);
	kfree(sessions);
}

const struct tee_driver_ops qseecom_tee_client_ops = {
	.get_version = qseecom_tee_client_get_version,
	.open = qseecom_tee_client_open,
	.close_context = qseecom_tee_client_close,
	.release = qseecom_tee_client_release,
	.open_session = qseecom_tee_open_session,
	.close_session = qseecom_tee_close_session,
	.invoke_func = qseecom_tee_invoke,
};
