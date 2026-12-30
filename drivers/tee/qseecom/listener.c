// SPDX-License-Identifier: GPL-2.0-only
/*
 * Privileged device of the QSEECOM TEE driver
 *
 * Through this device userspace offers the services, called listeners, that
 * apps in the secure world depend on, and loads the libraries they need.
 *
 * Copyright (c) 2026, Santhosh <santhosh.user.why.red@gmail.com>
 */
#include <linux/err.h>
#include <linux/freezer.h>
#include <linux/limits.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/wait.h>

#include "qseecom_tee.h"

/**
 * struct qseecom_tee_supp - A supplicant that has opened the device.
 * @lock:      Protects @closed, @listeners, and the answer to a request.
 * @closed:    The device has been closed.
 * @req_lock:  Protects @requests.
 * @listeners: Its listeners.
 * @requests:  Listeners that have a request nobody has fetched yet.
 * @wait:      Woken up when there is a request.
 *
 * It is part of the TEE context and so stays as long as there is shared memory
 * of that context, which includes the buffers of all listeners.
 */
struct qseecom_tee_supp {
	struct mutex lock;
	bool closed;
	spinlock_t req_lock;
	struct list_head listeners;
	struct list_head requests;
	wait_queue_head_t wait;
};

/**
 * struct qseecom_tee_listener - A listener.
 * @base:       The part that belongs to the QSEECOM interface.
 * @qt:         The driver.
 * @supp:       The supplicant.
 * @registered: The secure world knows the listener. Until then it belongs to
 *              the worker that registers it.
 * @node:       Entry in the list of listeners.
 * @req_node:   Entry in the list of requests.
 * @fetched:    The supplicant has fetched a request and not answered it yet.
 *              Protected by @req_lock of the supplicant.
 * @mem:        Buffer for requests and answers.
 * @bufs:       Buffers that the last answer refers to. The app may use them for
 *              as long as its call takes, so they are kept until the next answer.
 * @work:       Unregisters the listener, which may have to wait for other calls.
 */
struct qseecom_tee_listener {
	struct qcom_qseecom_listener base;
	struct qseecom_tee *qt;
	struct qseecom_tee_supp *supp;
	bool registered;
	struct list_head node;
	struct list_head req_node;
	bool fetched;
	struct qseecom_tee_mem mem;
	struct qseecom_tee_mem bufs[QCOM_QSEECOM_MAX_BUFS];
	struct work_struct work;
};

/* Release and put the buffers of an answer. Unused entries are empty. */
static void qseecom_tee_put_bufs(struct qseecom_tee_listener *listener,
				 struct qseecom_tee_mem *bufs)
{
	unsigned int i;

	qseecom_tee_mem_release(listener->qt, bufs, QCOM_QSEECOM_MAX_BUFS, listener);
	for (i = 0; i < QCOM_QSEECOM_MAX_BUFS; i++)
		qseecom_tee_mem_put(&bufs[i]);
}

static void qseecom_tee_listener_free(struct qseecom_tee_listener *listener)
{
	qseecom_tee_put_bufs(listener, listener->bufs);
	qseecom_tee_mem_release(listener->qt, &listener->mem, 1, listener);
	qseecom_tee_mem_put(&listener->mem);
	kfree(listener);
}

static void qseecom_tee_unregister_work(struct work_struct *work)
{
	struct qseecom_tee_listener *listener =
		container_of(work, struct qseecom_tee_listener, work);

	/*
	 * Better lose the memory, and with it the ability to unload the driver,
	 * than have the secure world write to it later.
	 */
	if (!qcom_qseecom_listener_unregister(listener->qt->qseecom, &listener->base))
		qseecom_tee_listener_free(listener);
}

/* Called for a request, with the QSEECOM interface locked. */
static void qseecom_tee_request(struct qcom_qseecom_listener *base)
{
	struct qseecom_tee_listener *listener =
		container_of(base, struct qseecom_tee_listener, base);
	struct qseecom_tee_supp *supp = listener->supp;
	unsigned int i;

	qseecom_tee_mem_from_secure(&listener->mem);
	for (i = 0; i < QCOM_QSEECOM_MAX_BUFS && listener->bufs[i].shm; i++)
		qseecom_tee_mem_from_secure(&listener->bufs[i]);

	spin_lock(&supp->req_lock);
	list_add_tail(&listener->req_node, &supp->requests);
	spin_unlock(&supp->req_lock);

	wake_up_interruptible(&supp->wait);
}

static struct qseecom_tee_listener *
qseecom_tee_find_listener(struct qseecom_tee_supp *supp, u64 id)
{
	struct qseecom_tee_listener *listener;

	list_for_each_entry(listener, &supp->listeners, node)
		if (listener->base.id == id)
			return listener;

	return NULL;
}

/*
 * Take a listener away from its supplicant. The rest is up to the worker,
 * because calls that are in progress have to be finished first.
 */
static void qseecom_tee_remove_listener(struct qseecom_tee_supp *supp,
					struct qseecom_tee_listener *listener)
{
	lockdep_assert_held(&supp->lock);

	/* No request comes in after this. */
	qcom_qseecom_listener_stop(listener->qt->qseecom, &listener->base);

	spin_lock(&supp->req_lock);
	list_del_init(&listener->req_node);
	spin_unlock(&supp->req_lock);

	/* The same memory can be registered again, that waits for the worker. */
	qseecom_tee_mem_unkeep(listener->qt, &listener->mem, 1);
	qseecom_tee_mem_unkeep(listener->qt, listener->bufs, QCOM_QSEECOM_MAX_BUFS);

	list_del(&listener->node);
	queue_work(listener->qt->wq, &listener->work);
}

static int qseecom_tee_do_load_library(struct qseecom_tee_call *call)
{
	struct qcom_qseecom_image image;

	qseecom_tee_call_get_image(call, &image);

	return qcom_qseecom_load_library(call->qt->qseecom, &image);
}

static int qseecom_tee_load_library(struct qseecom_tee *qt, u32 num_params,
				    struct tee_param *param)
{
	struct qseecom_tee_call *call;
	int ret;

	if (num_params != 2 || param[1].u.value.b)
		return -EINVAL;

	call = qseecom_tee_call_alloc(qt, qseecom_tee_do_load_library);
	if (!call)
		return -ENOMEM;

	ret = qseecom_tee_call_set_image(call, &param[0], &param[1]);
	if (!ret)
		ret = qseecom_tee_call_run(call);

	qseecom_tee_call_put(call);
	return ret;
}

static int qseecom_tee_do_register(struct qseecom_tee_call *call)
{
	struct qseecom_tee_listener *listener = call->listener;
	struct qseecom_tee_supp *supp = listener->supp;
	struct qseecom_tee_mem mem = listener->mem;
	int ret;

	/* The listener may be gone, and its supplicant with it, before we are. */
	refcount_inc(&mem.shm->refcount);

	ret = qseecom_tee_mem_claim(call->qt, &listener->mem, 1, listener, true);
	if (!ret) {
		qseecom_tee_mem_to_secure(&listener->mem);
		ret = qcom_qseecom_listener_register(call->qt->qseecom, &listener->base);
	}

	mutex_lock(&supp->lock);
	if (ret) {
		list_del(&listener->node);
	} else {
		listener->registered = true;
		/* The task was killed, and nobody else is going to do this. */
		if (supp->closed)
			qseecom_tee_remove_listener(supp, listener);
	}
	mutex_unlock(&supp->lock);

	if (ret)
		qseecom_tee_listener_free(listener);
	qseecom_tee_mem_put(&mem);

	return ret;
}

static int qseecom_tee_register_listener(struct tee_context *ctx, u32 num_params,
					 struct tee_param *param)
{
	struct qseecom_tee *qt = tee_get_drvdata(ctx->teedev);
	struct qseecom_tee_supp *supp = ctx->data;
	struct qseecom_tee_listener *listener;
	struct qseecom_tee_call *call;
	int ret;

	if (num_params != 2 ||
	    param[0].attr != TEE_IOCTL_PARAM_ATTR_TYPE_VALUE_INPUT ||
	    param[1].attr != TEE_IOCTL_PARAM_ATTR_TYPE_MEMREF_INOUT ||
	    param[0].u.value.a > U32_MAX || param[0].u.value.b || param[0].u.value.c)
		return -EINVAL;

	call = qseecom_tee_call_alloc(qt, qseecom_tee_do_register);
	if (!call)
		return -ENOMEM;

	listener = kzalloc_obj(*listener);
	if (!listener) {
		ret = -ENOMEM;
		goto out;
	}

	listener->qt = qt;
	listener->supp = supp;
	INIT_LIST_HEAD(&listener->req_node);
	INIT_WORK(&listener->work, qseecom_tee_unregister_work);

	ret = qseecom_tee_mem_get(qt, &listener->mem, &param[1]);
	if (ret)
		goto err_free_listener;

	listener->base.id = param[0].u.value.a;
	listener->base.addr = qseecom_tee_mem_pa(&listener->mem);
	listener->base.size = listener->mem.size;
	listener->base.request = qseecom_tee_request;

	/* An app can call the listener before we are told that it is registered. */
	mutex_lock(&supp->lock);
	list_add_tail(&listener->node, &supp->listeners);
	mutex_unlock(&supp->lock);

	call->listener = listener;
	ret = qseecom_tee_call_run(call);
	goto out;

err_free_listener:
	qseecom_tee_listener_free(listener);
out:
	qseecom_tee_call_put(call);
	return ret;
}

static int qseecom_tee_unregister_listener(struct qseecom_tee_supp *supp, u32 num_params,
					   struct tee_param *param)
{
	struct qseecom_tee_listener *listener;

	if (num_params != 1 || param[0].attr != TEE_IOCTL_PARAM_ATTR_TYPE_VALUE_INPUT ||
	    param[0].u.value.b || param[0].u.value.c)
		return -EINVAL;

	guard(mutex)(&supp->lock);

	listener = qseecom_tee_find_listener(supp, param[0].u.value.a);
	if (!listener || !listener->registered)
		return -ENOENT;

	qseecom_tee_remove_listener(supp, listener);
	return 0;
}

static int qseecom_tee_supp_invoke(struct tee_context *ctx, struct tee_ioctl_invoke_arg *arg,
				   struct tee_param *param)
{
	struct qseecom_tee *qt = tee_get_drvdata(ctx->teedev);
	struct qseecom_tee_supp *supp = ctx->data;
	int ret;

	switch (arg->func) {
	case TEE_QSEECOM_CMD_LOAD_LIBRARY:
		ret = qseecom_tee_load_library(qt, arg->num_params, param);
		break;
	case TEE_QSEECOM_CMD_REGISTER_LISTENER:
		ret = qseecom_tee_register_listener(ctx, arg->num_params, param);
		break;
	case TEE_QSEECOM_CMD_UNREGISTER_LISTENER:
		ret = qseecom_tee_unregister_listener(supp, arg->num_params, param);
		break;
	default:
		return -EINVAL;
	}
	if (ret)
		return ret;

	arg->ret = 0;
	arg->ret_origin = 0;
	return 0;
}

static bool qseecom_tee_fetch_request(struct qseecom_tee_supp *supp, u32 *id)
{
	struct qseecom_tee_listener *listener;

	guard(spinlock)(&supp->req_lock);

	listener = list_first_entry_or_null(&supp->requests, struct qseecom_tee_listener,
					    req_node);
	if (!listener)
		return false;

	list_del_init(&listener->req_node);
	listener->fetched = true;
	*id = listener->base.id;
	return true;
}

static int qseecom_tee_supp_recv(struct tee_context *ctx, u32 *func, u32 *num_params,
				 struct tee_param *param)
{
	struct qseecom_tee_supp *supp = ctx->data;
	unsigned int i;

	/* The TEE core leaves references to shared memory to us here. */
	for (i = 0; i < *num_params; i++)
		if (tee_param_is_memref(&param[i]) && param[i].u.memref.shm)
			tee_shm_put(param[i].u.memref.shm);
	if (*num_params)
		return -EINVAL;

	return wait_event_freezable(supp->wait, qseecom_tee_fetch_request(supp, func));
}

static int qseecom_tee_get_answer_bufs(struct tee_context *ctx,
				       struct qseecom_tee_listener *listener,
				       struct qseecom_tee_mem *bufs,
				       struct qcom_qseecom_buf *refs,
				       u32 num_bufs, const struct tee_param *param)
{
	struct tee_shm *shm;
	unsigned int i;
	int ret;

	for (i = 0; i < num_bufs; i++) {
		if (param[i].attr != TEE_IOCTL_PARAM_ATTR_TYPE_VALUE_INOUT ||
		    param[i].u.value.c > INT_MAX)
			return -EINVAL;

		shm = tee_shm_get_from_id(ctx, param[i].u.value.c);
		if (IS_ERR(shm))
			return PTR_ERR(shm);

		ret = qseecom_tee_mem_init(listener->qt, &bufs[i], shm, 0, shm->size);
		if (ret)
			return ret;
		if (shm == listener->mem.shm)
			return -EINVAL;

		ret = qseecom_tee_set_ref(refs, i, listener->mem.size, param[i].u.value.a,
					  param[i].u.value.b, false, &bufs[i]);
		if (ret)
			return ret;
	}

	return 0;
}

static int qseecom_tee_supp_send(struct tee_context *ctx, u32 ret, u32 num_params,
				 struct tee_param *param)
{
	struct qcom_qseecom_buf refs[QCOM_QSEECOM_MAX_BUFS] = {};
	struct qseecom_tee_mem bufs[QCOM_QSEECOM_MAX_BUFS] = {};
	struct qseecom_tee_supp *supp = ctx->data;
	struct qseecom_tee_listener *listener;
	unsigned int i;
	u32 num_bufs;
	int rc;

	if (!num_params || num_params > 1 + QCOM_QSEECOM_MAX_BUFS ||
	    param[0].attr != TEE_IOCTL_PARAM_ATTR_TYPE_VALUE_INOUT ||
	    param[0].u.value.b || param[0].u.value.c)
		return -EINVAL;
	num_bufs = num_params - 1;

	guard(mutex)(&supp->lock);

	listener = qseecom_tee_find_listener(supp, param[0].u.value.a);
	if (!listener)
		return -ENOENT;

	/* The secure world leaves the memory alone only while it waits for us. */
	scoped_guard(spinlock, &supp->req_lock)
		if (!listener->fetched)
			return -EINVAL;

	rc = qseecom_tee_get_answer_bufs(ctx, listener, bufs, refs, num_bufs, param + 1);
	if (rc)
		goto err_put;

	rc = qseecom_tee_mem_try_claim(listener->qt, bufs, num_bufs, listener, true);
	if (rc) {
		rc = -EBUSY;
		goto err_put;
	}

	for (i = 0; i < num_bufs; i++)
		qseecom_tee_mem_to_secure(&bufs[i]);
	qseecom_tee_mem_to_secure(&listener->mem);
	for (i = 0; i < num_bufs; i++)
		qseecom_tee_put_address(qseecom_tee_mem_va(&listener->mem), &refs[i],
					qseecom_tee_mem_pa(&bufs[i]));

	/* The next request can come in before the answer has returned. */
	for (i = 0; i < QCOM_QSEECOM_MAX_BUFS; i++)
		swap(listener->bufs[i], bufs[i]);
	scoped_guard(spinlock, &supp->req_lock)
		listener->fetched = false;

	rc = qcom_qseecom_listener_respond(listener->qt->qseecom, &listener->base, !ret,
					   refs, num_bufs);
	if (rc) {
		/* There is no next request then. */
		for (i = 0; i < QCOM_QSEECOM_MAX_BUFS; i++)
			swap(listener->bufs[i], bufs[i]);
		scoped_guard(spinlock, &supp->req_lock)
			listener->fetched = true;
	}

	qseecom_tee_put_bufs(listener, bufs);
	return rc;

err_put:
	/* These haven't been claimed. */
	for (i = 0; i < num_bufs; i++)
		qseecom_tee_mem_put(&bufs[i]);
	return rc;
}

static void qseecom_tee_supp_get_version(struct tee_device *teedev,
					 struct tee_ioctl_version_data *vers)
{
	*vers = (struct tee_ioctl_version_data) {
		.impl_id = TEE_IMPL_ID_QSEECOM,
	};
}

static int qseecom_tee_supp_open(struct tee_context *ctx)
{
	struct qseecom_tee_supp *supp;

	supp = kzalloc_obj(*supp);
	if (!supp)
		return -ENOMEM;

	mutex_init(&supp->lock);
	spin_lock_init(&supp->req_lock);
	INIT_LIST_HEAD(&supp->listeners);
	INIT_LIST_HEAD(&supp->requests);
	init_waitqueue_head(&supp->wait);
	ctx->data = supp;

	return 0;
}

static void qseecom_tee_supp_close(struct tee_context *ctx)
{
	struct qseecom_tee_listener *listener, *tmp;
	struct qseecom_tee_supp *supp = ctx->data;

	guard(mutex)(&supp->lock);

	supp->closed = true;
	list_for_each_entry_safe(listener, tmp, &supp->listeners, node)
		if (listener->registered)
			qseecom_tee_remove_listener(supp, listener);
}

static void qseecom_tee_supp_release(struct tee_context *ctx)
{
	struct qseecom_tee_supp *supp = ctx->data;

	mutex_destroy(&supp->lock);
	kfree(supp);
}

const struct tee_driver_ops qseecom_tee_supp_ops = {
	.get_version = qseecom_tee_supp_get_version,
	.open = qseecom_tee_supp_open,
	.close_context = qseecom_tee_supp_close,
	.release = qseecom_tee_supp_release,
	.invoke_func = qseecom_tee_supp_invoke,
	.supp_recv = qseecom_tee_supp_recv,
	.supp_send = qseecom_tee_supp_send,
};
