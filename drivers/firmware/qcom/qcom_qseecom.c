// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Driver for Qualcomm Secure Execution Environment (SEE) interface (QSEECOM).
 * Responsible for setting up and managing QSEECOM client devices.
 *
 * Copyright (C) 2023 Maximilian Luz <luzmaximilian@gmail.com>
 * Copyright (c) 2026, Santhosh <santhosh.user.why.red@gmail.com>
 *
 * Apps run in the secure world only while a call from here is in progress. An
 * app that needs something from the normal world, such as a file or the RPMB
 * partition, asks a listener for it: its call returns unfinished, the listener
 * does the work in a buffer it shares with the secure world, and the answer
 * resumes the app. If another app is using the listener, the call returns
 * blocked and has to be continued once the listener is free.
 *
 * Until a call is finished, the secure world only takes certain others. Which
 * ones is up to &qcom_qseecom.reentrant, qseecom_can_send() and
 * qseecom_can_manage().
 */
#include <linux/auxiliary_bus.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/wait.h>

#include <linux/firmware/qcom/qcom_qseecom.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/firmware/qcom/qcom_tzmem.h>

/* Flags in the index of a table entry, the rest is the offset */
#define QSEECOM_SG_CONTIGUOUS	BIT(31)
#define QSEECOM_SG_64BIT	BIT(30)
#define QSEECOM_SG_OFFSET_MAX	(BIT(30) - 1)

/* The SCM driver tries for about 0.6 s if the secure world is busy, then we repeat that. */
#define QSEECOM_BUSY_RETRIES	3
#define QSEECOM_BUSY_WAIT_MS	30

/**
 * struct qseecom_sg_entry - Tells the secure world about an address in a message.
 * @index: Offset of the address in the message, and flags.
 * @size:  Size of the memory at that address.
 */
struct qseecom_sg_entry {
	__le32 index;
	__le32 size;
};

#define QSEECOM_SG_TABLE_SIZE	(QCOM_QSEECOM_MAX_BUFS * sizeof(struct qseecom_sg_entry))

/**
 * struct qcom_qseecom - The QSEECOM interface.
 * @dev:       The QSEECOM platform device.
 * @pool:      Memory for the tables that go with messages.
 * @lock:      Protects everything below, and allows one call at a time. It is
 *             released while a call waits for a listener, or for a secure world
 *             that is busy.
 * @wait:      Woken up when a call or a listener may be able to go on.
 * @apps:      Apps that are in use, and those that could not be unloaded.
 * @listeners: Registered listeners.
 * @blocked:   Number of calls that are waiting for a listener.
 * @managing:  A call that manages apps is in progress.
 * @reentrant: An app can be called while another one is blocked.
 * @sg_table:  The secure world wants a table of the addresses in a message.
 * @sessions:  Blocked calls are continued by session, not by app.
 */
struct qcom_qseecom {
	struct device *dev;
	struct qcom_tzmem_pool *pool;
	struct mutex lock;
	wait_queue_head_t wait;
	struct list_head apps;
	struct list_head listeners;
	unsigned int blocked;
	bool managing;
	bool reentrant;
	bool sg_table;
	bool sessions;
};

/**
 * struct qcom_qseecom_app - An app that is in use.
 * @qseecom: The interface.
 * @node:    Entry in the list of apps.
 * @users:   Number of users. An app without any is being loaded, or it could
 *           not be unloaded.
 * @id:      ID that the secure world gave the app.
 * @unload:  The app has to be unloaded after its last user. That isn't so if it
 *           was there before us, usually because the bootloader needs it too, or
 *           after qcom_qseecom_app_keep().
 * @blocked: A call to the app is waiting for a listener.
 * @name:    Name that the first user gave the app. The secure world goes by the
 *           one in the image, which isn't always that of the file.
 */
struct qcom_qseecom_app {
	struct qcom_qseecom *qseecom;
	struct list_head node;
	unsigned int users;
	u32 id;
	bool unload;
	bool blocked;
	char name[QCOM_QSEECOM_MAX_APP_NAME];
};

/*
 * Wait with the lock released, but check the condition with the lock held.
 * This can't be interrupted: a call that has been started must be finished, or
 * the app, and everything that waits for its listener, would be stuck.
 */
#define qseecom_wait(qseecom, condition)					\
	((void)___wait_event((qseecom)->wait, condition, TASK_IDLE, 0, 0,	\
			     mutex_unlock(&(qseecom)->lock);			\
			     schedule();					\
			     mutex_lock(&(qseecom)->lock)))

/*
 * Release the lock for a moment, since another call may need it to pass on the
 * answer that a busy secure world is waiting for.
 */
static void qseecom_pause(struct qcom_qseecom *qseecom)
{
	mutex_unlock(&qseecom->lock);
	msleep(QSEECOM_BUSY_WAIT_MS);
	mutex_lock(&qseecom->lock);
}

/* Check if a call has to be repeated because the secure world was busy. */
static bool qseecom_try_again(struct qcom_qseecom *qseecom, int ret, unsigned int *retries)
{
	if (ret != -EBUSY || *retries == QSEECOM_BUSY_RETRIES)
		return false;

	(*retries)++;
	qseecom_pause(qseecom);

	return true;
}

/*
 * The same for a call that lets an app go on which waits in the secure world.
 * Nobody else can do that, and the app would be stuck without it, so never give
 * up. The secure world hasn't taken a call that it was too busy for.
 */
static bool qseecom_must_try_again(struct qcom_qseecom *qseecom, int ret, unsigned int *retries)
{
	if (ret != -EBUSY)
		return false;

	if (++*retries == QSEECOM_BUSY_RETRIES)
		dev_warn(qseecom->dev, "the secure world is busy, an app has to wait\n");
	qseecom_pause(qseecom);

	return true;
}

/* Loading and unloading, and changes to listeners, need all apps at rest. */
static bool qseecom_can_manage(struct qcom_qseecom *qseecom)
{
	return !qseecom->managing && !qseecom->blocked;
}

static bool qseecom_can_send(struct qcom_qseecom *qseecom, struct qcom_qseecom_app *app)
{
	if (qseecom->managing || app->blocked)
		return false;

	return qseecom->blocked <= (qseecom->reentrant ? 1 : 0);
}

static struct qcom_qseecom_listener *
qseecom_find_listener(struct qcom_qseecom *qseecom, u32 id)
{
	struct qcom_qseecom_listener *listener;

	list_for_each_entry(listener, &qseecom->listeners, node)
		if (listener->id == id)
			return listener;

	return NULL;
}

static bool qseecom_is_leaving(struct qcom_qseecom *qseecom, u32 id)
{
	struct qcom_qseecom_listener *listener = qseecom_find_listener(qseecom, id);

	return listener && listener->gone;
}

static void qseecom_free_table(struct qcom_qseecom_listener *listener)
{
	if (listener->table)
		qcom_tzmem_free(listener->table);
	listener->table = NULL;
}

static int qseecom_fill_table(struct qseecom_sg_entry *table,
			      const struct qcom_qseecom_buf *bufs, unsigned int num_bufs)
{
	unsigned int i;
	u32 index;

	if (num_bufs > QCOM_QSEECOM_MAX_BUFS)
		return -EINVAL;

	memset(table, 0, QSEECOM_SG_TABLE_SIZE);

	for (i = 0; i < num_bufs; i++) {
		if (bufs[i].offset > QSEECOM_SG_OFFSET_MAX)
			return -EINVAL;

		index = bufs[i].offset | QSEECOM_SG_CONTIGUOUS;
		if (bufs[i].is_64)
			index |= QSEECOM_SG_64BIT;

		table[i].index = cpu_to_le32(index);
		table[i].size = cpu_to_le32(bufs[i].size);
	}

	return 0;
}

/* Have a listener do what the secure world asks for, and pass the answer on. */
static int qseecom_serve(struct qcom_qseecom *qseecom, struct qcom_scm_qseecom_resp *resp)
{
	struct qcom_qseecom_listener *listener;
	u32 status = QSEECOM_RESULT_FAILURE;
	unsigned int retries = 0;
	phys_addr_t table = 0;
	u32 id = resp->data;
	int ret;

	listener = qseecom_find_listener(qseecom, id);
	if (listener && !listener->gone) {
		if (listener->table) {
			memset(listener->table, 0, QSEECOM_SG_TABLE_SIZE);
			table = qcom_tzmem_to_phys(listener->table);
		}

		listener->state = QCOM_QSEECOM_LISTENER_REQUESTED;
		listener->request(listener);
		qseecom_wait(qseecom, listener->gone ||
				      listener->state == QCOM_QSEECOM_LISTENER_ANSWERED);

		if (listener->state == QCOM_QSEECOM_LISTENER_ANSWERED)
			status = listener->status;
	} else {
		dev_warn_ratelimited(qseecom->dev, "no listener for service %#x\n", id);
	}

	/* The app has to be resumed in any case, it can deal with a failure. */
	do {
		ret = qcom_scm_qseecom_listener_respond(id, status, table,
							table ? QSEECOM_SG_TABLE_SIZE : 0,
							resp);
	} while (qseecom_must_try_again(qseecom, ret, &retries));
	if (ret)
		dev_err(qseecom->dev, "failed to answer for listener %#x: %d\n", id, ret);

	if (listener) {
		listener->state = QCOM_QSEECOM_LISTENER_IDLE;
		wake_up_all(&qseecom->wait);
	}

	return ret;
}

static int qseecom_continue(struct qcom_qseecom *qseecom, struct qcom_qseecom_app *app,
			    u32 session, struct qcom_scm_qseecom_resp *resp)
{
	int ret;

	if (qseecom->sessions) {
		ret = qcom_scm_qseecom_continue(session, true, resp);
		if (!ret || ret == -EBUSY || !app)
			return ret;
		/* The downstream driver tries the app then, whatever the error is. */
	}

	return qcom_scm_qseecom_continue(app->id, false, resp);
}

/* Wait for a listener that serves another app, then continue the call. */
static int qseecom_unblock(struct qcom_qseecom *qseecom, struct qcom_qseecom_app *app,
			   struct qcom_scm_qseecom_resp *resp)
{
	struct qcom_qseecom_listener *listener;
	u32 session = resp->resp_type;
	unsigned int retries = 0;
	u32 id = resp->data;
	int ret;

	listener = qseecom_find_listener(qseecom, id);
	if (!listener || (!app && !qseecom->sessions)) {
		dev_err(qseecom->dev, "can't continue a call blocked on listener %#x\n", id);
		return -EIO;
	}

	do {
		/* It can't be freed meanwhile, that needs all calls to be finished. */
		qseecom_wait(qseecom, listener->state == QCOM_QSEECOM_LISTENER_IDLE);
		ret = qseecom_continue(qseecom, app, session, resp);
	} while (qseecom_must_try_again(qseecom, ret, &retries));
	if (ret)
		dev_err(qseecom->dev, "failed to continue a blocked call: %d\n", ret);

	return ret;
}

static bool qseecom_is_unfinished(const struct qcom_scm_qseecom_resp *resp)
{
	return resp->result == QSEECOM_RESULT_INCOMPLETE ||
	       resp->result == QSEECOM_RESULT_BLOCKED_ON_LISTENER;
}

/*
 * See a call through until the secure world is done with it. @app is NULL for
 * calls that aren't made to an app.
 */
static int qseecom_finish(struct qcom_qseecom *qseecom, struct qcom_qseecom_app *app,
			  struct qcom_scm_qseecom_resp *resp)
{
	int ret = 0;

	lockdep_assert_held(&qseecom->lock);

	if (qseecom_is_unfinished(resp)) {
		qseecom->blocked++;
		if (app)
			app->blocked = true;

		do {
			if (resp->result == QSEECOM_RESULT_INCOMPLETE)
				ret = qseecom_serve(qseecom, resp);
			else
				ret = qseecom_unblock(qseecom, app, resp);
		} while (!ret && qseecom_is_unfinished(resp));

		if (app)
			app->blocked = false;
		qseecom->blocked--;
		wake_up_all(&qseecom->wait);
	}

	if (ret)
		return ret;

	return resp->result == QSEECOM_RESULT_SUCCESS ? 0 : -EIO;
}

static void qseecom_begin_managing(struct qcom_qseecom *qseecom)
{
	qseecom_wait(qseecom, qseecom_can_manage(qseecom));
	qseecom->managing = true;
}

static void qseecom_end_managing(struct qcom_qseecom *qseecom)
{
	qseecom->managing = false;
	wake_up_all(&qseecom->wait);
}

static struct qcom_qseecom_app *qseecom_find_app(struct qcom_qseecom *qseecom,
						 const char *name)
{
	struct qcom_qseecom_app *app;

	list_for_each_entry(app, &qseecom->apps, node)
		if (!strcmp(app->name, name))
			return app;

	return NULL;
}

/* Ask the secure world for the ID of an app, which tells whether it is there. */
static int qseecom_look_up_app(struct qcom_qseecom *qseecom, struct qcom_qseecom_app *app)
{
	unsigned int retries = 0;
	int ret;

	do {
		ret = qcom_scm_qseecom_app_get_id(app->name, &app->id);
	} while (qseecom_try_again(qseecom, ret, &retries));

	return ret;
}

static void qseecom_stop_app(struct qcom_qseecom *qseecom, struct qcom_qseecom_app *app)
{
	struct qcom_scm_qseecom_resp resp = {};
	unsigned int retries = 0;
	int ret;

	do {
		ret = qcom_scm_qseecom_app_shutdown(app->id, &resp);
	} while (qseecom_try_again(qseecom, ret, &retries));
	if (!ret)
		ret = qseecom_finish(qseecom, NULL, &resp);
	if (ret)
		dev_err(qseecom->dev, "failed to unload app %s: %d\n", app->name, ret);
	else
		app->unload = false;
}

static int qseecom_start_app(struct qcom_qseecom *qseecom, struct qcom_qseecom_app *app,
			     const struct qcom_qseecom_image *image)
{
	struct qcom_scm_qseecom_resp resp = {};
	unsigned int retries = 0;
	int ret;

	/* This also finds an app of ours that could not be unloaded. */
	ret = qseecom_look_up_app(qseecom, app);
	if (ret != -ENOENT)
		return ret;

	/* It doesn't if the app has another name in there, so unload it first. */
	if (app->unload)
		qseecom_stop_app(qseecom, app);

	if (!image)
		return ret;

	do {
		ret = qcom_scm_qseecom_app_start(image->addr, image->mdt_size, image->size,
						 &resp);
	} while (qseecom_try_again(qseecom, ret, &retries));
	if (!ret)
		ret = qseecom_finish(qseecom, NULL, &resp);
	if (ret) {
		/* Don't leave an app behind that got only half way. */
		if (!qseecom_look_up_app(qseecom, app)) {
			app->unload = true;
			qseecom_stop_app(qseecom, app);
		}
		goto err;
	}

	if (resp.resp_type == QSEECOM_SCM_RES_APP_ID) {
		app->id = resp.data;
		app->unload = true;
		return 0;
	}

	/*
	 * An app that gives up while it starts, because a listener couldn't help
	 * it, ends in a success as well, but without an ID.
	 */
	ret = qseecom_look_up_app(qseecom, app);
	if (!ret) {
		app->unload = true;
		return 0;
	}
	if (ret == -ENOENT)
		ret = -EIO;
err:
	dev_err(qseecom->dev, "failed to load app %s: %d\n", app->name, ret);
	return ret;
}

/* An app that is still ours to unload has to be remembered. */
static void qseecom_drop_app(struct qcom_qseecom_app *app)
{
	if (app->unload)
		return;

	list_del(&app->node);
	kfree(app);
}

/*
 * Two users can know the same app by different names. The ID tells, and there
 * must be only one struct for it.
 */
static struct qcom_qseecom_app *qseecom_unite_app(struct qcom_qseecom *qseecom,
						  struct qcom_qseecom_app *app)
{
	struct qcom_qseecom_app *other;

	list_for_each_entry(other, &qseecom->apps, node) {
		if (other == app || other->id != app->id)
			continue;

		/* Without a user it is only here because it could not be unloaded. */
		if (other->users)
			swap(app, other);
		else
			app->unload = true;

		list_del(&other->node);
		kfree(other);
		break;
	}

	return app;
}

/**
 * qcom_qseecom_app_get() - Get an app, and load it if necessary.
 * @qseecom: The QSEECOM interface.
 * @name:    Name of the app.
 * @image:   Image to load if the app isn't there yet, or NULL.
 *
 * The secure world checks the signature of the image. A library that the app
 * needs has to be loaded before, with qcom_qseecom_load_library(). The image
 * is not used any more when this function returns.
 *
 * Return: The app, to be released with qcom_qseecom_app_put(), or an ERR_PTR().
 * -ENOENT if the app isn't loaded and there is no image.
 */
struct qcom_qseecom_app *qcom_qseecom_app_get(struct qcom_qseecom *qseecom,
					      const char *name,
					      const struct qcom_qseecom_image *image)
{
	struct qcom_qseecom_app *app;
	int ret = 0;

	struct qcom_qseecom_app *new __free(kfree) = kzalloc_obj(*new);
	if (!new)
		return ERR_PTR(-ENOMEM);

	if (!*name || strscpy(new->name, name) < 0)
		return ERR_PTR(-EINVAL);

	new->qseecom = qseecom;

	guard(mutex)(&qseecom->lock);

	app = qseecom_find_app(qseecom, name);
	if (app && app->users) {
		app->users++;
		return app;
	}

	/* Somebody else may have loaded the app while we waited for our turn. */
	qseecom_begin_managing(qseecom);
	app = qseecom_find_app(qseecom, name);
	if (!app) {
		app = no_free_ptr(new);
		list_add_tail(&app->node, &qseecom->apps);
	}

	if (!app->users) {
		ret = qseecom_start_app(qseecom, app, image);
		if (!ret)
			app = qseecom_unite_app(qseecom, app);
	}
	if (!ret)
		app->users++;
	else
		qseecom_drop_app(app);
	qseecom_end_managing(qseecom);

	return ret ? ERR_PTR(ret) : app;
}
EXPORT_SYMBOL_GPL(qcom_qseecom_app_get);

/**
 * qcom_qseecom_app_put() - Release an app.
 * @app: The app.
 *
 * Shuts the app down if this was its last user and it was loaded by us, unless
 * it is to be kept. If that fails, the last one of its next users tries again.
 */
void qcom_qseecom_app_put(struct qcom_qseecom_app *app)
{
	struct qcom_qseecom *qseecom = app->qseecom;

	guard(mutex)(&qseecom->lock);

	if (app->users > 1) {
		app->users--;
		return;
	}

	/* The app may get another user while we wait, so keep ours until then. */
	qseecom_begin_managing(qseecom);
	if (!--app->users) {
		if (app->unload)
			qseecom_stop_app(qseecom, app);
		qseecom_drop_app(app);
	}
	qseecom_end_managing(qseecom);
}
EXPORT_SYMBOL_GPL(qcom_qseecom_app_put);

/**
 * qcom_qseecom_app_keep() - Leave an app loaded.
 * @app: The app.
 *
 * The app isn't shut down when its last user releases it. This is for apps like
 * keymaster, which other apps call without the normal world knowing.
 */
void qcom_qseecom_app_keep(struct qcom_qseecom_app *app)
{
	guard(mutex)(&app->qseecom->lock);

	app->unload = false;
}
EXPORT_SYMBOL_GPL(qcom_qseecom_app_keep);

/**
 * qcom_qseecom_load_library() - Load a library for apps.
 * @qseecom: The QSEECOM interface.
 * @image:   Image of the library.
 *
 * Apps are linked to a common library, one for 32-bit and one for 64-bit apps,
 * which has to be loaded before the first of them. It stays loaded.
 *
 * Return: Zero on success, negative errno on failure.
 */
int qcom_qseecom_load_library(struct qcom_qseecom *qseecom,
			      const struct qcom_qseecom_image *image)
{
	struct qcom_scm_qseecom_resp resp = {};
	unsigned int retries = 0;
	int ret;

	guard(mutex)(&qseecom->lock);

	qseecom_begin_managing(qseecom);
	do {
		ret = qcom_scm_qseecom_load_library(image->addr, image->mdt_size, image->size,
						    &resp);
	} while (qseecom_try_again(qseecom, ret, &retries));
	if (!ret)
		ret = qseecom_finish(qseecom, NULL, &resp);
	qseecom_end_managing(qseecom);

	return ret;
}
EXPORT_SYMBOL_GPL(qcom_qseecom_load_library);

/**
 * qcom_qseecom_send() - Send a request to an app and wait for its response.
 * @app:      The app.
 * @func:     What the request is for. This only selects the call. A session of a
 *            GlobalPlatform app is known to the app and its client alone.
 * @req:      Physical address of the request.
 * @req_size: Size of the request.
 * @rsp:      Physical address of the buffer for the response.
 * @rsp_size: Size of that buffer.
 * @bufs:     Buffers that the request refers to by their address. NULL for a
 *            plain call, which doesn't tell the secure world about buffers.
 * @num_bufs: Number of these buffers.
 *
 * Memory for a 32-bit app has to be below 4 GiB. This may wait for a listener,
 * for as long as that takes, and can't be interrupted.
 *
 * Return: Zero on success, negative errno on failure.
 */
int qcom_qseecom_send(struct qcom_qseecom_app *app, enum qcom_scm_qseecom_func func,
		      phys_addr_t req, u32 req_size,
		      phys_addr_t rsp, u32 rsp_size,
		      const struct qcom_qseecom_buf *bufs, unsigned int num_bufs)
{
	struct qcom_qseecom *qseecom = app->qseecom;
	struct qcom_scm_qseecom_resp resp = {};
	unsigned int retries = 0;
	int ret;

	void *table __free(qcom_tzmem) = NULL;

	if (bufs && qseecom->sg_table) {
		table = qcom_tzmem_alloc(qseecom->pool, QSEECOM_SG_TABLE_SIZE, GFP_KERNEL);
		if (!table)
			return -ENOMEM;

		ret = qseecom_fill_table(table, bufs, num_bufs);
		if (ret)
			return ret;
	}

	guard(mutex)(&qseecom->lock);

	do {
		qseecom_wait(qseecom, qseecom_can_send(qseecom, app));
		ret = qcom_scm_qseecom_send(app->id, func, req, req_size, rsp, rsp_size,
					    table ? qcom_tzmem_to_phys(table) : 0,
					    table ? QSEECOM_SG_TABLE_SIZE : 0, &resp);
	} while (qseecom_try_again(qseecom, ret, &retries));
	if (ret) {
		dev_err(qseecom->dev, "failed to call app %s: %d\n", app->name, ret);
		return ret;
	}

	return qseecom_finish(qseecom, app, &resp);
}
EXPORT_SYMBOL_GPL(qcom_qseecom_send);

/**
 * qcom_qseecom_listener_register() - Offer a service to the secure world.
 * @qseecom:  The QSEECOM interface.
 * @listener: The listener, with its public members set.
 *
 * Return: Zero on success, -EBUSY if there is a listener with this ID already,
 * another negative errno on failure.
 */
int qcom_qseecom_listener_register(struct qcom_qseecom *qseecom,
				   struct qcom_qseecom_listener *listener)
{
	unsigned int retries = 0;
	int ret;

	listener->state = QCOM_QSEECOM_LISTENER_IDLE;
	listener->gone = false;
	listener->table = NULL;
	if (qseecom->sg_table) {
		listener->table = qcom_tzmem_alloc(qseecom->pool, QSEECOM_SG_TABLE_SIZE,
						   GFP_KERNEL);
		if (!listener->table)
			return -ENOMEM;
	}

	guard(mutex)(&qseecom->lock);

	/* A service that is being restarted may not have left completely. */
	qseecom_wait(qseecom, qseecom_can_manage(qseecom) &&
			      !qseecom_is_leaving(qseecom, listener->id));
	if (qseecom_find_listener(qseecom, listener->id)) {
		qseecom_free_table(listener);
		return -EBUSY;
	}

	qseecom_begin_managing(qseecom);
	do {
		ret = qcom_scm_qseecom_listener_register(listener->id, listener->addr,
							 listener->size, &qseecom->sessions);
	} while (qseecom_try_again(qseecom, ret, &retries));
	if (ret)
		qseecom_free_table(listener);
	else
		list_add_tail(&listener->node, &qseecom->listeners);
	qseecom_end_managing(qseecom);

	return ret;
}
EXPORT_SYMBOL_GPL(qcom_qseecom_listener_register);

/**
 * qcom_qseecom_listener_stop() - Stop answering requests.
 * @qseecom:  The QSEECOM interface.
 * @listener: The listener.
 *
 * An app that is waiting for the listener, or calls it from now on, is told
 * that it failed. Unlike qcom_qseecom_listener_unregister(), which has to
 * follow, this doesn't wait for any app. Somebody who provides several services
 * has to stop all of them first, as an app may need another one to get done.
 */
void qcom_qseecom_listener_stop(struct qcom_qseecom *qseecom,
				struct qcom_qseecom_listener *listener)
{
	guard(mutex)(&qseecom->lock);

	listener->gone = true;
	wake_up_all(&qseecom->wait);
}
EXPORT_SYMBOL_GPL(qcom_qseecom_listener_stop);

/**
 * qcom_qseecom_listener_unregister() - Withdraw a service.
 * @qseecom:  The QSEECOM interface.
 * @listener: The listener.
 *
 * Stops the listener if that hasn't been done, and waits until no app is in the
 * middle of a call.
 *
 * Return: Zero on success. After a failure the secure world may still write to
 * the buffer of the listener, so it must not be freed. The listener itself can
 * be freed in any case.
 */
int qcom_qseecom_listener_unregister(struct qcom_qseecom *qseecom,
				     struct qcom_qseecom_listener *listener)
{
	unsigned int retries = 0;
	int ret;

	guard(mutex)(&qseecom->lock);

	listener->gone = true;
	wake_up_all(&qseecom->wait);

	qseecom_begin_managing(qseecom);
	do {
		ret = qcom_scm_qseecom_listener_deregister(listener->id);
	} while (qseecom_try_again(qseecom, ret, &retries));
	if (ret)
		dev_err(qseecom->dev, "failed to deregister listener %#x: %d\n",
			listener->id, ret);

	list_del(&listener->node);
	qseecom_free_table(listener);
	qseecom_end_managing(qseecom);

	return ret;
}
EXPORT_SYMBOL_GPL(qcom_qseecom_listener_unregister);

/**
 * qcom_qseecom_listener_respond() - Answer a request of the secure world.
 * @qseecom:  The QSEECOM interface.
 * @listener: The listener that got the request.
 * @ok:       True if the answer is in the buffer of the listener, false if the
 *            request could not be handled at all.
 * @bufs:     Buffers that the answer refers to by their address.
 * @num_bufs: Number of these buffers.
 *
 * Return: Zero on success, -EINVAL if there is no request to answer or @bufs
 * is not valid. In the latter case the request still needs an answer.
 */
int qcom_qseecom_listener_respond(struct qcom_qseecom *qseecom,
				  struct qcom_qseecom_listener *listener, bool ok,
				  const struct qcom_qseecom_buf *bufs,
				  unsigned int num_bufs)
{
	int ret;

	guard(mutex)(&qseecom->lock);

	if (listener->state != QCOM_QSEECOM_LISTENER_REQUESTED)
		return -EINVAL;

	if (listener->table) {
		ret = qseecom_fill_table(listener->table, bufs, num_bufs);
		if (ret)
			return ret;
	}

	listener->status = ok ? QSEECOM_RESULT_SUCCESS : QSEECOM_RESULT_FAILURE;
	listener->state = QCOM_QSEECOM_LISTENER_ANSWERED;
	wake_up_all(&qseecom->wait);

	return 0;
}
EXPORT_SYMBOL_GPL(qcom_qseecom_listener_respond);

/**
 * qcom_qseecom_app_send() - Send to and receive data from a given QSEE app.
 * @client:   The QSEECOM client associated with the target app.
 * @req:      Request buffer sent to the app (must be TZ memory).
 * @req_size: Size of the request buffer.
 * @rsp:      Response buffer, written to by the app (must be TZ memory).
 * @rsp_size: Size of the response buffer.
 *
 * Sends a request to the QSEE app associated with the given client and read
 * back its response. The caller must provide two DMA memory regions, one for
 * the request and one for the response, and fill out the @req region with the
 * respective (app-specific) request data. The QSEE app reads this and returns
 * its response in the @rsp region.
 *
 * Return: Zero on success, nonzero on failure.
 */
int qcom_qseecom_app_send(struct qseecom_client *client,
			  void *req, size_t req_size,
			  void *rsp, size_t rsp_size)
{
	return qcom_qseecom_send(client->app, QSEECOM_FUNC_SEND,
				 qcom_tzmem_to_phys(req), req_size,
				 qcom_tzmem_to_phys(rsp), rsp_size, NULL, 0);
}
EXPORT_SYMBOL_GPL(qcom_qseecom_app_send);

/**
 * struct qseecom_client_desc - A client device to create.
 * @app_name: The app that the client needs, or NULL if it doesn't need one.
 * @dev_name: Name of the client device.
 */
struct qseecom_client_desc {
	const char *app_name;
	const char *dev_name;
};

static void qseecom_client_release(struct device *dev)
{
	struct qseecom_client *client;

	client = container_of(dev, struct qseecom_client, aux_dev.dev);
	kfree(client);
}

static void qseecom_client_remove(void *data)
{
	struct qseecom_client *client = data;

	auxiliary_device_delete(&client->aux_dev);
	if (client->app)
		qcom_qseecom_app_put(client->app);
	auxiliary_device_uninit(&client->aux_dev);
}

static int qseecom_client_register(struct qcom_qseecom *qseecom,
				   const struct qseecom_client_desc *desc)
{
	struct qcom_qseecom_app *app = NULL;
	struct qseecom_client *client;
	int ret;

	/* Try to find the app, skip device if not found */
	if (desc->app_name) {
		app = qcom_qseecom_app_get(qseecom, desc->app_name, NULL);
		if (IS_ERR(app))
			return PTR_ERR(app) == -ENOENT ? 0 : PTR_ERR(app);

		dev_info(qseecom->dev, "setting up client for %s\n", desc->app_name);
	}

	/* Allocate and set-up the client device */
	client = kzalloc_obj(*client);
	if (!client) {
		ret = -ENOMEM;
		goto err_put_app;
	}

	client->aux_dev.name = desc->dev_name;
	client->aux_dev.dev.parent = qseecom->dev;
	client->aux_dev.dev.release = qseecom_client_release;
	client->qseecom = qseecom;
	client->dma_dev = qseecom->dev->parent;
	client->app = app;

	ret = auxiliary_device_init(&client->aux_dev);
	if (ret) {
		kfree(client);
		goto err_put_app;
	}

	ret = auxiliary_device_add(&client->aux_dev);
	if (ret) {
		auxiliary_device_uninit(&client->aux_dev);
		goto err_put_app;
	}

	return devm_add_action_or_reset(qseecom->dev, qseecom_client_remove, client);

err_put_app:
	if (app)
		qcom_qseecom_app_put(app);
	return ret;
}

/*
 * Clients for applications are only created if the app has already been loaded,
 * usually by the firmware.
 */
static const struct qseecom_client_desc qcom_qseecom_clients[] = {
	{ "qcom.tz.uefisecapp", "uefisecapp" },
	{ NULL, "tee" },
};

static void qseecom_free_apps(void *data)
{
	struct qcom_qseecom *qseecom = data;
	struct qcom_qseecom_app *app, *tmp;

	/* The clients are gone, so these are the ones that could not be unloaded. */
	list_for_each_entry_safe(app, tmp, &qseecom->apps, node)
		kfree(app);
}

static int qcom_qseecom_probe(struct platform_device *qseecom_dev)
{
	const struct qcom_qseecom_pdata *pdata = dev_get_platdata(&qseecom_dev->dev);
	const struct qcom_tzmem_pool_config pool_config = {
		.policy = QCOM_TZMEM_POLICY_ON_DEMAND,
		.max_size = SZ_64K,
	};
	struct qcom_qseecom *qseecom;
	int ret;
	int i;

	qseecom = devm_kzalloc(&qseecom_dev->dev, sizeof(*qseecom), GFP_KERNEL);
	if (!qseecom)
		return -ENOMEM;

	qseecom->dev = &qseecom_dev->dev;
	init_waitqueue_head(&qseecom->wait);
	INIT_LIST_HEAD(&qseecom->apps);
	INIT_LIST_HEAD(&qseecom->listeners);
	qseecom->reentrant = pdata && pdata->reentrant;
	qseecom->sg_table = qcom_scm_qseecom_has_sg_table();

	ret = devm_mutex_init(qseecom->dev, &qseecom->lock);
	if (ret)
		return ret;

	qseecom->pool = devm_qcom_tzmem_pool_new(qseecom->dev, &pool_config);
	if (IS_ERR(qseecom->pool))
		return PTR_ERR(qseecom->pool);

	ret = devm_add_action_or_reset(qseecom->dev, qseecom_free_apps, qseecom);
	if (ret)
		return ret;

	/* Set up the client devices */
	for (i = 0; i < ARRAY_SIZE(qcom_qseecom_clients); i++) {
		ret = qseecom_client_register(qseecom, &qcom_qseecom_clients[i]);
		if (ret)
			return ret;
	}

	return 0;
}

static struct platform_driver qcom_qseecom_driver = {
	.driver = {
		.name	= "qcom_qseecom",
	},
	.probe = qcom_qseecom_probe,
};

static int __init qcom_qseecom_init(void)
{
	return platform_driver_register(&qcom_qseecom_driver);
}
subsys_initcall(qcom_qseecom_init);

MODULE_AUTHOR("Maximilian Luz <luzmaximilian@gmail.com>");
MODULE_DESCRIPTION("Driver for the Qualcomm SEE (QSEECOM) interface");
MODULE_LICENSE("GPL");
