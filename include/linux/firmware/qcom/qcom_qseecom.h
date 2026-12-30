/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Driver for Qualcomm Secure Execution Environment (SEE) interface (QSEECOM).
 * Responsible for setting up and managing QSEECOM client devices.
 *
 * Copyright (C) 2023 Maximilian Luz <luzmaximilian@gmail.com>
 * Copyright (c) 2026, Santhosh <santhosh.user.why.red@gmail.com>
 */

#ifndef __QCOM_QSEECOM_H
#define __QCOM_QSEECOM_H

#include <linux/auxiliary_bus.h>
#include <linux/dma-mapping.h>
#include <linux/list.h>
#include <linux/types.h>

#include <linux/firmware/qcom/qcom_scm.h>

struct qcom_qseecom;
struct qcom_qseecom_app;

#define QCOM_QSEECOM_MAX_APP_NAME	64

/* Number of buffers that one message can refer to */
#define QCOM_QSEECOM_MAX_BUFS		4

/**
 * struct qcom_qseecom_pdata - What the SCM driver knows about the interface.
 * @reentrant: Another app can be called while one waits for a listener.
 */
struct qcom_qseecom_pdata {
	bool reentrant;
};

/**
 * struct qseecom_client - QSEECOM client device.
 * @aux_dev: Underlying auxiliary device.
 * @qseecom: The QSEECOM interface.
 * @dma_dev: Device to allocate memory for that is shared with the secure world.
 * @app:     The application this client is for, NULL if it isn't for one.
 */
struct qseecom_client {
	struct auxiliary_device aux_dev;
	struct qcom_qseecom *qseecom;
	struct device *dma_dev;
	struct qcom_qseecom_app *app;
};

/**
 * struct qcom_qseecom_image - Image of an app or a library.
 * @addr:     Physical address. The image has to be contiguous.
 * @mdt_size: Size of the metadata (the .mdt file) at the start of the image.
 * @size:     Size of the whole image, which is the metadata followed by all
 *            segments (the .bNN files) in order.
 */
struct qcom_qseecom_image {
	phys_addr_t addr;
	u32 mdt_size;
	u32 size;
};

/**
 * struct qcom_qseecom_buf - A buffer that a message refers to.
 * @offset: Where the message contains the physical address of the buffer.
 * @size:   Size of the buffer. The secure world only accepts whole pages of 4 KiB,
 *          and the buffer has to start at one.
 * @is_64:  The address in the message has 64 bits, not 32.
 */
struct qcom_qseecom_buf {
	u32 offset;
	u32 size;
	bool is_64;
};

enum qcom_qseecom_listener_state {
	QCOM_QSEECOM_LISTENER_IDLE,
	QCOM_QSEECOM_LISTENER_REQUESTED,
	QCOM_QSEECOM_LISTENER_ANSWERED,
};

/**
 * struct qcom_qseecom_listener - A service that the secure world can call.
 * @id:      ID of the service.
 * @addr:    Physical address of the buffer for requests and responses.
 * @size:    Size of the buffer.
 * @request: Called when there is a request in the buffer. The answer is given
 *           with qcom_qseecom_listener_respond(), but not from this callback,
 *           which must not call any function of this interface.
 *
 * The other members are private to the QSEECOM driver.
 */
struct qcom_qseecom_listener {
	u32 id;
	phys_addr_t addr;
	u32 size;
	void (*request)(struct qcom_qseecom_listener *listener);

	/* private: */
	struct list_head node;
	enum qcom_qseecom_listener_state state;
	bool gone;
	u32 status;
	void *table;
};

struct qcom_qseecom_app *qcom_qseecom_app_get(struct qcom_qseecom *qseecom,
					      const char *name,
					      const struct qcom_qseecom_image *image);
void qcom_qseecom_app_put(struct qcom_qseecom_app *app);
void qcom_qseecom_app_keep(struct qcom_qseecom_app *app);
int qcom_qseecom_send(struct qcom_qseecom_app *app, enum qcom_scm_qseecom_func func,
		      phys_addr_t req, u32 req_size,
		      phys_addr_t rsp, u32 rsp_size,
		      const struct qcom_qseecom_buf *bufs, unsigned int num_bufs);
int qcom_qseecom_load_library(struct qcom_qseecom *qseecom,
			      const struct qcom_qseecom_image *image);

int qcom_qseecom_listener_register(struct qcom_qseecom *qseecom,
				   struct qcom_qseecom_listener *listener);
void qcom_qseecom_listener_stop(struct qcom_qseecom *qseecom,
				struct qcom_qseecom_listener *listener);
int qcom_qseecom_listener_unregister(struct qcom_qseecom *qseecom,
				     struct qcom_qseecom_listener *listener);
int qcom_qseecom_listener_respond(struct qcom_qseecom *qseecom,
				  struct qcom_qseecom_listener *listener, bool ok,
				  const struct qcom_qseecom_buf *bufs,
				  unsigned int num_bufs);

int qcom_qseecom_app_send(struct qseecom_client *client,
			  void *req, size_t req_size,
			  void *rsp, size_t rsp_size);

#endif /* __QCOM_QSEECOM_H */
