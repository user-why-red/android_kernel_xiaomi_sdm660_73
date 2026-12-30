/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * Interface of the TEE driver for Qualcomm QSEECOM.
 *
 * Copyright (c) 2026, Santhosh <santhosh.user.why.red@gmail.com>
 */
#ifndef _UAPI_LINUX_TEE_QSEECOM_H
#define _UAPI_LINUX_TEE_QSEECOM_H

/*
 * An image is the .mdt file of an app or a library followed by all of its .bNN
 * files in order. See Documentation/tee/qseecom.rst for the whole interface.
 *
 * Members of a value parameter that aren't mentioned here have to be zero.
 *
 * TEE_IOC_OPEN_SESSION on the client device opens an app. Apps have no UUID, so
 * that has to be zero, and the only login is TEE_IOCTL_LOGIN_PUBLIC.
 *
 * [in]     param[0].u.ubuf		Name of the app
 * [in]     param[1].u.memref		Image, only needed if the app isn't loaded
 * [in]     param[2].u.value.a		Size of the .mdt file in the image
 * [in]     param[2].u.value.b		Flags, TEE_QSEECOM_OPEN_*
 *
 * Without an image there is only param[0], and the call fails with ENOENT if
 * the app isn't loaded.
 */

/*
 * Leave the app loaded after its last session. This is for apps such as
 * keymaster, which other apps call without the driver knowing.
 */
#define TEE_QSEECOM_OPEN_KEEP_LOADED		(1ULL << 0)

/* Longest name of an app, with the terminating NUL that isn't passed */
#define TEE_QSEECOM_MAX_APP_NAME		64

/* Number of buffers that a message can refer to */
#define TEE_QSEECOM_MAX_BUFS			4

/*
 * Functions for TEE_IOC_INVOKE on the client device
 */

/*
 * Send a request to the app of the session.
 *
 * [in/out] param[0].u.memref		Request
 * [in/out] param[1].u.memref		Response
 *
 * For each buffer whose address the request contains, up to
 * TEE_QSEECOM_MAX_BUFS, two more parameters follow:
 *
 * [in/out] param[n].u.memref		The buffer
 * [in]     param[n + 1].u.value.a	Offset of its address in the request
 * [in]     param[n + 1].u.value.b	Size of the address, 4 or 8 bytes
 *
 * The driver writes the addresses into its copy of the request. They must not
 * overlap. What the app writes to its response and to the buffers is there when
 * the call returns.
 *
 * The secure world gives an app access to pages of 4096 bytes. A buffer has to
 * start at such a page of the shared memory, and none of its pages may have a part
 * of the request. The size can be any, but the app can access all of the last page.
 *
 * Calls that use the same shared memory wait for each other.
 *
 * A buffer can also be protected memory, from the DMA-BUF heap
 * "protected,secure-video" or "protected,trusted-ui". TEE_IOC_SHM_REGISTER_FD
 * turns it into shared memory for this device.
 */
#define TEE_QSEECOM_CMD_SEND			0

/*
 * The same for apps that are written for the GlobalPlatform API. Such an app has
 * sessions of its own, which are opened and closed with messages and have nothing
 * to do with the session here. The driver doesn't look into the messages.
 *
 * They have 8 bytes for each buffer, a 32-bit address and a 32-bit size. The
 * offset is that of the address, whose size is 4, and one more value is used:
 *
 * [in]     param[n + 1].u.value.c	Flags, TEE_QSEECOM_BUF_*
 *
 * No buffers can be passed when a session is closed. A command can only be
 * cancelled when the app isn't in the middle of a call, the driver waits for that.
 */
#define TEE_QSEECOM_CMD_GP_OPEN_SESSION		1
#define TEE_QSEECOM_CMD_GP_CLOSE_SESSION	2
#define TEE_QSEECOM_CMD_GP_INVOKE		3
#define TEE_QSEECOM_CMD_GP_CANCEL		4

/*
 * Give the app the address and size of a list with the buffer in it. This is how
 * apps expect memory that only the secure world can access.
 */
#define TEE_QSEECOM_BUF_LIST			(1ULL << 0)

/*
 * Functions for TEE_IOC_INVOKE on the privileged device, without a session
 */

/*
 * Load a library that apps are linked to. It stays loaded.
 *
 * [in]     param[0].u.memref		Image
 * [in]     param[1].u.value.a		Size of the .mdt file in the image
 */
#define TEE_QSEECOM_CMD_LOAD_LIBRARY		0

/*
 * Register a listener, a service that apps can call.
 *
 * [in]     param[0].u.value.a		ID of the service
 * [in/out] param[1].u.memref		Buffer for requests and answers
 *
 * Its requests arrive through TEE_IOC_SUPPL_RECV on the same file, without any
 * parameters. func is the ID of the service, the request is in its buffer.
 *
 * TEE_IOC_SUPPL_SEND sends the answer. ret is zero if there is an answer in the
 * buffer, anything else fails the request.
 *
 * [in/out] param[0].u.value.a		ID of the service
 *
 * For each buffer whose address the answer contains, up to
 * TEE_QSEECOM_MAX_BUFS, one more parameter follows:
 *
 * [in/out] param[n].u.value.a		Offset of its address in the answer
 * [in/out] param[n].u.value.b		Size of the address, 4 or 8 bytes
 * [in/out] param[n].u.value.c		ID of the shared memory
 *
 * These buffers belong to the app until the next request of this listener. That
 * is when the supplicant sees what the app has written to them, and when its own
 * changes since the answer are lost. Shared memory that another listener or call
 * is using is refused with EBUSY.
 *
 * Registering waits until no app is in the middle of a call. Such an app may be
 * waiting for a listener of the same file, so a program with several listeners
 * has to be receiving requests, in another thread, before it registers the
 * second one.
 *
 * Closing the file unregisters its listeners.
 */
#define TEE_QSEECOM_CMD_REGISTER_LISTENER	1

/*
 * Unregister a listener. A request that it hasn't answered fails.
 *
 * [in]     param[0].u.value.a		ID of the service
 */
#define TEE_QSEECOM_CMD_UNREGISTER_LISTENER	2

#endif /* _UAPI_LINUX_TEE_QSEECOM_H */
