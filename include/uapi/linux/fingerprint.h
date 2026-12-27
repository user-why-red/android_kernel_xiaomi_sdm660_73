/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * Fingerprint sensors that are read by the secure world
 *
 * Copyright (c) 2026, Santhosh <santhosh.user.why.red@gmail.com>
 *
 * See Documentation/misc-devices/fingerprint.rst.
 */
#ifndef _UAPI_LINUX_FINGERPRINT_H
#define _UAPI_LINUX_FINGERPRINT_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define FINGERPRINT_IOC_MAGIC	0xB9

/* Reset the sensor. Interrupts from before the reset are forgotten. */
#define FINGERPRINT_IOC_RESET	_IO(FINGERPRINT_IOC_MAGIC, 0)

/* Read the interrupt line: 1 while the sensor asserts it, otherwise 0. */
#define FINGERPRINT_IOC_GET_IRQ	_IOR(FINGERPRINT_IOC_MAGIC, 1, __u32)

#endif /* _UAPI_LINUX_FINGERPRINT_H */
