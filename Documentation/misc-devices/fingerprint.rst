.. SPDX-License-Identifier: GPL-2.0

=====================================================
Fingerprint sensors that are read by the secure world
=====================================================

On many phones the SPI bus of the fingerprint sensor belongs to the secure
world. A trusted application takes the images, stores the templates and compares
them. Linux never sees an image and can't talk to the sensor.

User space sends its requests to the trusted application through the TEE
subsystem, see Documentation/tee/index.rst. This driver does what the trusted
application can't do itself: it supplies the sensor, resets it and passes on its
interrupt.

The driver doesn't know the sensor. Phones of one model come with sensors of
different vendors, and only the trusted application of the right vendor
recognizes its own. User space has to try them, or take the hint of the
bootloader if there is one.

Interface
=========

Each sensor has a character device, ``/dev/fingerprint0`` and so on. The
definitions are in ``include/uapi/linux/fingerprint.h``.

open
  Supplies the sensor and resets it. When the call returns, the trusted
  application can use the sensor. Only one open file is possible at a time,
  others get ``EBUSY``.

close
  Puts the sensor into reset and turns its supplies off. It loses its settings,
  so a service keeps the file open as long as it uses the sensor.

read
  Returns a ``__u32`` with the number of interrupts since the last read, and
  waits for one if there were none. With ``O_NONBLOCK`` it returns ``EAGAIN``
  instead of waiting.

poll
  Reports ``EPOLLIN`` when there is an interrupt to read.

``FINGERPRINT_IOC_RESET``
  Resets the sensor again, for example after the trusted application reported
  an error. Interrupts from before the reset are forgotten.

``FINGERPRINT_IOC_GET_IRQ``
  Returns the level of the interrupt line. A sensor holds it until the trusted
  application has asked for the reason.

An interrupt only says that the trusted application should look at the sensor.
It doesn't have to be a finger, and there can be one without a reason.

If the device goes away while the file is open, all calls return ``ENODEV`` and
poll reports ``EPOLLERR`` and ``EPOLLHUP``.

Waking up the system
====================

If the device tree has ``wakeup-source`` for the sensor and the file is open, a
finger wakes the system from suspend. ``power/wakeup`` of the device turns that
off. After an interrupt the system stays awake for a second. A program that
needs longer uses ``EPOLLWAKEUP`` or a wake lock of its own.
