.. SPDX-License-Identifier: GPL-2.0

================
Qualcomm QSEECOM
================

Before the SM8x50 series, the secure world of Qualcomm SoCs is called through
the QSEECOM interface. Newer ones have QTEE, see Documentation/tee/qtee.rst.
Apps in the secure world drive fingerprint sensors, keep keys and play protected
video, for example. The bootloader loads some of them, the others are loaded by
the system that needs them, from images that the secure world verifies.

Calls and listeners
===================

An app runs only while somebody calls it. A call carries a request and has room
for a response, both of them in a format that only the app and its client know.

Many apps need something from the normal world, most of all files and the RPMB
partition, where they keep data that can't be rolled back. Services that provide
this are called listeners. Each has a number, and a buffer that it shares with
the secure world::

     Client             Kernel             Secure world          Listener
       |                  |                      |                  |
       |---- request ---->|---- send ----------->|                  |
       |                  |<--- incomplete ------|                  |
       |                  |---- request ----------------------------->|
       |                  |<--- answer ------------------------------|
       |                  |---- respond -------->|                  |
       |<--- response ----|<--- success ---------|                  |

If the listener is serving another app at that time, the secure world returns
"blocked on listener" instead, and the kernel continues the call when the
listener is free. If there is no such listener, or if it goes away, the app is
told that its request failed.

A call that has been started is always finished, also if its client is killed
meanwhile, since the app and its listener would be stuck otherwise.

The driver in drivers/firmware/qcom/qcom_qseecom.c takes care of all this.
Drivers for a certain app, such as the one for UEFI variables, use it directly.

Machines
========

QSEECOM is only used on machines where it is known to work, which are listed in
``qcom_scm_qseecom_allowlist`` in drivers/firmware/qcom/qcom_scm.c. On others the
kernel log has "qseecom: untested machine, skipping" if the secure world has the
interface. The parameter ``qcom_scm.qseecom_untested=1`` uses it all the same. It
taints the kernel, since an error in the secure world can stop the whole system.

If that works, the machine can be added to the list. Some machines can take a call
to one app while another app waits for its listener. This can't be found out, so
the list has it too, and other machines get one call after the other. The
downstream device trees have it as ``qcom,qsee-reentrancy-support``.

Apps run in a part of the memory that the secure world has to know. A bootloader
that uses apps itself has told it already. It tells Android's kernel so with
``androidboot.keymaster=1``, or the downstream device tree has the property
``qcom,appsbl-qseecom-support``. Otherwise the kernel has to do it, and the device
tree needs ``qcom,qseecom-apps-region``. The downstream device tree has the address
as ``secapp-region``.

Interface for userspace
=======================

The driver in drivers/tee/qseecom registers two devices with the TEE subsystem,
which is described in Documentation/userspace-api/tee.rst. Both of them report
``TEE_IMPL_ID_QSEECOM``. The functions and their parameters are in
``include/uapi/linux/tee_qseecom.h``.

``/dev/tee[0-9]*`` is for clients. ``TEE_IOC_OPEN_SESSION`` opens an app by its
name, and takes its image for the case that it isn't loaded yet. An app that was
loaded this way is unloaded with its last session. Some apps are called by others
in the secure world though, keymaster in the first place, and have to stay. The
driver doesn't know which ones, so their client has to say so when it opens them.
``TEE_IOC_INVOKE`` sends a request.

Apps that are written for the GlobalPlatform API have sessions of their own. The
client opens and closes them with messages that the driver passes on, but doesn't
understand. So it can't close them for a client that dies. They end when the app
is unloaded.

``/dev/teepriv[0-9]*`` is for the program that provides the services. It registers
listeners with ``TEE_IOC_INVOKE``, waits for requests with ``TEE_IOC_SUPPL_RECV``
and answers them with ``TEE_IOC_SUPPL_SEND``. It should have a thread that waits
for requests from the start: listeners can only be registered while no app is in
the middle of a call, and an app may be calling the first listener by the time
the second one is registered. The program also loads the library that apps
are linked to, which has to be there before the first app: there is one for
32-bit apps, usually named cmnlib, and one for 64-bit apps, usually named
cmnlib64. On many phones the bootloader has loaded the first one already for an app
of its own.

The secure world uses the listener for the RPMB itself as well. It keeps the
versions of apps there, so that nobody can go back to an older one. SDM636 writes
to that table while it loads an app that is new to it, and refuses the app if
that fails. So this listener should be there before the first app, too.

Images come as several files, one with the extension .mdt and others with .b00,
.b01 and so on. The secure world wants all of them in one piece, the .mdt file
first.

Shared memory
=============

Requests, responses, images and the buffers of listeners have to be in shared
memory from ``TEE_IOC_SHM_ALLOC``.

The secure world doesn't work on that memory itself. While it uses a page,
nothing else may write to it, or it treats that as an attack and stops the whole
system. So the driver has a second piece of memory for each allocation, which
is contiguous and within the first 4 GiB, the part that 32-bit apps can reach.
It copies a request there before the call, and the response back after it. The
address of that piece doesn't change until the memory is freed. Only one call can
use an allocation at a time, a second one waits.

A message can refer to further buffers by their physical address. Userspace
doesn't know that address. It says where the message has room for it, and the
driver fills it in, in the copy that userspace has no access to.
Newer versions of the secure world also get a table of these places, and refuse
all other addresses. Older ones can't tell, and an app that takes an address from
its request may then be led to any memory. Only trusted programs should have
access to the devices.

The secure world gives an app access to whole pages of 4096 bytes. A buffer
therefore has to start at such a page of the shared memory, and an app can also
access what comes after the buffer in its last page. The driver doesn't copy that
part, and refuses a buffer that has a page in common with the request.

Protected memory
================

Some apps produce data that Linux must not see, such as a decrypted video. They
want memory that the hypervisor has taken away from Linux and given to the virtual
machine for this kind of data. If the secure world can do that, the driver has two
DMA-BUF heaps for it:

``protected,secure-video``
    For a compressed video that an app has decrypted and a video decoder reads.

``protected,trusted-ui``
    For what an app draws and the display controller shows.

Userspace registers such a buffer with ``TEE_IOC_SHM_REGISTER_FD``, and can then
pass it with a request like any other buffer. It can't be the request or the
response itself, nor go with the answer of a listener. The driver for the hardware
that reads the buffer has to support protected memory too.
