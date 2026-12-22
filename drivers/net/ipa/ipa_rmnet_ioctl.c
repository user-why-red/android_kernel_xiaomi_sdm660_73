// SPDX-License-Identifier: GPL-2.0

/* Downstream rmnet_ipa ioctl interface for the modem network device.
 *
 * Qualcomm's vendor data stack (netmgrd) does not drive the modem data
 * path through rtnetlink alone. Before it creates any rmnet link it
 * queries the IPA network device with the private RMNET_IOCTL_* calls
 * that the downstream rmnet_ipa driver implements, and it retries
 * forever if they fail. This answers those calls from the
 * configuration this driver already uses, so that an unmodified vendor
 * userspace can bring up data calls.
 *
 * Nothing here reconfigures the hardware. Requests for a data format
 * the endpoints are not set up for fail, rather than being accepted
 * and then silently not honoured.
 */

#include <linux/if.h>
#include <linux/netdevice.h>
#include <linux/uaccess.h>

#include "ipa.h"
#include "ipa_endpoint.h"
#include "ipa_modem.h"

/* Basic ioctls, in the SIOCDEVPRIVATE range */
#define RMNET_IOCTL_SET_LLP_ETHERNET	0x89f1
#define RMNET_IOCTL_SET_LLP_IP		0x89f2
#define RMNET_IOCTL_GET_LLP		0x89f3
#define RMNET_IOCTL_SET_QOS_ENABLE	0x89f4
#define RMNET_IOCTL_SET_QOS_DISABLE	0x89f5
#define RMNET_IOCTL_GET_QOS		0x89f6
#define RMNET_IOCTL_GET_OPMODE		0x89f7
#define RMNET_IOCTL_OPEN		0x89f8
#define RMNET_IOCTL_CLOSE		0x89f9
#define RMNET_IOCTL_EXTENDED		0x89fd

/* Extended ioctls */
#define RMNET_IOCTL_GET_SUPPORTED_FEATURES	0x0000
#define RMNET_IOCTL_SET_MRU			0x0001
#define RMNET_IOCTL_GET_MRU			0x0002
#define RMNET_IOCTL_GET_EPID			0x0003
#define RMNET_IOCTL_GET_DRIVER_NAME		0x0004
#define RMNET_IOCTL_ADD_MUX_CHANNEL		0x0005
#define RMNET_IOCTL_SET_EGRESS_DATA_FORMAT	0x0006
#define RMNET_IOCTL_SET_INGRESS_DATA_FORMAT	0x0007
#define RMNET_IOCTL_GET_EP_PAIR			0x0010
#define RMNET_IOCTL_GET_SG_SUPPORT		0x0017

#define RMNET_IOCTL_FEAT_NOTIFY_MUX_CHANNEL	BIT(0)
#define RMNET_IOCTL_FEAT_SET_EGRESS_DATA_FORMAT	BIT(1)
#define RMNET_IOCTL_FEAT_SET_INGRESS_DATA_FORMAT BIT(2)

#define RMNET_IOCTL_EGRESS_FORMAT_MAP		BIT(1)
#define RMNET_IOCTL_EGRESS_FORMAT_AGGREGATION	BIT(2)
#define RMNET_IOCTL_EGRESS_FORMAT_MUXING	BIT(3)
#define RMNET_IOCTL_EGRESS_FORMAT_CHECKSUM	BIT(4)

#define RMNET_IOCTL_INGRESS_FORMAT_MAP		BIT(1)
#define RMNET_IOCTL_INGRESS_FORMAT_DEAGGREGATION BIT(2)
#define RMNET_IOCTL_INGRESS_FORMAT_DEMUXING	BIT(3)
#define RMNET_IOCTL_INGRESS_FORMAT_CHECKSUM	BIT(4)
#define RMNET_IOCTL_INGRESS_FORMAT_AGG_DATA	BIT(5)

#define RMNET_MODE_NONE		0
#define RMNET_MODE_LLP_IP	BIT(1)

struct rmnet_ioctl_data {
	u32 operation_mode;
};

struct rmnet_ioctl_extended {
	u32 extended_ioctl;
	union {
		u32 data;
		s8 if_name[IFNAMSIZ];
		struct {
			u32 mux_id;
			s8 vchannel_name[IFNAMSIZ];
		} rmnet_mux_val;
		struct {
			u32 consumer_pipe_num;
			u32 producer_pipe_num;
		} ipa_ep_pair;
		struct {
			u32 data;
			u32 agg_size;
			u32 agg_count;
		} ingress_format;
	} u;
};

/* The downstream driver reports a fixed endpoint ID of 1 */
#define RMNET_IPA_EPID		1

static int rmnet_ioctl_put_mode(void __user *data, u32 mode)
{
	struct rmnet_ioctl_data ioctl_data = { .operation_mode = mode };

	return copy_to_user(data, &ioctl_data, sizeof(ioctl_data)) ?
		-EFAULT : 0;
}

static int rmnet_ioctl_egress_format(struct net_device *netdev,
				     struct ipa_endpoint *tx, u32 format)
{
	if (!(format & RMNET_IOCTL_EGRESS_FORMAT_MAP) || !tx->config.qmap) {
		netdev_warn(netdev, "egress format %#x: QMAP required\n",
			    format);
		return -EOPNOTSUPP;
	}

	if ((format & RMNET_IOCTL_EGRESS_FORMAT_CHECKSUM) &&
	    !tx->config.checksum) {
		netdev_warn(netdev,
			    "egress format %#x: no checksum offload\n", format);
		return -EOPNOTSUPP;
	}

	if (format & RMNET_IOCTL_EGRESS_FORMAT_AGGREGATION) {
		netdev_warn(netdev, "egress format %#x: no aggregation\n",
			    format);
		return -EOPNOTSUPP;
	}

	return 0;
}

static int rmnet_ioctl_ingress_format(struct net_device *netdev,
				      struct ipa_endpoint *rx,
				      const struct rmnet_ioctl_extended *ext)
{
	u32 format = ext->u.data;

	if (!(format & RMNET_IOCTL_INGRESS_FORMAT_MAP) || !rx->config.qmap) {
		netdev_warn(netdev, "ingress format %#x: QMAP required\n",
			    format);
		return -EOPNOTSUPP;
	}

	if ((format & RMNET_IOCTL_INGRESS_FORMAT_CHECKSUM) &&
	    !rx->config.checksum) {
		netdev_warn(netdev,
			    "ingress format %#x: no checksum offload\n", format);
		return -EOPNOTSUPP;
	}

	/* Aggregated frames are split up by rmnet, so the only limit is
	 * that one must fit in a receive buffer.
	 */
	if ((format & RMNET_IOCTL_INGRESS_FORMAT_AGG_DATA) &&
	    ext->u.ingress_format.agg_size > rx->config.rx.buffer_size) {
		netdev_warn(netdev, "ingress aggregate %u exceeds buffer %u\n",
			    ext->u.ingress_format.agg_size,
			    rx->config.rx.buffer_size);
		return -EOPNOTSUPP;
	}

	return 0;
}

static int rmnet_ioctl_extended(struct net_device *netdev,
				struct ipa_endpoint *tx,
				struct ipa_endpoint *rx, void __user *data)
{
	struct rmnet_ioctl_extended ext;
	bool reply = false;
	int ret = 0;

	if (copy_from_user(&ext, data, sizeof(ext)))
		return -EFAULT;

	switch (ext.extended_ioctl) {
	case RMNET_IOCTL_GET_SUPPORTED_FEATURES:
		ext.u.data = RMNET_IOCTL_FEAT_NOTIFY_MUX_CHANNEL |
			     RMNET_IOCTL_FEAT_SET_EGRESS_DATA_FORMAT |
			     RMNET_IOCTL_FEAT_SET_INGRESS_DATA_FORMAT;
		reply = true;
		break;

	case RMNET_IOCTL_SET_MRU:
		/* Receive buffers are sized for the largest aggregate */
		if (ext.u.data > rx->config.rx.buffer_size)
			ret = -EINVAL;
		break;

	case RMNET_IOCTL_GET_MRU:
		ext.u.data = rx->config.rx.buffer_size;
		reply = true;
		break;

	case RMNET_IOCTL_GET_EPID:
		ext.u.data = RMNET_IPA_EPID;
		reply = true;
		break;

	case RMNET_IOCTL_GET_EP_PAIR:
		/* Consumer and producer are named from the IPA's side */
		ext.u.ipa_ep_pair.consumer_pipe_num = tx->endpoint_id;
		ext.u.ipa_ep_pair.producer_pipe_num = rx->endpoint_id;
		reply = true;
		break;

	case RMNET_IOCTL_GET_DRIVER_NAME:
		strscpy((char *)ext.u.if_name, netdev->name,
			sizeof(ext.u.if_name));
		reply = true;
		break;

	case RMNET_IOCTL_ADD_MUX_CHANNEL:
		/* rmnet links demultiplex in software, nothing to set up */
		break;

	case RMNET_IOCTL_SET_EGRESS_DATA_FORMAT:
		ret = rmnet_ioctl_egress_format(netdev, tx, ext.u.data);
		break;

	case RMNET_IOCTL_SET_INGRESS_DATA_FORMAT:
		ret = rmnet_ioctl_ingress_format(netdev, rx, &ext);
		break;

	case RMNET_IOCTL_GET_SG_SUPPORT:
		ext.u.data = 0;
		reply = true;
		break;

	default:
		netdev_dbg(netdev, "unsupported extended ioctl %#x\n",
			   ext.extended_ioctl);
		ret = -EOPNOTSUPP;
		break;
	}

	if (!ret && reply && copy_to_user(data, &ext, sizeof(ext)))
		ret = -EFAULT;

	return ret;
}

int ipa_modem_rmnet_ioctl(struct net_device *netdev, struct ipa_endpoint *tx,
			  struct ipa_endpoint *rx, void __user *data, int cmd)
{
	if (!ns_capable(dev_net(netdev)->user_ns, CAP_NET_ADMIN))
		return -EPERM;

	switch (cmd) {
	case RMNET_IOCTL_SET_LLP_IP:
	case RMNET_IOCTL_SET_QOS_DISABLE:
	case RMNET_IOCTL_OPEN:
	case RMNET_IOCTL_CLOSE:
		return 0;

	case RMNET_IOCTL_SET_LLP_ETHERNET:
	case RMNET_IOCTL_SET_QOS_ENABLE:
		return -EOPNOTSUPP;

	case RMNET_IOCTL_GET_LLP:
	case RMNET_IOCTL_GET_OPMODE:
		return rmnet_ioctl_put_mode(data, RMNET_MODE_LLP_IP);

	case RMNET_IOCTL_GET_QOS:
		return rmnet_ioctl_put_mode(data, RMNET_MODE_NONE);

	case RMNET_IOCTL_EXTENDED:
		return rmnet_ioctl_extended(netdev, tx, rx, data);

	default:
		return -EOPNOTSUPP;
	}
}
