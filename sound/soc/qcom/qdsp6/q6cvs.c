// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/module.h>
#include <linux/of.h>
#include <linux/soc/qcom/apr.h>
#include "q6cvs.h"
#include "q6voice-common.h"

#define VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION	0x00011140

struct vss_istream_cmd_create_passive_control_session_cmd {
	struct apr_hdr hdr;
	char name[20];
} __packed;

#define VSS_IRECORD_CMD_START				0x000112BE
#define VSS_IRECORD_CMD_STOP				0x00011237

/* Record to the default AFE pseudo ports: 0x8003 for Rx, 0x8004 for Tx */
#define VSS_IRECORD_PORT_ID_DEFAULT			0x0000FFFF
#define VSS_IRECORD_TAP_POINT_NONE			0x00010F78
#define VSS_IRECORD_TAP_POINT_STREAM_END		0x00010F79

struct vss_irecord_cmd_start_cmd {
	struct apr_hdr hdr;
	u32 rx_tap_point;
	u32 tx_tap_point;
	u16 port_id;
	/* Ignored with the default port */
	u32 mode;
} __packed;

struct q6voice_session *q6cvs_session_create(enum q6voice_path_type path)
{
	struct vss_istream_cmd_create_passive_control_session_cmd cmd = {};
	const char *session_name;

	session_name = q6voice_session_name(path);
	if (!session_name)
		return ERR_PTR(-EINVAL);

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION;
	strscpy(cmd.name, session_name, sizeof(cmd.name));

	return q6voice_session_create(Q6VOICE_SERVICE_CVS, path, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_session_create);

int q6cvs_start_record(struct q6voice_session *cvs,
		       enum q6cvs_record_mode mode)
{
	struct vss_irecord_cmd_start_cmd cmd = {};
	bool tx = mode == Q6CVS_RECORD_UPLINK || mode == Q6CVS_RECORD_BOTH;
	bool rx = mode == Q6CVS_RECORD_DOWNLINK || mode == Q6CVS_RECORD_BOTH;

	if (!tx && !rx)
		return -EINVAL;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IRECORD_CMD_START;
	cmd.rx_tap_point = rx ? VSS_IRECORD_TAP_POINT_STREAM_END :
				VSS_IRECORD_TAP_POINT_NONE;
	cmd.tx_tap_point = tx ? VSS_IRECORD_TAP_POINT_STREAM_END :
				VSS_IRECORD_TAP_POINT_NONE;
	cmd.port_id = VSS_IRECORD_PORT_ID_DEFAULT;

	return q6voice_common_send(cvs, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_start_record);

int q6cvs_stop_record(struct q6voice_session *cvs)
{
	struct apr_pkt cmd;

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = VSS_IRECORD_CMD_STOP;

	return q6voice_common_send(cvs, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_stop_record);

static int q6cvs_probe(struct apr_device *adev)
{
	return q6voice_common_probe(adev, Q6VOICE_SERVICE_CVS);
}

static const struct of_device_id q6cvs_device_id[]  = {
	{ .compatible = "qcom,q6cvs" },
	{},
};
MODULE_DEVICE_TABLE(of, q6cvs_device_id);

static struct apr_driver qcom_q6cvs_driver = {
	.probe = q6cvs_probe,
	.remove = q6voice_common_remove,
	.callback = q6voice_common_callback,
	.driver = {
		.name = "qcom-q6cvs",
		.of_match_table = of_match_ptr(q6cvs_device_id),
	},
};

module_apr_driver(qcom_q6cvs_driver);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6 Core Voice Stream");
MODULE_LICENSE("GPL v2");
