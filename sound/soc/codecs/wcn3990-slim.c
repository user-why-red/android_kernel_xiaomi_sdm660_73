// SPDX-License-Identifier: GPL-2.0-only
/*
 * Bluetooth SCO audio of the Qualcomm WCN3990 over SLIMbus
 *
 * Copyright (c) 2026, Santhosh <santhosh.user.why.red@gmail.com>
 *
 * The port registers, port numbers and channels follow the downstream
 * btfm SLIMbus driver for this chip.
 *
 * The WCN3990 carries SCO voice to and from the ADSP on SLIMbus, the ADSP
 * being the bus manager. The chip only takes part in the bus while its
 * Bluetooth side is powered, so the streams can only run while Bluetooth
 * is on, which is the only time there is SCO audio.
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/slimbus.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#define SLIM_MANF_ID_QCOM		0x217
#define SLIM_PROD_CODE_WCN3990		0x220

/* The slave registers are value elements past the user area offset */
#define WCN3990_REG(r)			(0x800 + (r))
#define WCN3990_RX_PORT_CFG(n)		WCN3990_REG(0x40 + (n))
#define WCN3990_TX_PORT_CFG(n)		WCN3990_REG(0x50 + (n))
#define WCN3990_PORT_EN			BIT(0)
#define WCN3990_PORT_WM(n)		((n) << 1)
#define WCN3990_TX_PORT_MULTI_CHNL_0(n)	WCN3990_REG(0x100 + 4 * (n))
#define WCN3990_RX_PORT_MULTI_CHNL_0(n)	WCN3990_REG(0x180 + 4 * (n))
#define WCN3990_TX_PORT_OR_UR_CFG(n)	WCN3990_REG(0x1f0 + (n))
#define WCN3990_OVERRUN_RECOVERY	BIT(1)
#define WCN3990_UNDERRUN_RECOVERY	BIT(0)

/* Receive ports are numbered after the 16 transmit ones */
#define WCN3990_SCO_TX_PORT		0
#define WCN3990_SCO_RX_PORT		16

/*
 * Data channels of the SCO streams; the ADSP side of each stream is set
 * up on the same channel, which the machine driver passes on.
 */
#define WCN3990_SCO_RX_CH		157
#define WCN3990_SCO_TX_CH		159

enum {
	WCN3990_SCO_RX,
	WCN3990_SCO_TX,
	WCN3990_NUM_DAIS,
};

struct wcn3990_dai {
	struct slim_stream_runtime *sruntime;
	struct slim_stream_config sconfig;
	unsigned int ch;
	bool prepared;
};

struct wcn3990_slim {
	struct slim_device *sdev;
	struct slim_device *ifd;
	struct wcn3990_dai dai[WCN3990_NUM_DAIS];
};

static int wcn3990_port_enable(struct wcn3990_slim *wcn, int id, bool enable)
{
	struct slim_device *ifd = wcn->ifd;
	int ret;

	if (id == WCN3990_SCO_RX) {
		unsigned int n = WCN3990_SCO_RX_PORT - 16;

		if (!enable)
			return slim_writeb(ifd, WCN3990_RX_PORT_CFG(n), 0);

		ret = slim_writeb(ifd, WCN3990_RX_PORT_MULTI_CHNL_0(n), BIT(n));
		if (ret)
			return ret;

		return slim_writeb(ifd, WCN3990_RX_PORT_CFG(n),
				   WCN3990_PORT_EN | WCN3990_PORT_WM(0xb));
	}

	if (!enable)
		return slim_writeb(ifd, WCN3990_TX_PORT_CFG(WCN3990_SCO_TX_PORT), 0);

	ret = slim_writeb(ifd, WCN3990_TX_PORT_MULTI_CHNL_0(WCN3990_SCO_TX_PORT),
			  BIT(WCN3990_SCO_TX_PORT));
	if (ret)
		return ret;

	ret = slim_writeb(ifd, WCN3990_TX_PORT_OR_UR_CFG(WCN3990_SCO_TX_PORT),
			  WCN3990_OVERRUN_RECOVERY | WCN3990_UNDERRUN_RECOVERY);
	if (ret)
		return ret;

	return slim_writeb(ifd, WCN3990_TX_PORT_CFG(WCN3990_SCO_TX_PORT),
			   WCN3990_PORT_EN | WCN3990_PORT_WM(1));
}

static int wcn3990_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	struct wcn3990_slim *wcn = snd_soc_component_get_drvdata(dai->component);
	struct wcn3990_dai *d = &wcn->dai[dai->id];
	struct slim_stream_config *cfg = &d->sconfig;
	int ret;

	/* The ADSP gives both devices their addresses once they are present */
	ret = slim_get_logical_addr(wcn->sdev);
	if (!ret)
		ret = slim_get_logical_addr(wcn->ifd);
	if (ret) {
		dev_err(dai->dev, "not on the bus, is Bluetooth on? %d\n", ret);
		return -ENODEV;
	}

	if (d->prepared) {
		slim_stream_unprepare(d->sruntime);
		d->prepared = false;
	}

	ret = wcn3990_port_enable(wcn, dai->id, true);
	if (ret) {
		dev_err(dai->dev, "failed to set up the port: %d\n", ret);
		return ret;
	}

	cfg->rate = params_rate(params);
	cfg->bps = params_width(params);
	cfg->ch_count = 1;
	cfg->chs = &d->ch;
	cfg->direction = substream->stream;
	cfg->port_mask = BIT(dai->id == WCN3990_SCO_RX ? WCN3990_SCO_RX_PORT :
						    WCN3990_SCO_TX_PORT);

	ret = slim_stream_prepare(d->sruntime, cfg);
	if (ret) {
		dev_err(dai->dev, "failed to prepare the stream: %d\n", ret);
		wcn3990_port_enable(wcn, dai->id, false);
		return ret;
	}
	d->prepared = true;

	return 0;
}

static int wcn3990_hw_free(struct snd_pcm_substream *substream,
			   struct snd_soc_dai *dai)
{
	struct wcn3990_slim *wcn = snd_soc_component_get_drvdata(dai->component);
	struct wcn3990_dai *d = &wcn->dai[dai->id];

	if (!d->prepared)
		return 0;

	slim_stream_unprepare(d->sruntime);
	d->prepared = false;

	return wcn3990_port_enable(wcn, dai->id, false);
}

static int wcn3990_trigger(struct snd_pcm_substream *substream, int cmd,
			   struct snd_soc_dai *dai)
{
	struct wcn3990_slim *wcn = snd_soc_component_get_drvdata(dai->component);
	struct wcn3990_dai *d = &wcn->dai[dai->id];

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		return slim_stream_enable(d->sruntime);
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		return slim_stream_disable(d->sruntime);
	default:
		return 0;
	}
}

static int wcn3990_get_channel_map(const struct snd_soc_dai *dai,
				   unsigned int *tx_num, unsigned int *tx_slot,
				   unsigned int *rx_num, unsigned int *rx_slot)
{
	struct wcn3990_slim *wcn = snd_soc_component_get_drvdata(dai->component);

	switch (dai->id) {
	case WCN3990_SCO_RX:
		if (!rx_num || !rx_slot)
			return -EINVAL;
		rx_slot[0] = wcn->dai[dai->id].ch;
		*rx_num = 1;
		break;
	case WCN3990_SCO_TX:
		if (!tx_num || !tx_slot)
			return -EINVAL;
		tx_slot[0] = wcn->dai[dai->id].ch;
		*tx_num = 1;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const struct snd_soc_dai_ops wcn3990_dai_ops = {
	.hw_params = wcn3990_hw_params,
	.hw_free = wcn3990_hw_free,
	.trigger = wcn3990_trigger,
	.get_channel_map = wcn3990_get_channel_map,
};

static struct snd_soc_dai_driver wcn3990_dais[] = {
	[WCN3990_SCO_RX] = {
		.name = "wcn3990-sco-rx",
		.id = WCN3990_SCO_RX,
		.playback = {
			.stream_name = "SCO Playback",
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.channels_min = 1,
			.channels_max = 1,
		},
		.ops = &wcn3990_dai_ops,
	},
	[WCN3990_SCO_TX] = {
		.name = "wcn3990-sco-tx",
		.id = WCN3990_SCO_TX,
		.capture = {
			.stream_name = "SCO Capture",
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.channels_min = 1,
			.channels_max = 1,
		},
		.ops = &wcn3990_dai_ops,
	},
};

static const struct snd_soc_component_driver wcn3990_component = {
	.name = "wcn3990-slim",
	.endianness = 1,
};

static void wcn3990_put_ifd(void *data)
{
	put_device(data);
}

static void wcn3990_free_stream(void *data)
{
	slim_stream_free(data);
}

static int wcn3990_slim_probe(struct slim_device *sdev)
{
	struct device *dev = &sdev->dev;
	struct device_node *ifd_np;
	struct wcn3990_slim *wcn;
	int i, ret;

	wcn = devm_kzalloc(dev, sizeof(*wcn), GFP_KERNEL);
	if (!wcn)
		return -ENOMEM;

	wcn->sdev = sdev;

	ifd_np = of_parse_phandle(dev->of_node, "slim-ifc-dev", 0);
	if (!ifd_np)
		return dev_err_probe(dev, -EINVAL, "no interface device\n");

	wcn->ifd = of_slim_get_device(sdev->ctrl, ifd_np);
	of_node_put(ifd_np);
	if (!wcn->ifd)
		return dev_err_probe(dev, -EINVAL, "interface device not found\n");

	ret = devm_add_action_or_reset(dev, wcn3990_put_ifd, &wcn->ifd->dev);
	if (ret)
		return ret;

	wcn->dai[WCN3990_SCO_RX].ch = WCN3990_SCO_RX_CH;
	wcn->dai[WCN3990_SCO_TX].ch = WCN3990_SCO_TX_CH;
	for (i = 0; i < WCN3990_NUM_DAIS; i++) {
		struct slim_stream_runtime *rt;

		rt = slim_stream_allocate(sdev, wcn3990_dais[i].name);
		if (IS_ERR(rt))
			return PTR_ERR(rt);

		ret = devm_add_action_or_reset(dev, wcn3990_free_stream, rt);
		if (ret)
			return ret;

		wcn->dai[i].sruntime = rt;
	}

	dev_set_drvdata(dev, wcn);

	return devm_snd_soc_register_component(dev, &wcn3990_component,
					       wcn3990_dais,
					       ARRAY_SIZE(wcn3990_dais));
}

static const struct slim_device_id wcn3990_slim_id[] = {
	{ SLIM_MANF_ID_QCOM, SLIM_PROD_CODE_WCN3990, 1, 0 },
	{}
};
MODULE_DEVICE_TABLE(slim, wcn3990_slim_id);

static struct slim_driver wcn3990_slim_driver = {
	.driver = {
		.name = "wcn3990-slim",
	},
	.probe = wcn3990_slim_probe,
	.id_table = wcn3990_slim_id,
	/* The chip is only on the bus while Bluetooth is on */
	.laddr_on_use = true,
};
module_slim_driver(wcn3990_slim_driver);

MODULE_DESCRIPTION("Qualcomm WCN3990 SLIMbus SCO audio driver");
MODULE_LICENSE("GPL");
