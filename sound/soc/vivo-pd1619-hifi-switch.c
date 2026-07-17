// SPDX-License-Identifier: GPL-2.0
/* Vivo PD1619 analog headphone path selector. */

#include <linux/atomic.h>
#include <linux/compiler.h>
#include <linux/gpio.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_gpio.h>
#include <linux/platform_device.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "vivo-pd1619-hifi.h"

struct pd1619_hifi_board {
	struct device *dev;
	struct mutex lock;
	int mclk_gpio;
	int switch_gpio;
};

static struct pd1619_hifi_board *pd1619_hifi_board;
static atomic_t pd1619_hifi_users = ATOMIC_INIT(0);
static atomic_t pd1619_hifi_active = ATOMIC_INIT(0);
static unsigned long pd1619_hifi_mbhc_suppress_until;
static DEFINE_MUTEX(pd1619_hifi_state_lock);

#define PD1619_HIFI_MBHC_GRACE_MS 5000

bool pd1619_hifi_is_active(void)
{
	return atomic_read(&pd1619_hifi_active) > 0;
}
EXPORT_SYMBOL_GPL(pd1619_hifi_is_active);

bool pd1619_hifi_should_suppress_mbhc(void)
{
	return pd1619_hifi_is_active() ||
		time_before(jiffies,
			    ACCESS_ONCE(pd1619_hifi_mbhc_suppress_until));
}
EXPORT_SYMBOL_GPL(pd1619_hifi_should_suppress_mbhc);

static int pd1619_hifi_set_active(bool enable, struct device *dev)
{
	int ret = 0;

	mutex_lock(&pd1619_hifi_state_lock);
	if (enable == pd1619_hifi_is_active())
		goto out;

	/* The PMIC headset comparator can remain unsettled after the switch. */
	ACCESS_ONCE(pd1619_hifi_mbhc_suppress_until) =
		jiffies + msecs_to_jiffies(PD1619_HIFI_MBHC_GRACE_MS);

	/* Keep MBHC removal suppression active during the enable sequence. */
	if (enable)
		atomic_set(&pd1619_hifi_active, 1);

	ret = pd1619_es9018_set_active(enable);
	if (ret) {
		if (enable)
			atomic_set(&pd1619_hifi_active, 0);
		dev_err(dev, "failed to %s ES9018: %d\n",
			enable ? "enable" : "disable", ret);
	} else if (!enable) {
		atomic_set(&pd1619_hifi_active, 0);
	}

out:
	mutex_unlock(&pd1619_hifi_state_lock);
	return ret;
}

static int pd1619_hifi_hw_params(struct snd_pcm_substream *substream,
				 struct snd_pcm_hw_params *params,
				 struct snd_soc_dai *dai)
{
	switch (params_format(params)) {
	case SNDRV_PCM_FORMAT_S16_LE:
	case SNDRV_PCM_FORMAT_S24_LE:
		return 0;
	default:
		return -EINVAL;
	}
}

static int pd1619_hifi_startup(struct snd_pcm_substream *substream,
			       struct snd_soc_dai *dai)
{
	if (substream->stream != SNDRV_PCM_STREAM_PLAYBACK)
		return 0;

	atomic_inc(&pd1619_hifi_users);
	return 0;
}

static void pd1619_hifi_shutdown(struct snd_pcm_substream *substream,
				 struct snd_soc_dai *dai)
{
	if (substream->stream != SNDRV_PCM_STREAM_PLAYBACK ||
	    atomic_read(&pd1619_hifi_users) <= 0)
		return;

	pd1619_hifi_set_active(false, dai->dev);
	atomic_dec(&pd1619_hifi_users);
}

static int pd1619_hifi_mute_stream(struct snd_soc_dai *dai, int mute,
				   int stream)
{
	if (stream != SNDRV_PCM_STREAM_PLAYBACK ||
	    atomic_read(&pd1619_hifi_users) <= 0)
		return 0;

	return pd1619_hifi_set_active(!mute, dai->dev);
}

static const struct snd_soc_dai_ops pd1619_hifi_dai_ops = {
	.startup = pd1619_hifi_startup,
	.shutdown = pd1619_hifi_shutdown,
	.hw_params = pd1619_hifi_hw_params,
	.mute_stream = pd1619_hifi_mute_stream,
};

static struct snd_soc_dai_driver pd1619_hifi_dai = {
	.name = "VIVO-HiFi",
	.playback = {
		.stream_name = "HiFi Playback",
		.channels_min = 1,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000_192000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE |
			   SNDRV_PCM_FMTBIT_S24_LE,
	},
	.capture = {
		.stream_name = "HiFi Capture",
		.channels_min = 1,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000_192000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE |
			   SNDRV_PCM_FMTBIT_S24_LE,
	},
	.ops = &pd1619_hifi_dai_ops,
};

static struct snd_soc_codec_driver pd1619_hifi_codec;

int pd1619_hifi_board_set_mclk(bool enable)
{
	struct pd1619_hifi_board *board = pd1619_hifi_board;

	if (!board)
		return -EPROBE_DEFER;

	mutex_lock(&board->lock);
	gpio_set_value_cansleep(board->mclk_gpio, enable);
	mutex_unlock(&board->lock);
	return 0;
}
EXPORT_SYMBOL_GPL(pd1619_hifi_board_set_mclk);

int pd1619_hifi_board_select_path(bool hifi)
{
	struct pd1619_hifi_board *board = pd1619_hifi_board;

	if (!board)
		return -EPROBE_DEFER;

	mutex_lock(&board->lock);
	/* High selects the normal Cajon path; low selects the ES9018. */
	gpio_set_value_cansleep(board->switch_gpio, !hifi);
	mutex_unlock(&board->lock);
	return 0;
}
EXPORT_SYMBOL_GPL(pd1619_hifi_board_select_path);

static int pd1619_hifi_switch_probe(struct platform_device *pdev)
{
	struct pd1619_hifi_board *board;
	int ret;

	board = devm_kzalloc(&pdev->dev, sizeof(*board), GFP_KERNEL);
	if (!board)
		return -ENOMEM;

	board->dev = &pdev->dev;
	mutex_init(&board->lock);
	board->mclk_gpio = of_get_named_gpio(pdev->dev.of_node,
					     "vivo,hifi-45M-clk-gpio", 0);
	if (!gpio_is_valid(board->mclk_gpio)) {
		dev_err(&pdev->dev, "invalid Hi-Fi MCLK GPIO: %d\n",
			board->mclk_gpio);
		return board->mclk_gpio < 0 ? board->mclk_gpio : -EINVAL;
	}

	board->switch_gpio = of_get_named_gpio(pdev->dev.of_node,
					       "vivo,hifi-switch-sel-gpio", 0);
	if (!gpio_is_valid(board->switch_gpio)) {
		dev_err(&pdev->dev, "invalid Hi-Fi path switch GPIO: %d\n",
			board->switch_gpio);
		return board->switch_gpio < 0 ? board->switch_gpio : -EINVAL;
	}

	ret = devm_gpio_request_one(&pdev->dev, board->mclk_gpio,
				    GPIOF_OUT_INIT_LOW, "hifi-45m-mclk");
	if (ret) {
		dev_err(&pdev->dev, "failed to request Hi-Fi MCLK GPIO %d: %d\n",
			board->mclk_gpio, ret);
		return ret;
	}

	ret = devm_gpio_request_one(&pdev->dev, board->switch_gpio,
				    GPIOF_OUT_INIT_HIGH,
				    "hifi-switch-sel");
	if (ret) {
		dev_err(&pdev->dev,
			"failed to request Hi-Fi path switch GPIO %d: %d\n",
			board->switch_gpio, ret);
		return ret;
	}

	platform_set_drvdata(pdev, board);
	pd1619_hifi_board = board;
	dev_set_name(&pdev->dev, "vivo-codec");
	ret = snd_soc_register_codec(&pdev->dev, &pd1619_hifi_codec,
				     &pd1619_hifi_dai, 1);
	if (ret) {
		pd1619_hifi_board = NULL;
		dev_err(&pdev->dev, "failed to register Hi-Fi codec: %d\n", ret);
		return ret;
	}
	dev_info(&pdev->dev,
		 "initialized MCLK GPIO %d and path GPIO %d\n",
		 board->mclk_gpio, board->switch_gpio);
	return 0;
}

static int pd1619_hifi_switch_remove(struct platform_device *pdev)
{
	struct pd1619_hifi_board *board = platform_get_drvdata(pdev);

	snd_soc_unregister_codec(&pdev->dev);
	if (pd1619_hifi_board == board)
		pd1619_hifi_board = NULL;
	return 0;
}

static const struct of_device_id pd1619_hifi_switch_of_match[] = {
	{ .compatible = "vivo,hifi-codec-pd1619" },
	{ }
};
MODULE_DEVICE_TABLE(of, pd1619_hifi_switch_of_match);

static struct platform_driver pd1619_hifi_switch_driver = {
	.probe = pd1619_hifi_switch_probe,
	.remove = pd1619_hifi_switch_remove,
	.driver = {
		.name = "vivo-hifi-codec-pd1619",
		.owner = THIS_MODULE,
		.of_match_table = pd1619_hifi_switch_of_match,
	},
};
module_platform_driver(pd1619_hifi_switch_driver);

MODULE_DESCRIPTION("Vivo PD1619 analog headphone path selector");
MODULE_LICENSE("GPL v2");
