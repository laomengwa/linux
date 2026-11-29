// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm PM8150B haptics driver
 *
 * The PM8150B contains an H-bridge with a DAC that drives a vibration
 * actuator.  The DAC plays a waveform clocked by the play-rate generator;
 * this driver only uses the direct-play mode, where the waveform is a
 * constant level and the output amplitude selects the vibration strength.
 * That is what an ERM actuator needs and what the force-feedback rumble
 * interface provides.
 *
 * Copyright (c) 2026 GengWei1997 <gw19970326@gmail.com>
 */

#include <linux/delay.h>
#include <linux/input.h>
#include <linux/math.h>
#include <linux/math.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

/* Peripheral type register, used to check we probed the right block. */
#define HAP_TYPE			0x15
#define HAP_REG_TYPE			0x04

#define HAP_EN_CTL1			0x46
#define HAP_EN				BIT(7)

#define HAP_EN_CTL2			0x48
#define HAP_AUTO_STANDBY_EN		BIT(1)
#define HAP_BRAKE_EN			BIT(0)

#define HAP_EN_CTL2			0x48
#define HAP_AUTO_STANDBY_EN		BIT(1)
#define HAP_BRAKE_EN			BIT(0)

#define HAP_EN_CTL3			0x4a
#define HAP_HBRIDGE_EN			BIT(7)
#define HAP_PWM_SIGNAL_EN		BIT(6)
#define HAP_ILIM_EN			BIT(5)
#define HAP_ILIM_CC_EN			BIT(4)
#define HAP_AUTO_RES_RBIAS_EN		BIT(3)
#define HAP_DAC_EN			BIT(2)
#define HAP_PWM_CTL_EN			BIT(0)

#define HAP_AUTO_RES_CTRL		0x4b
#define HAP_AUTO_RES_EN			BIT(7)

#define HAP_ZX_CFG			0x5a
#define HAP_ZX_DET_DEB_MASK		GENMASK(2, 0)
#define HAP_ZX_DET_DEB_80US		3

#define HAP_ZX_CFG			0x5a
#define HAP_ZX_DET_DEB_MASK		GENMASK(2, 0)
#define HAP_ZX_DET_DEB_80US		3

#define HAP_CFG1			0x4c
#define HAP_ACT_ERM			1

#define HAP_SEL				0x4e
#define HAP_WF_SOURCE_MASK		GENMASK(5, 4)
#define HAP_WF_SOURCE_SHIFT		4
#define HAP_WF_TRIGGER			BIT(0)
#define HAP_WF_SOURCE_VMAX		0
#define HAP_WF_SOURCE_BUFFER		1

/* A waveform buffer holds eight samples of amplitude, sign and overlap. */
#define HAP_WF_S1			0x60
#define HAP_WF_SAMPLES			8
#define HAP_WF_AMP_SHIFT		1

#define HAP_WF_REPEAT			0x5e
#define HAP_WF_REPEAT_MASK		GENMASK(6, 4)
#define HAP_WF_REPEAT_SHIFT		4
#define HAP_WF_S_REPEAT_MASK		GENMASK(1, 0)

/*
 * The sample, sample repeat and repeat counters multiply, so the largest
 * values hold one level for eight samples * 8 * 128 * the play rate, which
 * is about a minute: long enough that playing a constant level never has to
 * be reloaded from an interrupt.
 */
#define HAP_WF_REPEAT_N			7
#define HAP_WF_S_REPEAT_N		3
#define HAP_WF_SOURCE_BUFFER		1

/* A waveform buffer holds eight samples of amplitude, sign and overlap. */
#define HAP_WF_S1			0x60
#define HAP_WF_SAMPLES			8
#define HAP_WF_AMP_SHIFT		1

#define HAP_WF_REPEAT			0x5e
#define HAP_WF_REPEAT_MASK		GENMASK(6, 4)
#define HAP_WF_REPEAT_SHIFT		4
#define HAP_WF_S_REPEAT_MASK		GENMASK(1, 0)

/*
 * The sample, sample repeat and repeat counters multiply, so the largest
 * values hold one level for eight samples * 8 * 128 * the play rate, which
 * is about a minute: long enough that playing a constant level never has to
 * be reloaded from an interrupt.
 */
#define HAP_WF_REPEAT_N			7
#define HAP_WF_S_REPEAT_N		3

#define HAP_VMAX_CFG			0x51
#define HAP_VMAX_MV_MASK		GENMASK(5, 1)
#define HAP_VMAX_MV_SHIFT		1
#define HAP_VMAX_MV_LSB			116
#define HAP_VMAX_MV_MAX			(31 * HAP_VMAX_MV_LSB)
#define HAP_VMAX_MV_DEFAULT		3000

#define HAP_ILIM_CFG			0x52
#define HAP_ILIM_1000MA			BIT(1)

#define HAP_RATE_CFG1			0x54
#define HAP_RATE_CFG2			0x55
#define HAP_RATE_US_LSB			5
#define HAP_RATE_US_DEFAULT		5715
#define HAP_RATE_US_MAX			20475

#define HAP_SC_CLR			0x59
#define HAP_SC_CLR_BIT			BIT(0)

#define HAP_STATUS1			0x0a
#define HAP_BUSY_BIT			BIT(1)
#define HAP_SC_DET_BIT			BIT(3)

#define HAP_SC_CLR			0x59
#define HAP_SC_CLR_BIT			BIT(0)

#define HAP_STATUS1			0x0a
#define HAP_BUSY_BIT			BIT(1)
#define HAP_SC_DET_BIT			BIT(3)

#define HAP_PLAY			0x70
#define HAP_PLAY_BIT			BIT(7)

/* force-feedback reports the magnitude as a 16-bit fraction */
#define HAP_MAGNITUDE_MAX		0xffff

struct qcom_hap {
	struct device *dev;
	struct regmap *regmap;
	struct work_struct work;

	unsigned int base;
	unsigned int vmax_mv;
	unsigned int vmin_mv;
	unsigned int vmin_mv;
	unsigned int play_rate_us;

	/* Direct drive for bring-up through the level_mv attribute. */
	unsigned int force_mv;
	unsigned int level_steps;

	/* Direct drive for bring-up through the level_mv attribute. */
	unsigned int force_mv;
	unsigned int level_steps;

	u16 magnitude;
	bool use_buffer;
	bool playing;
	bool suspended;
};

/*
 * An ERM has a break-away voltage below which the rotor does not turn at
 * all, and above it the force follows the square of the drive voltage.
 * Mapping the interface magnitude onto [vmin, vmax] with a square root
 * keeps the whole range usable; a plain linear map puts everything below
 * roughly half of the range inside the dead zone, where the actuator is
 * silent however long the effect lasts.
 */
static unsigned long qcom_hap_mv(struct qcom_hap *hap, u16 magnitude)
/*
 * An ERM has a break-away voltage below which the rotor does not turn at
 * all, and above it the force follows the square of the drive voltage.
 * Mapping the interface magnitude onto [vmin, vmax] with a square root
 * keeps the whole range usable; a plain linear map puts everything below
 * roughly half of the range inside the dead zone, where the actuator is
 * silent however long the effect lasts.
 */
static unsigned long qcom_hap_mv(struct qcom_hap *hap, u16 magnitude)
{
	unsigned long frac = int_sqrt((unsigned long)magnitude *
				      HAP_MAGNITUDE_MAX);
	unsigned long span = hap->vmax_mv - hap->vmin_mv;

	return hap->vmin_mv + span * frac / HAP_MAGNITUDE_MAX;
}

static int qcom_hap_fill_buffer(struct qcom_hap *hap, unsigned int steps)
{
	u8 pattern[HAP_WF_SAMPLES];
	int ret, i;

	for (i = 0; i < HAP_WF_SAMPLES; i++)
		pattern[i] = steps << HAP_WF_AMP_SHIFT;

	ret = regmap_bulk_write(hap->regmap, hap->base + HAP_WF_S1,
				pattern, sizeof(pattern));
	if (ret)
		return ret;

	return regmap_write(hap->regmap, hap->base + HAP_WF_REPEAT,
			    (HAP_WF_REPEAT_N << HAP_WF_REPEAT_SHIFT) |
			    HAP_WF_S_REPEAT_N);
}

static int qcom_hap_apply_level(struct qcom_hap *hap, unsigned long mv)
{
	unsigned long steps = DIV_ROUND_CLOSEST(mv, HAP_VMAX_MV_LSB);

	if (mv && !steps)
		steps = 1;

	steps = min(steps, (unsigned long)(HAP_VMAX_MV_MASK >>
					   HAP_VMAX_MV_SHIFT));

	/*
	 * memless re-delivers an unchanged level on every timer tick; leave
	 * the hardware alone then, otherwise the buffer source restarts its
	 * pattern each time and the actuator stutters.
	 */
	if (hap->playing && steps == hap->level_steps)
		return 0;

	hap->level_steps = steps;

	if (hap->use_buffer)
		return qcom_hap_fill_buffer(hap, steps);

	return regmap_update_bits(hap->regmap, hap->base + HAP_VMAX_CFG,
				  HAP_VMAX_MV_MASK,
				  steps << HAP_VMAX_MV_SHIFT);
}

static int qcom_hap_select_source(struct qcom_hap *hap)
{
	unsigned int src = hap->use_buffer ? HAP_WF_SOURCE_BUFFER
					   : HAP_WF_SOURCE_VMAX;

	return regmap_update_bits(hap->regmap, hap->base + HAP_SEL,
				  HAP_WF_SOURCE_MASK,
				  src << HAP_WF_SOURCE_SHIFT);
}

static int qcom_hap_play(struct qcom_hap *hap, bool play)
{
	return regmap_update_bits(hap->regmap, hap->base + HAP_PLAY,
				  HAP_PLAY_BIT, play ? HAP_PLAY_BIT : 0);
}

static int qcom_hap_module_enable(struct qcom_hap *hap, bool enable)
{
	return regmap_update_bits(hap->regmap, hap->base + HAP_EN_CTL1,
				  HAP_EN, enable ? HAP_EN : 0);
}

/*
 * The play generator reports BUSY while it drives the actuator.  If it is
 * clear right after a start, the H-bridge refused to run, which is what a
 * latched short circuit or a missing supply looks like from here.
 */
static void qcom_hap_report_status(struct qcom_hap *hap)
{
	unsigned int status = 0, ctl2 = 0;

	if (regmap_read(hap->regmap, hap->base + HAP_STATUS1, &status))
		return;

	regmap_read(hap->regmap, hap->base + HAP_EN_CTL2, &ctl2);

	dev_info_ratelimited(hap->dev, "status 0x%02x%s%s, ctl2 0x%02x%s\n",
			     status,
			     status & HAP_BUSY_BIT ? " busy" : " idle",
			     status & HAP_SC_DET_BIT ? " short-circuit" : "",
			     ctl2, ctl2 & HAP_BRAKE_EN ? " braking" : "");
}

static void qcom_hap_stop(struct qcom_hap *hap)
{
	qcom_hap_play(hap, false);

	/* Let the sample being generated finish so that stopping is silent. */
	usleep_range(hap->play_rate_us, hap->play_rate_us + 1000);
	qcom_hap_module_enable(hap, false);
	hap->playing = false;
}

static void qcom_hap_work(struct work_struct *work)
{
	struct qcom_hap *hap = container_of(work, struct qcom_hap, work);
	unsigned long mv;
	int ret;

	mv = hap->force_mv;
	if (!mv && hap->magnitude)
		mv = qcom_hap_mv(hap, hap->magnitude);

	if (hap->suspended || !mv) {
		if (hap->playing)
			qcom_hap_stop(hap);

		return;
	}

	ret = qcom_hap_apply_level(hap, mv);
	if (ret)
		goto err;

	if (!hap->playing) {
		ret = qcom_hap_module_enable(hap, true);
		if (ret)
			goto err;

		ret = qcom_hap_select_source(hap);
		if (ret)
			goto err_disable;

		ret = qcom_hap_play(hap, true);
		if (ret)
			goto err_disable;

		hap->playing = true;
		qcom_hap_report_status(hap);
	}

	return;

err_disable:
	qcom_hap_module_enable(hap, false);
err:
	dev_err(hap->dev, "failed to start vibration: %d\n", ret);
	hap->magnitude = 0;
	hap->force_mv = 0;
	hap->force_mv = 0;
}

/*
 * Force-feedback reports the strength in a member that depends on the
 * effect type, and memless emulates periodic effects on top of a rumble
 * device, so all of them end up here.  Reading u.rumble off a periodic
 * effect aliases the waveform field instead of a magnitude, which is what
 * made fftest look broken: it plays a sine by default, and a sine carries
 * 0x5a (the waveform id) where the magnitude would be.
 */
/*
 * Force-feedback reports the strength in a member that depends on the
 * effect type, and memless emulates periodic effects on top of a rumble
 * device, so all of them end up here.  Reading u.rumble off a periodic
 * effect aliases the waveform field instead of a magnitude, which is what
 * made fftest look broken: it plays a sine by default, and a sine carries
 * 0x5a (the waveform id) where the magnitude would be.
 */
static int qcom_hap_play_effect(struct input_dev *input, void *data,
				struct ff_effect *effect)
{
	struct qcom_hap *hap = input_get_drvdata(input);
	unsigned int magnitude;

	/*
	 * What arrives here is not the effect userspace uploaded but the one
	 * input_ff_create_memless() combined for playback: rumble, and the
	 * periodic effects it emulates on top of rumble, carry their strength
	 * in the rumble fields whatever effect->type says, and a constant
	 * force arrives as the two signed components of its direction.
	 * Reading u.periodic.magnitude gets the untouched part of the union,
	 * which read as zero and made every periodic effect play silently.
	 */
	switch (effect->type) {
	case FF_RUMBLE:
		magnitude = max(effect->u.rumble.strong_magnitude,
				effect->u.rumble.weak_magnitude);
		break;
	case FF_PERIODIC:
		magnitude = max(effect->u.rumble.strong_magnitude,
				effect->u.rumble.weak_magnitude);
		break;
	case FF_CONSTANT:
		/* Each component is a signed 7-bit fraction of the force. */
		magnitude = max(abs((int)effect->u.ramp.start_level),
				abs((int)effect->u.ramp.end_level));
		magnitude = min(magnitude * 512, (unsigned int)HAP_MAGNITUDE_MAX);
		break;
	default:
		return -EINVAL;
	}

	/*
	 * Ratelimited so a game rumbling hard does not flood the log, but
	 * frequent enough to see what arrives while bringing the actuator
	 * up.
	 */
	dev_info_ratelimited(hap->dev, "effect type %u magnitude %u, %lu mV\n",
			     effect->type, magnitude,
			     magnitude ? qcom_hap_mv(hap, magnitude) : 0UL);

	hap->force_mv = 0;
	hap->magnitude = magnitude;
	schedule_work(&hap->work);

	return 0;
}

static void qcom_hap_close(struct input_dev *input)
{
	struct qcom_hap *hap = input_get_drvdata(input);

	hap->magnitude = 0;
	hap->force_mv = 0;
	cancel_work_sync(&hap->work);

	if (hap->playing)
		qcom_hap_stop(hap);
}

/*
 * Bring-up control: drive the actuator at a fixed level for as long as the
 * value is not zero.  It makes the usable voltage range measurable in a
 * single boot instead of one kernel build per guess.
 */
static ssize_t level_mv_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct qcom_hap *hap = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", hap->force_mv);
}

static ssize_t level_mv_store(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct qcom_hap *hap = dev_get_drvdata(dev);
	unsigned int mv;
	int ret;

	ret = kstrtouint(buf, 0, &mv);
	if (ret)
		return ret;

	if (mv > hap->vmax_mv)
		return -EINVAL;

	hap->force_mv = mv;
	hap->magnitude = 0;
	schedule_work(&hap->work);

	return count;
}
static DEVICE_ATTR_RW(level_mv);

static ssize_t source_show(struct device *dev,
			   struct device_attribute *attr, char *buf)
{
	struct qcom_hap *hap = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n",
			  hap->use_buffer ? "buffer" : "vmax");
}

/*
 * Selecting the waveform source at run time keeps the two ways of driving
 * the actuator comparable without rebuilding: VMAX plays the level from the
 * amplitude register directly, the buffer plays it as a waveform sample.
 */
static ssize_t source_store(struct device *dev,
			    struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct qcom_hap *hap = dev_get_drvdata(dev);
	bool buffer;

	if (sysfs_streq(buf, "buffer"))
		buffer = true;
	else if (sysfs_streq(buf, "vmax"))
		buffer = false;
	else
		return -EINVAL;

	cancel_work_sync(&hap->work);
	if (hap->playing)
		qcom_hap_stop(hap);

	hap->use_buffer = buffer;
	schedule_work(&hap->work);

	return count;
}
static DEVICE_ATTR_RW(source);

static struct attribute *qcom_hap_attrs[] = {
	&dev_attr_level_mv.attr,
	&dev_attr_source.attr,
	NULL,
};
ATTRIBUTE_GROUPS(qcom_hap);

static int qcom_hap_hw_init(struct qcom_hap *hap)
{
	unsigned int rate = hap->play_rate_us / HAP_RATE_US_LSB;
	int ret;

	/* Never inherit a playback left running by the boot chain. */
	ret = qcom_hap_play(hap, false);
	if (ret)
		return ret;

	/* ERM actuator, 1 A current limit and the analogue blocks powered. */
	ret = regmap_write(hap->regmap, hap->base + HAP_CFG1, HAP_ACT_ERM);
	if (ret)
		return ret;

	/*
	 * The block can come up with the brake engaged, which shorts the
	 * actuator: the play generator then reports BUSY while the rotor
	 * never turns.  Braking is only wanted as an aid to stopping after a
	 * pattern, and automatic standby can park the H-bridge in the middle
	 * of playback, so both are cleared here.
	 */
	ret = regmap_update_bits(hap->regmap, hap->base + HAP_EN_CTL2,
				 HAP_BRAKE_EN | HAP_AUTO_STANDBY_EN, 0);
	if (ret)
		return ret;

	ret = regmap_write(hap->regmap, hap->base + HAP_ILIM_CFG,
			   HAP_ILIM_1000MA);
	if (ret)
		return ret;

	ret = regmap_write(hap->regmap, hap->base + HAP_EN_CTL3,
			   HAP_HBRIDGE_EN | HAP_PWM_SIGNAL_EN | HAP_ILIM_EN |
			   HAP_ILIM_CC_EN | HAP_AUTO_RES_RBIAS_EN |
			   HAP_DAC_EN | HAP_PWM_CTL_EN);
	if (ret)
		return ret;

	/* Zero-cross detection debounce, as the vendor programmes it. */
	ret = regmap_update_bits(hap->regmap, hap->base + HAP_ZX_CFG,
				 HAP_ZX_DET_DEB_MASK, HAP_ZX_DET_DEB_80US);
	if (ret)
		return ret;

	/* An ERM has no resonance to track. */
	ret = regmap_update_bits(hap->regmap, hap->base + HAP_AUTO_RES_CTRL,
				 HAP_AUTO_RES_EN, 0);
	if (ret)
		return ret;

	ret = regmap_write(hap->regmap, hap->base + HAP_RATE_CFG1,
			   rate & 0xff);
	if (ret)
		return ret;

	ret = regmap_write(hap->regmap, hap->base + HAP_RATE_CFG2,
			   (rate >> 8) & 0xf);
	if (ret)
		return ret;

	/*
	 * A short circuit latched before the module came under our control
	 * keeps the H-bridge disabled until it is cleared.
	 */
	return regmap_update_bits(hap->regmap, hap->base + HAP_SC_CLR,
				  HAP_SC_CLR_BIT, HAP_SC_CLR_BIT);
}

static int qcom_hap_parse_dt(struct qcom_hap *hap)
{
	struct device_node *node = hap->dev->of_node;
	u32 val;
	int ret;

	if (!node)
		return dev_err_probe(hap->dev, -EINVAL, "no device tree node\n");

	ret = of_property_read_u32(node, "reg", &hap->base);
	if (ret)
		return dev_err_probe(hap->dev, ret, "missing register base\n");

	hap->vmax_mv = HAP_VMAX_MV_DEFAULT;
	if (!of_property_read_u32(node, "qcom,vmax-microvolt", &val))
		hap->vmax_mv = min(val / 1000, (u32)HAP_VMAX_MV_MAX);

	hap->vmin_mv = hap->vmax_mv / 2;
	if (!of_property_read_u32(node, "qcom,vmin-microvolt", &val))
		hap->vmin_mv = min(val / 1000, hap->vmax_mv);

	hap->play_rate_us = HAP_RATE_US_DEFAULT;
	if (!of_property_read_u32(node, "qcom,play-rate-us", &val))
		hap->play_rate_us = clamp_val(val, HAP_RATE_US_LSB,
					      HAP_RATE_US_MAX);

	return 0;
}

static int qcom_hap_probe(struct platform_device *pdev)
{
	struct qcom_hap *hap;
	struct input_dev *input;
	unsigned int type;
	int ret;

	hap = devm_kzalloc(&pdev->dev, sizeof(*hap), GFP_KERNEL);
	if (!hap)
		return -ENOMEM;

	hap->dev = &pdev->dev;
	hap->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!hap->regmap)
		return dev_err_probe(&pdev->dev, -ENODEV, "no parent regmap\n");

	ret = qcom_hap_parse_dt(hap);
	if (ret)
		return ret;

	/* The module type register tells us the haptics block is really there. */
	ret = regmap_read(hap->regmap, hap->base + HAP_REG_TYPE, &type);
	if (ret)
		return ret;

	if (type != HAP_TYPE)
		return dev_err_probe(&pdev->dev, -ENODEV,
				     "unexpected peripheral type 0x%02x\n", type);

	ret = qcom_hap_hw_init(hap);
	if (ret)
		return ret;

	input = devm_input_allocate_device(&pdev->dev);
	if (!input)
		return -ENOMEM;

	INIT_WORK(&hap->work, qcom_hap_work);

	input->name = "qcom-pm8150b-haptics";
	input->id.bustype = BUS_HOST;
	input->dev.parent = &pdev->dev;
	input->close = qcom_hap_close;

	input_set_drvdata(input, hap);
	input_set_capability(input, EV_FF, FF_RUMBLE);
	input_set_capability(input, EV_FF, FF_CONSTANT);

	ret = input_ff_create_memless(input, NULL, qcom_hap_play_effect);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "failed to create force feedback\n");

	ret = input_register_device(input);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "failed to register input device\n");

	platform_set_drvdata(pdev, hap);

	return 0;
}

static int qcom_hap_suspend(struct device *dev)
{
	struct qcom_hap *hap = dev_get_drvdata(dev);

	hap->suspended = true;
	cancel_work_sync(&hap->work);
	if (hap->playing)
		qcom_hap_stop(hap);

	return 0;
}

static int qcom_hap_resume(struct device *dev)
{
	struct qcom_hap *hap = dev_get_drvdata(dev);

	hap->suspended = false;
	if (hap->magnitude)
		schedule_work(&hap->work);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(qcom_hap_pm_ops, qcom_hap_suspend,
				qcom_hap_resume);

static const struct of_device_id qcom_hap_of_match[] = {
	{ .compatible = "qcom,pm8150b-haptics" },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_hap_of_match);

static struct platform_driver qcom_hap_driver = {
	.probe = qcom_hap_probe,
	.driver = {
		.name = "qcom-pm8150b-haptics",
		.pm = pm_sleep_ptr(&qcom_hap_pm_ops),
		.of_match_table = qcom_hap_of_match,
		.dev_groups = qcom_hap_groups,
	},
};
module_platform_driver(qcom_hap_driver);

MODULE_DESCRIPTION("Qualcomm PM8150B haptics driver");
MODULE_AUTHOR("GengWei1997 <gw19970326@gmail.com>");
MODULE_LICENSE("GPL");
