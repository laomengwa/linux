// SPDX-License-Identifier: GPL-2.0-only
/*
 * TI DRV8846 stepper motor controller
 *
 * The DRV8846 has no register interface: the step clock comes in on a PWM
 * input while direction, microstep mode and sleep are plain GPIOs, and the
 * motor supply sits behind a switch the driver has to close itself.
 *
 * This drives the lift of the pop-up front camera of the Xiaomi Redmi K20
 * Pro.  A full travel is one fixed PWM burst that ramps up to speed, runs at
 * speed and ramps down again; the timings below are the ones the vendor
 * kernel uses on that board.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>

#define DRV8846_DEFAULT_RAMP_UP_PERIOD_NS	625000
#define DRV8846_DEFAULT_RAMP_UP_MS		50
#define DRV8846_DEFAULT_RUN_PERIOD_NS		52083
#define DRV8846_DEFAULT_RUN_MS			720
#define DRV8846_DEFAULT_RAMP_DOWN_PERIOD_NS	625000
#define DRV8846_DEFAULT_RAMP_DOWN_MS		50
#define DRV8846_DEFAULT_MICROSTEP		2

struct drv8846 {
	struct device *dev;

	struct regulator *vdd;
	struct gpio_desc *sleep;
	struct gpio_desc *dir;
	struct gpio_desc *mode0;
	struct gpio_desc *mode1;
	struct pwm_device *pwm;

	u32 ramp_up_period_ns;
	u32 ramp_up_ms;
	u32 run_period_ns;
	u32 run_ms;
	u32 ramp_down_period_ns;
	u32 ramp_down_ms;
	u32 microstep;

	/* protects the two flags below and serialises the travels */
	struct mutex lock;
	bool extended;
	bool moving;
};

/*
 * drv8846_pwm_run - start or stop the step clock
 *
 * The motor moves as long as the step clock toggles, so "stop" is the same
 * as a waveform with no duty cycle.
 */
static int drv8846_pwm_run(struct drv8846 *drv, u64 period_ns, bool enable)
{
	struct pwm_state state;

	pwm_init_state(drv->pwm, &state);
	state.enabled = enable;
	if (enable) {
		state.period = period_ns;
		state.duty_cycle = period_ns / 2;
	}

	return pwm_apply_might_sleep(drv->pwm, &state);
}

static int drv8846_travel(struct drv8846 *drv, bool extend)
{
	int ret;

	lockdep_assert_held(&drv->lock);

	if (drv->moving)
		return -EBUSY;
	if (drv->extended == extend)
		return 0;

	drv->moving = true;

	ret = regulator_enable(drv->vdd);
	if (ret) {
		dev_err(drv->dev, "Failed to power the motor driver: %d\n", ret);
		goto out;
	}

	/*
	 * MODE0/MODE1 pick the microstep mode and DIR the travel direction;
	 * the DRV8846 latches both while it is asleep, which is why they are
	 * programmed before nSLEEP is released.
	 */
	gpiod_set_value_cansleep(drv->mode0, drv->microstep & BIT(0));
	gpiod_set_value_cansleep(drv->mode1, drv->microstep & BIT(1));
	gpiod_set_value_cansleep(drv->dir, extend ? 0 : 1);

	gpiod_set_value_cansleep(drv->sleep, 1);
	usleep_range(1000, 2000);

	ret = drv8846_pwm_run(drv, drv->ramp_up_period_ns, true);
	if (ret)
		goto power_off;
	msleep(drv->ramp_up_ms);

	ret = drv8846_pwm_run(drv, drv->run_period_ns, true);
	if (ret)
		goto power_off;
	msleep(drv->run_ms);

	ret = drv8846_pwm_run(drv, drv->ramp_down_period_ns, true);
	if (ret)
		goto power_off;
	msleep(drv->ramp_down_ms);

	drv->extended = extend;
	dev_dbg(drv->dev, "Pop-up camera %s\n", extend ? "up" : "down");

power_off:
	drv8846_pwm_run(drv, 0, false);
	gpiod_set_value_cansleep(drv->sleep, 0);
	regulator_disable(drv->vdd);
out:
	drv->moving = false;

	return ret;
}

static ssize_t up_show(struct device *dev, struct device_attribute *attr,
		       char *buf)
{
	struct drv8846 *drv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", drv->extended);
}

static ssize_t up_store(struct device *dev, struct device_attribute *attr,
			const char *buf, size_t count)
{
	struct drv8846 *drv = dev_get_drvdata(dev);
	bool extend;
	int ret;

	ret = kstrtobool(buf, &extend);
	if (ret)
		return ret;

	mutex_lock(&drv->lock);
	ret = drv8846_travel(drv, extend);
	mutex_unlock(&drv->lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(up);

static ssize_t moving_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct drv8846 *drv = dev_get_drvdata(dev);
	bool moving;

	mutex_lock(&drv->lock);
	moving = drv->moving;
	mutex_unlock(&drv->lock);

	return sysfs_emit(buf, "%d\n", moving);
}
static DEVICE_ATTR_RO(moving);

static struct attribute *drv8846_attrs[] = {
	&dev_attr_up.attr,
	&dev_attr_moving.attr,
	NULL,
};
ATTRIBUTE_GROUPS(drv8846);

static int drv8846_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct drv8846 *drv;

	drv = devm_kzalloc(dev, sizeof(*drv), GFP_KERNEL);
	if (!drv)
		return -ENOMEM;

	drv->dev = dev;
	mutex_init(&drv->lock);

	drv->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(drv->vdd))
		return dev_err_probe(dev, PTR_ERR(drv->vdd),
				     "Failed to get the motor supply\n");

	drv->sleep = devm_gpiod_get(dev, "sleep", GPIOD_OUT_LOW);
	if (IS_ERR(drv->sleep))
		return dev_err_probe(dev, PTR_ERR(drv->sleep),
				     "Failed to get the sleep GPIO\n");

	drv->dir = devm_gpiod_get(dev, "dir", GPIOD_OUT_LOW);
	if (IS_ERR(drv->dir))
		return dev_err_probe(dev, PTR_ERR(drv->dir),
				     "Failed to get the direction GPIO\n");

	drv->mode0 = devm_gpiod_get(dev, "mode0", GPIOD_OUT_LOW);
	if (IS_ERR(drv->mode0))
		return dev_err_probe(dev, PTR_ERR(drv->mode0),
				     "Failed to get the MODE0 GPIO\n");

	drv->mode1 = devm_gpiod_get(dev, "mode1", GPIOD_OUT_LOW);
	if (IS_ERR(drv->mode1))
		return dev_err_probe(dev, PTR_ERR(drv->mode1),
				     "Failed to get the MODE1 GPIO\n");

	drv->pwm = devm_pwm_get(dev, NULL);
	if (IS_ERR(drv->pwm))
		return dev_err_probe(dev, PTR_ERR(drv->pwm),
				     "Failed to get the step clock\n");

	device_property_read_u32(dev, "ti,ramp-up-period-ns",
				 &drv->ramp_up_period_ns);
	if (!drv->ramp_up_period_ns)
		drv->ramp_up_period_ns = DRV8846_DEFAULT_RAMP_UP_PERIOD_NS;

	device_property_read_u32(dev, "ti,ramp-up-duration-ms",
				 &drv->ramp_up_ms);
	if (!drv->ramp_up_ms)
		drv->ramp_up_ms = DRV8846_DEFAULT_RAMP_UP_MS;

	device_property_read_u32(dev, "ti,run-period-ns", &drv->run_period_ns);
	if (!drv->run_period_ns)
		drv->run_period_ns = DRV8846_DEFAULT_RUN_PERIOD_NS;

	device_property_read_u32(dev, "ti,run-duration-ms", &drv->run_ms);
	if (!drv->run_ms)
		drv->run_ms = DRV8846_DEFAULT_RUN_MS;

	device_property_read_u32(dev, "ti,ramp-down-period-ns",
				 &drv->ramp_down_period_ns);
	if (!drv->ramp_down_period_ns)
		drv->ramp_down_period_ns = DRV8846_DEFAULT_RAMP_DOWN_PERIOD_NS;

	device_property_read_u32(dev, "ti,ramp-down-duration-ms",
				 &drv->ramp_down_ms);
	if (!drv->ramp_down_ms)
		drv->ramp_down_ms = DRV8846_DEFAULT_RAMP_DOWN_MS;

	device_property_read_u32(dev, "ti,microstep-mode", &drv->microstep);
	if (!drv->microstep)
		drv->microstep = DRV8846_DEFAULT_MICROSTEP;

	platform_set_drvdata(pdev, drv);

	dev_dbg(dev, "Pop-up camera motor ready, microstep mode %u\n",
		drv->microstep);

	return 0;
}

static void drv8846_remove(struct platform_device *pdev)
{
	struct drv8846 *drv = platform_get_drvdata(pdev);

	mutex_lock(&drv->lock);
	drv8846_pwm_run(drv, 0, false);
	gpiod_set_value_cansleep(drv->sleep, 0);
	mutex_unlock(&drv->lock);
}

static const struct of_device_id drv8846_of_match[] = {
	{ .compatible = "ti,drv8846" },
	{ }
};
MODULE_DEVICE_TABLE(of, drv8846_of_match);

static struct platform_driver drv8846_driver = {
	.probe = drv8846_probe,
	.remove = drv8846_remove,
	.driver = {
		.name = "drv8846",
		.of_match_table = drv8846_of_match,
		.dev_groups = drv8846_groups,
	},
};
module_platform_driver(drv8846_driver);

MODULE_AUTHOR("laomengwa <laomengwa@users.noreply.github.com>");
MODULE_DESCRIPTION("TI DRV8846 stepper motor controller");
MODULE_LICENSE("GPL");
