// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm SSC sensor control interface
 */

#include <clocksource/arm_arch_timer.h>
#include <linux/compat.h>
#include <linux/fs.h>
#include <linux/math64.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/remoteproc.h>
#include <linux/uaccess.h>
#include <uapi/linux/msm_dsps.h>

struct qcom_ssc_sensors {
	struct rproc *rproc;
	struct miscdevice miscdev;
	/* Serializes SLPI boot, stop, and restart operations. */
	struct mutex lock;
	bool booted;
};

#define QTICK_DIV_FACTOR	0x249F

#ifdef CONFIG_COMPAT
#define DSPS_IOCTL_READ_SLOW_TIMER32 _IOR(DSPS_IOCTL_MAGIC, 3, compat_uint_t)
#endif

static int qcom_ssc_read_slow_timer(u32 *ticks)
{
	u64 val = arch_timer_read_counter();

	/* Preserve the Android ABI's conversion from a 19.2 MHz QTimer. */
	val <<= 4;
	do_div(val, QTICK_DIV_FACTOR);
	*ticks = (u32)val;

	return 0;
}

static long qcom_ssc_ioctl_common(unsigned int cmd, void __user *argp)
{
	u32 ticks;
	int ret;

	switch (cmd) {
	case DSPS_IOCTL_READ_SLOW_TIMER:
#ifdef CONFIG_COMPAT
	case DSPS_IOCTL_READ_SLOW_TIMER32:
#endif
		ret = qcom_ssc_read_slow_timer(&ticks);
		if (ret)
			return ret;

		return put_user(ticks, (u32 __user *)argp);
	default:
		return -EINVAL;
	}
}

static long qcom_ssc_ioctl(struct file *file, unsigned int cmd,
			   unsigned long arg)
{
	return qcom_ssc_ioctl_common(cmd, (void __user *)arg);
}

#ifdef CONFIG_COMPAT
static long qcom_ssc_compat_ioctl(struct file *file, unsigned int cmd,
				  unsigned long arg)
{
	return qcom_ssc_ioctl_common(cmd, compat_ptr(arg));
}
#endif

static const struct file_operations qcom_ssc_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = qcom_ssc_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = qcom_ssc_compat_ioctl,
#endif
};

static ssize_t boot_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct qcom_ssc_sensors *ssc = dev_get_drvdata(dev);
	unsigned int value;
	int ret;

	ret = kstrtouint(buf, 10, &value);
	if (ret)
		return ret;
	if (value > 1)
		return -EINVAL;

	mutex_lock(&ssc->lock);
	if (value && !ssc->booted) {
		ret = rproc_boot(ssc->rproc);
		if (!ret)
			ssc->booted = true;
	} else if (!value && ssc->booted) {
		ret = rproc_shutdown(ssc->rproc);
		if (!ret)
			ssc->booted = false;
	} else {
		ret = 0;
	}
	mutex_unlock(&ssc->lock);

	if (ret) {
		dev_err(dev, "failed to %s SLPI: %d\n",
			value ? "boot" : "stop", ret);
		return ret;
	}

	return count;
}
static DEVICE_ATTR_WO(boot);

static ssize_t ssr_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct qcom_ssc_sensors *ssc = dev_get_drvdata(dev);
	unsigned int value;
	int ret;

	ret = kstrtouint(buf, 10, &value);
	if (ret)
		return ret;
	if (value != 1)
		return -EINVAL;

	mutex_lock(&ssc->lock);
	if (!ssc->booted) {
		ret = -EINVAL;
	} else {
		ret = rproc_shutdown(ssc->rproc);
		if (!ret) {
			ssc->booted = false;
			ret = rproc_boot(ssc->rproc);
			if (!ret)
				ssc->booted = true;
		}
	}
	mutex_unlock(&ssc->lock);

	if (ret) {
		dev_err(dev, "failed to restart SLPI: %d\n", ret);
		return ret;
	}

	return count;
}
static DEVICE_ATTR_WO(ssr);

static struct attribute *qcom_ssc_sensors_attrs[] = {
	&dev_attr_boot.attr,
	&dev_attr_ssr.attr,
	NULL,
};

static const struct attribute_group qcom_ssc_sensors_group = {
	.attrs = qcom_ssc_sensors_attrs,
};

static void qcom_ssc_rproc_put(void *data)
{
	rproc_put(data);
}

static void qcom_ssc_misc_deregister(void *data)
{
	misc_deregister(data);
}

static int qcom_ssc_sensors_probe(struct platform_device *pdev)
{
	struct qcom_ssc_sensors *ssc;
	struct device_node *rproc_np;
	int ret;

	rproc_np = of_parse_phandle(pdev->dev.of_node, "qcom,rproc", 0);
	if (!rproc_np)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "missing qcom,rproc phandle\n");

	ssc = devm_kzalloc(&pdev->dev, sizeof(*ssc), GFP_KERNEL);
	if (!ssc) {
		of_node_put(rproc_np);
		return -ENOMEM;
	}

	ssc->rproc = rproc_get_by_phandle(rproc_np->phandle);
	of_node_put(rproc_np);
	if (!ssc->rproc)
		return -EPROBE_DEFER;

	ret = devm_add_action_or_reset(&pdev->dev, qcom_ssc_rproc_put,
				       ssc->rproc);
	if (ret)
		return ret;

	mutex_init(&ssc->lock);
	platform_set_drvdata(pdev, ssc);

	ret = devm_device_add_group(&pdev->dev, &qcom_ssc_sensors_group);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "failed to create sysfs attributes\n");

	ssc->miscdev.minor = MISC_DYNAMIC_MINOR;
	ssc->miscdev.name = "sensors";
	ssc->miscdev.fops = &qcom_ssc_fops;
	ssc->miscdev.parent = &pdev->dev;

	ret = misc_register(&ssc->miscdev);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "failed to register /dev/sensors\n");

	ret = devm_add_action_or_reset(&pdev->dev, qcom_ssc_misc_deregister,
				       &ssc->miscdev);
	if (ret)
		return ret;

	return 0;
}

static void qcom_ssc_sensors_remove(struct platform_device *pdev)
{
	struct qcom_ssc_sensors *ssc = platform_get_drvdata(pdev);
	int ret = 0;

	mutex_lock(&ssc->lock);
	if (ssc->booted) {
		ret = rproc_shutdown(ssc->rproc);
		if (!ret)
			ssc->booted = false;
	}
	mutex_unlock(&ssc->lock);

	if (ret)
		dev_err(&pdev->dev, "failed to stop SLPI during removal: %d\n",
			ret);
}

static const struct of_device_id qcom_ssc_sensors_of_match[] = {
	{ .compatible = "qcom,msm-ssc-sensors" },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_ssc_sensors_of_match);

static struct platform_driver qcom_ssc_sensors_driver = {
	.probe = qcom_ssc_sensors_probe,
	.remove = qcom_ssc_sensors_remove,
	.driver = {
		.name = "qcom-ssc-sensors",
		.of_match_table = qcom_ssc_sensors_of_match,
	},
};
module_platform_driver(qcom_ssc_sensors_driver);

MODULE_DESCRIPTION("Qualcomm SSC sensor control interface");
MODULE_LICENSE("GPL");
