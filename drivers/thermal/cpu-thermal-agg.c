// SPDX-License-Identifier: GPL-2.0-only
/*
 * Aggregate CPU temperature thermal zone
 *
 * Userspace monitoring tools commonly look for a thermal zone named
 * "cpu-thermal" to display the CPU temperature.  On SoCs whose TSENS block
 * exposes one zone per core or cluster (for example "cpu0-thermal" and
 * "cpu7-top-thermal") no zone carries that name, so such tools report that
 * the machine has no CPU temperature sensor even though every sensor is
 * present.
 *
 * This driver registers a tripless "cpu-thermal" zone whose temperature is
 * the hottest of the per-core sensors.  It is instantiated from the board
 * device tree and does nothing when the per-core zones are absent.
 */

#include <linux/err.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>

static const char *const cpu_zone_names[] = {
	"cpu0-thermal",
	"cpu1-thermal",
	"cpu2-thermal",
	"cpu3-thermal",
	"cpu4-top-thermal",
	"cpu4-bottom-thermal",
	"cpu5-top-thermal",
	"cpu5-bottom-thermal",
	"cpu6-top-thermal",
	"cpu6-bottom-thermal",
	"cpu7-top-thermal",
	"cpu7-bottom-thermal",
};

static struct thermal_zone_device *cpu_zones[ARRAY_SIZE(cpu_zone_names)];
static bool cpu_zones_resolved;

static void cpu_thermal_resolve_sources(void)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(cpu_zone_names); i++) {
		struct thermal_zone_device *tz;

		tz = thermal_zone_get_zone_by_name(cpu_zone_names[i]);
		if (!IS_ERR(tz))
			cpu_zones[i] = tz;
	}

	cpu_zones_resolved = true;
}

static int cpu_thermal_get_temp(struct thermal_zone_device *tz, int *temp)
{
	int i, t, max = INT_MIN;
	bool found = false;

	if (!cpu_zones_resolved)
		cpu_thermal_resolve_sources();

	for (i = 0; i < ARRAY_SIZE(cpu_zone_names); i++) {
		if (!cpu_zones[i])
			continue;
		if (thermal_zone_get_temp(cpu_zones[i], &t))
			continue;
		if (!found || t > max) {
			max = t;
			found = true;
		}
	}

	if (!found)
		return -ENODATA;

	*temp = max;

	return 0;
}

static const struct thermal_zone_device_ops cpu_thermal_ops = {
	.get_temp = cpu_thermal_get_temp,
};

static int cpu_thermal_agg_probe(struct platform_device *pdev)
{
	struct thermal_zone_device *tz;

	tz = thermal_tripless_zone_device_register("cpu-thermal", NULL,
						   &cpu_thermal_ops, NULL);
	if (IS_ERR(tz))
		return dev_err_probe(&pdev->dev, PTR_ERR(tz),
				     "failed to register cpu-thermal zone\n");

	platform_set_drvdata(pdev, tz);
	dev_info(&pdev->dev, "registered cpu-thermal zone over %zu CPU sensors\n",
		 ARRAY_SIZE(cpu_zone_names));

	return 0;
}

static void cpu_thermal_agg_remove(struct platform_device *pdev)
{
	struct thermal_zone_device *tz = platform_get_drvdata(pdev);

	thermal_zone_device_unregister(tz);
}

static const struct of_device_id cpu_thermal_agg_of_match[] = {
	{ .compatible = "linux,cpu-thermal-agg" },
	{ }
};
MODULE_DEVICE_TABLE(of, cpu_thermal_agg_of_match);

static struct platform_driver cpu_thermal_agg_driver = {
	.probe = cpu_thermal_agg_probe,
	.remove = cpu_thermal_agg_remove,
	.driver = {
		.name = "cpu-thermal-agg",
		.of_match_table = cpu_thermal_agg_of_match,
	},
};
module_platform_driver(cpu_thermal_agg_driver);

MODULE_DESCRIPTION("Aggregate CPU temperature thermal zone");
MODULE_LICENSE("GPL");
