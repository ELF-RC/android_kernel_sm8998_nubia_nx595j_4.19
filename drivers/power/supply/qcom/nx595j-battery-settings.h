/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __NX595J_BATTERY_SETTINGS_H
#define __NX595J_BATTERY_SETTINGS_H

#include <linux/errno.h>

struct device;

#define NX595J_DEFAULT_DESIGN_CAPACITY_MAH	3200

enum nx595j_battery_setting {
	NX595J_CHARGE_PROTECT,
	NX595J_CHARGE_FULL_DESIGN,
};

#if IS_REACHABLE(CONFIG_NX595J_BATTERY_SETTINGS)
int nx595j_battery_setting_read(struct device *dev,
			       enum nx595j_battery_setting setting, int *value);
int nx595j_battery_setting_write(struct device *dev,
				enum nx595j_battery_setting setting, int value);
#else
static inline int nx595j_battery_setting_read(struct device *dev,
				 enum nx595j_battery_setting setting, int *value)
{
	return -EOPNOTSUPP;
}

static inline int nx595j_battery_setting_write(struct device *dev,
				  enum nx595j_battery_setting setting, int value)
{
	return -EOPNOTSUPP;
}
#endif

#endif /* __NX595J_BATTERY_SETTINGS_H */
