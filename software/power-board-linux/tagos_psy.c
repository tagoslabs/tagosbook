// SPDX-License-Identifier: GPL-2.0
/* Userspace-fed BAT0 + AC for UPower/GNOME. Values come from tagos_bat.py (J16 JSON). */
#define pr_fmt(fmt) "tagos_psy: " fmt

#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/string.h>

#define TAGOS_VMIN_UV 11200000
#define TAGOS_VMAX_UV 16800000
#define TAGOS_VNOM_MV 14800 /* 4S × 3.7 V: energy/power so UPower time = mAh / mA */

struct tagos_psy {
	struct mutex lock;
	struct platform_device *pdev;
	struct power_supply *bat;
	struct power_supply *ac;
	int present;
	int pct;
	int mah;
	int full_mah;
	int bat_mv;
	int pack_ma;
	int tte_min;
	int ttf_min;
	int ac_online;
	int status;
};

static struct tagos_psy g;

static int bat_get_property(struct power_supply *psy,
			    enum power_supply_property psp,
			    union power_supply_propval *val)
{
	int pct, mah, full, mv, ma, tte, ttf, present, status;

	mutex_lock(&g.lock);
	present = g.present;
	pct = g.pct;
	mah = g.mah;
	full = g.full_mah;
	mv = g.bat_mv;
	ma = g.pack_ma;
	tte = g.tte_min;
	ttf = g.ttf_min;
	status = g.status;
	mutex_unlock(&g.lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = "Tagos 4S6P";
		break;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Tagos";
		break;
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = status;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = POWER_SUPPLY_HEALTH_GOOD;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = present;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_SCOPE:
		val->intval = POWER_SUPPLY_SCOPE_SYSTEM;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = pct;
		break;
	case POWER_SUPPLY_PROP_CAPACITY_LEVEL:
		if (pct <= 2)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL;
		else if (pct <= 10)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_LOW;
		else if (status == POWER_SUPPLY_STATUS_FULL || pct >= 99)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_FULL;
		else
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_NORMAL;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = mv * 1000;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		val->intval = TAGOS_VMIN_UV;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = TAGOS_VMAX_UV;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = ma * 1000;
		break;
	case POWER_SUPPLY_PROP_POWER_NOW: {
		int p = ma * TAGOS_VNOM_MV;

		if (p < 0)
			p = -p;
		val->intval = p;
		break;
	}
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		val->intval = mah * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = full * 1000;
		break;
	case POWER_SUPPLY_PROP_ENERGY_NOW:
		val->intval = mah * TAGOS_VNOM_MV;
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL:
	case POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN:
		val->intval = full * TAGOS_VNOM_MV;
		break;
	case POWER_SUPPLY_PROP_TIME_TO_EMPTY_NOW:
		if (tte <= 0 || status == POWER_SUPPLY_STATUS_CHARGING)
			return -ENODATA;
		val->intval = tte * 60;
		break;
	case POWER_SUPPLY_PROP_TIME_TO_FULL_NOW:
		if (ttf <= 0 || status != POWER_SUPPLY_STATUS_CHARGING)
			return -ENODATA;
		val->intval = ttf * 60;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int ac_get_property(struct power_supply *psy,
			   enum power_supply_property psp,
			   union power_supply_propval *val)
{
	if (psp != POWER_SUPPLY_PROP_ONLINE)
		return -EINVAL;
	mutex_lock(&g.lock);
	val->intval = g.ac_online;
	mutex_unlock(&g.lock);
	return 0;
}

static enum power_supply_property bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_SCOPE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CAPACITY_LEVEL,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_ENERGY_NOW,
	POWER_SUPPLY_PROP_ENERGY_FULL,
	POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN,
	POWER_SUPPLY_PROP_TIME_TO_EMPTY_NOW,
	POWER_SUPPLY_PROP_TIME_TO_FULL_NOW,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
};

static enum power_supply_property ac_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static const struct power_supply_desc bat_desc = {
	.name = "BAT0",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = bat_props,
	.num_properties = ARRAY_SIZE(bat_props),
	.get_property = bat_get_property,
};

static const struct power_supply_desc ac_desc = {
	.name = "AC",
	.type = POWER_SUPPLY_TYPE_MAINS,
	.properties = ac_props,
	.num_properties = ARRAY_SIZE(ac_props),
	.get_property = ac_get_property,
};

static int parse_status(const char *s)
{
	if (!strcmp(s, "charging"))
		return POWER_SUPPLY_STATUS_CHARGING;
	if (!strcmp(s, "discharging"))
		return POWER_SUPPLY_STATUS_DISCHARGING;
	if (!strcmp(s, "full"))
		return POWER_SUPPLY_STATUS_FULL;
	if (!strcmp(s, "not-charging"))
		return POWER_SUPPLY_STATUS_NOT_CHARGING;
	return POWER_SUPPLY_STATUS_UNKNOWN;
}

static ssize_t feed_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	char tmp[160];
	char st[16];
	int pct, mah, full, mv, ma, tte, ttf, ac, n;
	int status, changed;

	if (count >= sizeof(tmp))
		return -EINVAL;
	memcpy(tmp, buf, count);
	tmp[count] = 0;
	n = sscanf(tmp, "%d %d %d %d %d %d %d %15s %d",
		   &pct, &mah, &full, &mv, &ma, &tte, &ttf, st, &ac);
	if (n != 9)
		return -EINVAL;
	if (pct < 0)
		pct = 0;
	if (pct > 100)
		pct = 100;
	if (mah < 0)
		mah = 0;
	if (full < 1)
		full = 1;
	if (mv < 0)
		mv = 0;
	if (tte < 0)
		tte = 0;
	if (ttf < 0)
		ttf = 0;
	ac = ac ? 1 : 0;

	mutex_lock(&g.lock);
	status = parse_status(st);
	changed = (g.pct != pct || g.tte_min != tte || g.ttf_min != ttf ||
		   g.status != status || g.ac_online != ac || g.full_mah != full);
	g.present = 1;
	g.pct = pct;
	g.mah = mah;
	g.full_mah = full;
	g.bat_mv = mv;
	g.pack_ma = ma;
	g.tte_min = tte;
	g.ttf_min = ttf;
	g.ac_online = ac;
	g.status = status;
	mutex_unlock(&g.lock);

	if (changed && g.bat)
		power_supply_changed(g.bat);
	if (changed && g.ac)
		power_supply_changed(g.ac);
	return count;
}

static DEVICE_ATTR_WO(feed);

static int __init tagos_psy_init(void)
{
	struct power_supply_config cfg = {};
	int ret;

	mutex_init(&g.lock);
	g.present = 0;
	g.full_mah = 30000;
	g.status = POWER_SUPPLY_STATUS_UNKNOWN;

	g.pdev = platform_device_register_simple("tagos-psy", -1, NULL, 0);
	if (IS_ERR(g.pdev))
		return PTR_ERR(g.pdev);

	cfg.drv_data = &g;
	g.bat = power_supply_register(&g.pdev->dev, &bat_desc, &cfg);
	if (IS_ERR(g.bat)) {
		ret = PTR_ERR(g.bat);
		g.bat = NULL;
		goto err_pdev;
	}
	g.ac = power_supply_register(&g.pdev->dev, &ac_desc, &cfg);
	if (IS_ERR(g.ac)) {
		ret = PTR_ERR(g.ac);
		g.ac = NULL;
		goto err_bat;
	}
	ret = device_create_file(&g.pdev->dev, &dev_attr_feed);
	if (ret)
		goto err_ac;
	pr_info("BAT0+AC registered\n");
	return 0;

err_ac:
	power_supply_unregister(g.ac);
	g.ac = NULL;
err_bat:
	power_supply_unregister(g.bat);
	g.bat = NULL;
err_pdev:
	platform_device_unregister(g.pdev);
	g.pdev = NULL;
	return ret;
}

static void __exit tagos_psy_exit(void)
{
	if (g.pdev)
		device_remove_file(&g.pdev->dev, &dev_attr_feed);
	if (g.ac)
		power_supply_unregister(g.ac);
	if (g.bat)
		power_supply_unregister(g.bat);
	if (g.pdev)
		platform_device_unregister(g.pdev);
}

module_init(tagos_psy_init);
module_exit(tagos_psy_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Tagos");
MODULE_DESCRIPTION("TagosBook BAT0/AC fed from power-board JSON");
