/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (C) 2016 MediaTek Inc.
 * X698 Real External Charger BC1.2 Detection + MT6358 HV VCDT OVP Threshold
 */

#include <generated/autoconf.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/sched.h>
#include <linux/spinlock.h>
#include <linux/interrupt.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/kthread.h>
#include <linux/device.h>
#include <linux/kdev_t.h>
#include <linux/cdev.h>
#include <linux/delay.h>
#include <linux/platform_device.h>
#include <linux/syscalls.h>
#include <linux/writeback.h>
#include <linux/seq_file.h>
#include <linux/power_supply.h>
#include <linux/time.h>
#include <linux/uaccess.h>
#include <linux/reboot.h>

#include <mt-plat/v1/mtk_battery.h>
#include <mt-plat/upmu_common.h>
#include <mach/upmu_sw.h>
#include <mach/upmu_hw.h>
#include <mt-plat/mtk_boot.h>
#include <mt-plat/v1/charger_type.h>
#include <mt-plat/v1/charger_class.h>

#define __SW_CHRDET_IN_PROBE_PHASE__

extern unsigned int mt6358_upmu_set_rg_vcdt_hv_vth(unsigned int val);
extern bool is_usb_rdy(void);

static enum charger_type g_chr_type;
static struct charger_device *primary_chg;
#ifdef __SW_CHRDET_IN_PROBE_PHASE__
static struct work_struct chr_work;
#endif

static DEFINE_MUTEX(chrdet_lock);
static struct power_supply *chrdet_psy;

static int chrdet_inform_psy_changed(enum charger_type chg_type,
				     bool chg_online)
{
	int ret = 0;
	union power_supply_propval propval;

	pr_info("charger type: %s: online = %d, type = %d\n",
		__func__, chg_online, chg_type);

	if (!chrdet_psy)
		return -ENODEV;

	if (chg_online) {
		propval.intval = chg_online;
		ret = power_supply_set_property(chrdet_psy,
			POWER_SUPPLY_PROP_ONLINE, &propval);
		if (ret < 0)
			pr_debug("%s: psy online failed, ret = %d\n",
				__func__, ret);

		propval.intval = chg_type;
		ret = power_supply_set_property(chrdet_psy,
			POWER_SUPPLY_PROP_CHARGE_TYPE, &propval);
		if (ret < 0)
			pr_debug("%s: psy type failed, ret = %d\n",
				__func__, ret);

		return ret;
	}

	propval.intval = chg_type;
	ret = power_supply_set_property(chrdet_psy,
		POWER_SUPPLY_PROP_CHARGE_TYPE, &propval);
	if (ret < 0)
		pr_debug("%s: psy type failed, ret(%d)\n", __func__, ret);

	propval.intval = chg_online;
	ret = power_supply_set_property(chrdet_psy,
		POWER_SUPPLY_PROP_ONLINE, &propval);
	if (ret < 0)
		pr_debug("%s: psy online failed, ret(%d)\n", __func__, ret);
	return ret;
}

int hw_charging_get_charger_type(void)
{
	int chg_type = CHARGER_UNKNOWN;
	static bool first_flag;
	int wait_cnt = 0;

	if (!primary_chg)
		primary_chg = get_charger_by_name("primary_chg");

	if (get_boot_mode() == NORMAL_BOOT && !first_flag) {
		while (!is_usb_rdy() && wait_cnt < 50) {
			msleep(100);
			wait_cnt++;
		}
		pr_info("hw_charging_get_charger_type: usb_rdy=%d wait_cnt=%d\n",
			is_usb_rdy(), wait_cnt);
		first_flag = true;
	}

	if (primary_chg) {
		chg_type = charger_dev_get_ext_chgtyp(primary_chg);
		if (chg_type < 0)
			chg_type = CHARGER_UNKNOWN;
	}

	pr_info("hw_charging_get_charger_type: chg_type = %d\n", chg_type);
	return chg_type;
}

/*****************************************************************************
 * Charger Detection
 ******************************************************************************/
void mtk_pmic_enable_chr_type_det(bool en)
{
	if (!mt_usb_is_device() && !pmic_get_register_value(PMIC_RGS_CHRDET)) {
		g_chr_type = CHARGER_UNKNOWN;
		pr_info("charger type: UNKNOWN, Now is usb host mode. Skip detection\n");
		return;
	}

	mutex_lock(&chrdet_lock);

	if (en) {
		if (get_boot_mode() == META_BOOT || get_boot_mode() == ADVMETA_BOOT) {
			pr_notice("force Standard USB Host in meta\n");
			g_chr_type = STANDARD_HOST;
			chrdet_inform_psy_changed(g_chr_type, 1);
		} else {
			pr_info("charger type: charger IN\n");
			g_chr_type = hw_charging_get_charger_type();
			chrdet_inform_psy_changed(g_chr_type, 1);
		}
	} else {
		pr_info("charger type: charger OUT\n");
		g_chr_type = CHARGER_UNKNOWN;
		chrdet_inform_psy_changed(g_chr_type, 0);
	}

	mutex_unlock(&chrdet_lock);
}

void do_charger_detect(void)
{
	if (!mt_usb_is_device() && !pmic_get_register_value(PMIC_RGS_CHRDET)) {
		g_chr_type = CHARGER_UNKNOWN;
		pr_debug("charger type: UNKNOWN, Now is usb host mode. Skip detection!!!\n");
		return;
	}

	if (pmic_get_register_value(PMIC_RGS_CHRDET))
		mtk_pmic_enable_chr_type_det(true);
	else
		mtk_pmic_enable_chr_type_det(false);
}

/*****************************************************************************
 * PMIC Int Handler
 ******************************************************************************/
void chrdet_int_handler(void)
{
#ifdef CONFIG_MTK_KERNEL_POWER_OFF_CHARGING
	if (!pmic_get_register_value(PMIC_RGS_CHRDET)) {
		int boot_mode = get_boot_mode();

		if (boot_mode == KERNEL_POWER_OFF_CHARGING_BOOT ||
		    boot_mode == LOW_POWER_OFF_CHARGING_BOOT) {
			pr_info("[%s] Unplug Charger/USB\n", __func__);
#ifndef CONFIG_TCPC_CLASS
			orderly_poweroff(true);
#else
			return;
#endif
		}
	}
#endif
	do_charger_detect();
}

/************************************************
 * Charger Probe Related
 ************************************************/
#ifdef __SW_CHRDET_IN_PROBE_PHASE__
static void do_charger_detection_work(struct work_struct *data)
{
	if (pmic_get_register_value(PMIC_RGS_CHRDET))
		do_charger_detect();
}
#endif

static int __init pmic_chrdet_init(void)
{
	mutex_init(&chrdet_lock);
	chrdet_psy = power_supply_get_by_name("charger");
	if (!chrdet_psy) {
		pr_err("%s: get charger power supply failed\n", __func__);
		return -EINVAL;
	}

	primary_chg = get_charger_by_name("primary_chg");
	if (!primary_chg)
		pr_warn("%s: primary_chg not ready yet, will retry lazily\n", __func__);

#ifdef __SW_CHRDET_IN_PROBE_PHASE__
	/* do charger detect here to prevent HW miss interrupt */
	INIT_WORK(&chr_work, do_charger_detection_work);
	schedule_work(&chr_work);
#endif

	/* Raise MT6358 PMIC VCDT HV OVP threshold for 10V-11V 33W RFC Direct Charge */
	mt6358_upmu_set_rg_vcdt_hv_vth(0xd);
	pmic_register_interrupt_callback(INT_CHRDET_EDGE, chrdet_int_handler);
	pmic_enable_interrupt(INT_CHRDET_EDGE, 1, "PMIC");

	return 0;
}

late_initcall(pmic_chrdet_init);
