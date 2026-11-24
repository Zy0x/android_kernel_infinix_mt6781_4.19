/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (C) 2016 MediaTek Inc.
 */

#include <linux/kernel.h>
#include "cam_cal_list.h"
#include "eeprom_i2c_common_driver.h"
#include "eeprom_i2c_custom_driver.h"
#include "kd_imgsensor.h"

#define MAX_EEPROM_SIZE_16K 0x4000

struct stCAM_CAL_LIST_STRUCT g_camCalList[] = {
	/* Infinix Note 11S / 11 Pro (X698) 4-Camera EEPROM List */
	{S5KJN1_SENSOR_ID, 0xA0, Common_read_region, MAX_EEPROM_SIZE_16K},
	{HI1631Q_SENSOR_ID, 0xA2, Common_read_region},
	{GC02M1_SENSOR_ID, 0xA4, Common_read_region},
	{GC02M1B_SENSOR_ID, 0xA4, Common_read_region},
	{S5KHM2SD_MAIN_SUNNY_SENSOR_ID, 0xA2, Common_read_region},
	{S5KHM2SD_MAIN_OFILM_SENSOR_ID, 0xA2, Common_read_region},
	{HI1634Q_FRONT_OFILM_SENSOR_ID, 0xA2, Common_read_region},
	{HI1634Q_FRONT_QTECH_SENSOR_ID, 0xA2, Common_read_region},
	{OV8856_ULTRA_AAC_SENSOR_ID, 0xA0, Common_read_region},
	{IMX355_ULTRA_SUNNY_SENSOR_ID, 0xA0, Common_read_region},
	{GC02M1_MACRO_OFILM_SENSOR_ID, 0xA4, Common_read_region},
	{GC02M1_MACRO_AAC_SENSOR_ID, 0xA4, Common_read_region},
	/*  ADD before this line */
	{0, 0, 0}       /*end of list */
};

unsigned int cam_cal_get_sensor_list(
	struct stCAM_CAL_LIST_STRUCT **ppCamcalList)
{
	if (ppCamcalList == NULL)
		return 1;

	*ppCamcalList = &g_camCalList[0];
	return 0;
}
