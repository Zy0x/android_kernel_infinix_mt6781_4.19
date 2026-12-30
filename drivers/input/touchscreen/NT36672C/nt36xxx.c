/*
 * Copyright (C) 2010 - 2018 Novatek, Inc.
 *
 * $Revision: 49359 $
 * $Date: 2019-08-19 16:20:18 +0800 (週一, 19 八月 2019) $
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 *
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/cpumask.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irqdesc.h>
#include <linux/platform_device.h>
#include <linux/sched.h>
#include <linux/gpio.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/jiffies.h>
#include <linux/input/mt.h>
#include <linux/of_gpio.h>
#include <linux/of_irq.h>

#if defined(CONFIG_FB)
#ifdef CONFIG_DRM_MSM
#include <linux/msm_drm_notify.h>
#endif
#include <linux/notifier.h>
#include <linux/fb.h>
#elif defined(CONFIG_HAS_EARLYSUSPEND)
#include <linux/earlysuspend.h>
#endif

#include "nt36xxx.h"
#if NVT_TOUCH_ESD_PROTECT
#include <linux/jiffies.h>
#endif				/* #if NVT_TOUCH_ESD_PROTECT */

#ifdef CONFIG_DRM_MEDIATEK
#include "mtk_panel_ext.h"
#endif

#if NVT_TOUCH_ESD_PROTECT
static struct delayed_work nvt_esd_check_work;
static struct workqueue_struct *nvt_esd_check_wq;
static unsigned long irq_timer;
uint8_t esd_check;
uint8_t esd_retry;
#endif				/* #if NVT_TOUCH_ESD_PROTECT */

#define NVT_FW_ALIVE_PERIOD_MS		5000
#define NVT_FW_STUCK_CHECK_MS		220
#define NVT_FW_STUCK_POLL_MS		250
#define NVT_FW_STUCK_SENTINEL_MS	220
#define NVT_FW_ALIVE_RETRY_MS		500
#define NVT_FW_ALIVE_IDLE_GUARD_MS	2000
#define NVT_FW_ACTIVE_IRQ_GUARD_MS	220
#define NVT_FW_STUCK_FINGER_MS		1500
#define NVT_FW_STUCK_XFER_MS		220
#define NVT_FW_STUCK_FALLBACK_MS	1500

struct nvt_ts_data *ts;
char novatek_firmware[25] = "novatek_ts_fw.bin";
/* For SPI mode */
static struct pinctrl *nt36672_pinctrl;
static struct pinctrl_state *nt36672_spi_mode_default;

#if defined(CONFIG_FB)
#ifdef _MSM_DRM_NOTIFY_H_
static int nvt_drm_notifier_callback(struct notifier_block *self, unsigned long event, void *data);
#else
static int nvt_fb_notifier_callback(struct notifier_block *self, unsigned long event, void *data);
#endif
#elif defined(CONFIG_HAS_EARLYSUSPEND)
static void nvt_ts_early_suspend(struct early_suspend *h);
static void nvt_ts_late_resume(struct early_suspend *h);
#endif

static int32_t nvt_ts_resume_internal(struct device *dev, bool force_reinit);
static int32_t nvt_ts_resume(struct device *dev);
static int32_t nvt_ts_suspend(struct device *dev);

uint32_t ENG_RST_ADDR = 0x7FFF80;
uint32_t SWRST_N8_ADDR;	//read from dtsi
uint32_t SPI_RD_FAST_ADDR;	//read from dtsi

#if TOUCH_KEY_NUM > 0
const uint16_t touch_key_array[TOUCH_KEY_NUM] = {
	KEY_BACK,
	KEY_HOME,
	KEY_MENU
};
#endif

#if WAKEUP_GESTURE
const uint16_t gesture_key_array[] = {
	KEY_POWER,		//GESTURE_WORD_C
	KEY_POWER,		//GESTURE_WORD_W
	KEY_POWER,		//GESTURE_WORD_V
	KEY_POWER,		//GESTURE_DOUBLE_CLICK
	KEY_POWER,		//GESTURE_WORD_Z
	KEY_POWER,		//GESTURE_WORD_M
	KEY_POWER,		//GESTURE_WORD_O
	KEY_POWER,		//GESTURE_WORD_e
	KEY_POWER,		//GESTURE_WORD_S
	KEY_POWER,		//GESTURE_SLIDE_UP
	KEY_POWER,		//GESTURE_SLIDE_DOWN
	KEY_POWER,		//GESTURE_SLIDE_LEFT
	KEY_POWER,		//GESTURE_SLIDE_RIGHT
};
#endif

#ifdef CONFIG_MTK_SPI
const struct mt_chip_conf spi_ctrdata = {
	.setuptime = 25,
	.holdtime = 25,
	.high_time = 5,		/* 10MHz (SPI_SPEED=100M / (high_time+low_time(10ns))) */
	.low_time = 5,
	.cs_idletime = 2,
	.ulthgh_thrsh = 0,
	.cpol = 0,
	.cpha = 0,
	.rx_mlsb = 1,
	.tx_mlsb = 1,
	.tx_endian = 0,
	.rx_endian = 0,
	.com_mod = DMA_TRANSFER,
	.pause = 0,
	.finish_intr = 1,
	.deassert = 0,
	.ulthigh = 0,
	.tckdly = 0,
};
#endif

#ifdef CONFIG_SPI_MT65XX
const struct mtk_chip_config spi_ctrdata = {
	.rx_mlsb = 1,
	.tx_mlsb = 1,
	.sample_sel = 0,

	.cs_setuptime = 128,
	.cs_holdtime = 128,
	.cs_idletime = 128,
	.deassert_mode = false,
	.tick_delay = 0,
};
#endif

uint8_t bTouchIsAwake;
static bool nvt_display_suspended;

bool nvt_is_display_suspended(void)
{
	return READ_ONCE(nvt_display_suspended);
}
#if WAKEUP_GESTURE
static bool nvt_irq_wake_enabled;
atomic_t nvt_dt2w_enabled = ATOMIC_INIT(1);
#endif

bool nvt_is_dt2w_enabled(void)
{
#if WAKEUP_GESTURE
	return atomic_read(&nvt_dt2w_enabled) != 0;
#else
	return false;
#endif
}
EXPORT_SYMBOL_GPL(nvt_is_dt2w_enabled);

/*******************************************************
Description:
	Novatek touchscreen irq enable/disable function.

return:
	n.a.
*******************************************************/
void nvt_irq_enable(bool enable)
{
	struct irq_desc *desc;

	if (enable) {
		if (!ts->irq_enabled) {
			enable_irq(ts->client->irq);
			ts->irq_enabled = true;
		}
	} else {
		if (ts->irq_enabled) {
			disable_irq(ts->client->irq);
			ts->irq_enabled = false;
		}
	}

	desc = irq_to_desc(ts->client->irq);
	NVT_LOG("enable=%d, desc->depth=%d\n", enable, desc->depth);
}

/*******************************************************
Description:
	Novatek touchscreen spi read/write core function.

return:
	Executive outcomes. 0---succeed.
*******************************************************/
static inline int32_t spi_read_write(struct spi_device *client, uint8_t *buf, size_t len,
				     NVT_SPI_RW rw)
{
	struct spi_message m;
	struct spi_transfer t = {
		.len = len,
	};

	memcpy(ts->xbuf, buf, len);
	if (rw == NVTREAD)
		memset(ts->xbuf + len, 0x00, DUMMY_BYTES);

	switch (rw) {
	case NVTREAD:
		t.tx_buf = ts->xbuf;
		t.rx_buf = ts->rbuf;
		t.len = (len + DUMMY_BYTES);
		break;

	case NVTWRITE:
		t.tx_buf = ts->xbuf;
		break;
	}

	spi_message_init(&m);
	spi_message_add_tail(&t, &m);
	return spi_sync(client, &m);
}

/*******************************************************
Description:
	Novatek touchscreen spi read function.

return:
	Executive outcomes. 2---succeed. -5---I/O error
*******************************************************/
int32_t CTP_SPI_READ(struct spi_device *client, uint8_t *buf, uint16_t len)
{
	int32_t ret = -1;
	int32_t retries = 0;

	mutex_lock(&ts->xbuf_lock);

	buf[0] = SPI_READ_MASK(buf[0]);

	while (retries < 5) {
		ret = spi_read_write(client, buf, len, NVTREAD);
		if (ret == 0)
			break;
		retries++;
	}

	if (unlikely(retries == 5)) {
		NVT_ERR("read error, ret=%d\n", ret);
		ret = -EIO;
	} else {
		memcpy((buf + 1), (ts->rbuf + 2), (len - 1));
	}

	mutex_unlock(&ts->xbuf_lock);

	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen spi write function.

return:
	Executive outcomes. 1---succeed. -5---I/O error
*******************************************************/
int32_t CTP_SPI_WRITE(struct spi_device *client, uint8_t *buf, uint16_t len)
{
	int32_t ret = -1;
	int32_t retries = 0;

	mutex_lock(&ts->xbuf_lock);

	buf[0] = SPI_WRITE_MASK(buf[0]);

	while (retries < 5) {
		ret = spi_read_write(client, buf, len, NVTWRITE);
		if (ret == 0)
			break;
		retries++;
	}

	if (unlikely(retries == 5)) {
		NVT_ERR("error, ret=%d\n", ret);
		ret = -EIO;
	}

	mutex_unlock(&ts->xbuf_lock);

	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen set index/page/addr address.

return:
	Executive outcomes. 0---succeed. -5---access fail.
*******************************************************/
int32_t nvt_set_page(uint32_t addr)
{
	uint8_t buf[4] = { 0 };
	int32_t ret;

	buf[0] = 0xFF;		//set index/page/addr command
	buf[1] = (addr >> 15) & 0xFF;
	buf[2] = (addr >> 7) & 0xFF;

	ret = CTP_SPI_WRITE(ts->client, buf, 3);
	if (ret == 0)
		udelay(50);

	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen write data to specify address.

return:
	Executive outcomes. 0---succeed. -5---access fail.
*******************************************************/
int32_t nvt_write_addr(uint32_t addr, uint8_t data)
{
	int32_t ret = 0;
	uint8_t buf[4] = { 0 };

	//---set xdata index---
	buf[0] = 0xFF;		//set index/page/addr command
	buf[1] = (addr >> 15) & 0xFF;
	buf[2] = (addr >> 7) & 0xFF;
	ret = CTP_SPI_WRITE(ts->client, buf, 3);
	if (ret) {
		NVT_ERR("set page 0x%06X failed, ret = %d\n", addr, ret);
		return ret;
	}
	//---write data to index---
	buf[0] = addr & (0x7F);
	buf[1] = data;
	ret = CTP_SPI_WRITE(ts->client, buf, 2);
	if (ret) {
		NVT_ERR("write data to 0x%06X failed, ret = %d\n", addr, ret);
		return ret;
	}

	return ret;
}

int32_t nvt_send_host_cmd(uint8_t cmd, uint8_t subcmd, bool has_subcmd,
			  uint8_t val, bool has_val, uint8_t *ack_out)
{
	int32_t i, retry = 5;
	uint8_t buf[5] = { 0 };
	uint8_t tx_len = 2;
	int32_t ret = -EAGAIN;
	uint8_t ack = 0xFF;

	if (!ts || !ts->client || !ts->mmap)
		return -ENODEV;

	if (ts->compat_mode || ts->ext_cmd_unsupported) {
		ts->last_cmd = cmd;
		ts->last_cmd_sub = has_subcmd ? subcmd : 0;
		ts->last_cmd_val = has_val ? val : 0;
		ts->last_cmd_ack = 0xFE;
		ts->last_cmd_ret = -EOPNOTSUPP;
		if (ack_out)
			*ack_out = 0xFE;
		return -EOPNOTSUPP;
	}

	if (cmd == EVENTBUFFER_HOPPING_FIX_FREQ_ON) {
		ts->hopping_fix_freq = false;
		ts->last_cmd = cmd;
		ts->last_cmd_sub = has_subcmd ? subcmd : 0;
		ts->last_cmd_val = has_val ? val : 0;
		ts->last_cmd_ack = 0x00;
		ts->last_cmd_ret = 0;
		if (ack_out)
			*ack_out = 0x00;
		return 0;
	}

	/* R1.264: Wait briefly for active finger swipe-up to finish before host cmd */
	{
		int wait_cnt;

		for (wait_cnt = 0; wait_cnt < 20; wait_cnt++) {
			unsigned long last_irq = READ_ONCE(ts->last_irq_jiffies);

			if (!bTouchIsAwake)
				break;
			if (!READ_ONCE(ts->has_active_touch) &&
			    time_after_eq(jiffies, last_irq + msecs_to_jiffies(25)))
				break;
			msleep(10);
		}
	}

	mutex_lock(&ts->lock);

	ts->last_cmd = cmd;
	ts->last_cmd_sub = has_subcmd ? subcmd : 0;
	ts->last_cmd_val = has_val ? val : 0;

	if (!bTouchIsAwake) {
		ts->last_cmd_ack = 0xFF;
		ts->last_cmd_ret = -EAGAIN;
		mutex_unlock(&ts->lock);
		if (ack_out)
			*ack_out = 0xFF;
		return -EAGAIN;
	}

	if (has_subcmd && has_val)
		tx_len = 4;
	else if (has_subcmd)
		tx_len = 3;

	nvt_set_page(ts->mmap->EVENT_BUF_ADDR);

	for (i = 0; i < retry; i++) {
		buf[0] = EVENT_MAP_HOST_CMD;
		buf[1] = cmd;
		buf[2] = subcmd;
		buf[3] = val;
		ret = CTP_SPI_WRITE(ts->client, buf, tx_len);
		if (ret) {
			ack = 0xFE;
			continue;
		}

		msleep(20);

		buf[0] = EVENT_MAP_HOST_CMD;
		buf[1] = 0xFF;
		ret = CTP_SPI_READ(ts->client, buf, 2);
		if (ret) {
			ack = 0xFD;
			continue;
		}

		ack = buf[1];
		if (ack == 0x00) {
			ret = 0;
			break;
		}
		ret = -ETIMEDOUT;
	}

	if (ret == 0) {
		ts->cmd_fail_streak = 0;
		if (cmd == EVENTBUFFER_GAME_ON)
			ts->game_mode_enabled = true;
		else if (cmd == EVENTBUFFER_GAME_OFF)
			ts->game_mode_enabled = false;
		else if (cmd == EVENTBUFFER_HOPPING_FIX_FREQ_ON)
			ts->hopping_fix_freq = true;
		else if (cmd == EVENTBUFFER_HOPPING_FIX_FREQ_OFF)
			ts->hopping_fix_freq = false;
		else if (cmd == EVENTBUFFER_EXT_CMD && has_subcmd && has_val) {
			if (subcmd == EVENTBUFFER_EXT_JITTER_LEVEL) {
				ts->has_jitter_level = true;
				ts->jitter_level = val;
			} else if (subcmd == EVENTBUFFER_EXT_SMOOTH_LEVEL) {
				ts->has_smooth_level = true;
				ts->smooth_level = val;
			}
		}
	} else if (ret == -ETIMEDOUT || ack != 0x00) {
		if (ts->cmd_fail_streak < 255)
			ts->cmd_fail_streak++;
		/*
		 * R1.265 OEM/Third-Party Capability Guard:
		 * If a non-BOE replacement panel (pid != 0x6243) rejects extended
		 * host commands twice in a row, auto-latch safe compatibility mode
		 * so resume/game-mode switches stop hammering unsupported SPI cmds.
		 */
		if (ts->cmd_fail_streak >= 2 && ts->nvt_pid != 0x0000 &&
		    ts->nvt_pid != 0x6243 && !ts->ext_cmd_unsupported) {
			ts->ext_cmd_unsupported = true;
			ts->compat_mode = true;
			ts->game_mode_enabled = false;
			ts->has_jitter_level = false;
			ts->has_smooth_level = false;
			NVT_ERR("Capability Guard: PID=0x%04X rejected cmd=0x%02X (%u fails) -> auto-enabling Touch Safe Compat Mode\n",
				ts->nvt_pid, cmd, ts->cmd_fail_streak);
		}
	}

	/* R1.264: Restore EVENT_BUF_ADDR page & stamp grace window for touch IRQ */
	nvt_set_page(ts->mmap->EVENT_BUF_ADDR);
	WRITE_ONCE(ts->last_host_cmd_jiffies, jiffies);
	ts->last_cmd_ack = ack;
	ts->last_cmd_ret = ret;
	mutex_unlock(&ts->lock);

	if (ack_out)
		*ack_out = ack;

	NVT_LOG("cmd=0x%02X sub=0x%02X val=0x%02X len=%u ack=0x%02X ret=%d tries=%d\n",
		cmd, ts->last_cmd_sub, ts->last_cmd_val, tx_len, ack, ret, i);

	return ret;
}

int32_t nvt_set_game_mode(bool enable)
{
	uint8_t ack = 0xFF;
	int32_t ret;

	ret = nvt_send_host_cmd(enable ? EVENTBUFFER_GAME_ON : EVENTBUFFER_GAME_OFF,
				0, false, 0, false, &ack);
	if (!ts)
		return ret;

	mutex_lock(&ts->lock);
	if (ret == 0) {
		ts->game_mode_enabled = enable;
		/* R1.265: Reset rolling polling-rate window on mode switch for clean A/B */
		ts->dt_us_last = 0;
		ts->dt_us_min = U32_MAX;
		ts->dt_us_max = 0;
		ts->dt_us_sum = 0;
		ts->dt_us_cnt = 0;
		ts->last_frame_kt = 0;
	} else if (!enable) {
		ts->game_mode_enabled = false;
	}
	mutex_unlock(&ts->lock);

	return ret;
}

int32_t nvt_set_compat_mode(bool enable)
{
	if (!ts || !ts->client)
		return -ENODEV;

	mutex_lock(&ts->lock);
	ts->compat_mode = enable;
	if (enable) {
		ts->game_mode_enabled = false;
		ts->hopping_fix_freq = false;
		ts->has_jitter_level = false;
		ts->has_smooth_level = false;
	} else {
		ts->ext_cmd_unsupported = false;
		ts->cmd_fail_streak = 0;
	}
	mutex_unlock(&ts->lock);

	if (enable && ts->client->max_speed_hz > 4000000)
		nvt_set_spi_speed(4000000);

	NVT_LOG("Touch Safe Compatibility Mode %s (pid=0x%04X fw=0x%02X xy=%ux%u spi_hz=%u)\n",
		enable ? "ENABLED" : "DISABLED", ts->nvt_pid, ts->fw_ver,
		ts->x_num, ts->y_num, ts->client->max_speed_hz);
	return 0;
}

int32_t nvt_set_spi_speed(uint32_t hz)
{
	int32_t ret;

	if (!ts || !ts->client)
		return -ENODEV;
	if (hz < NVT_SPI_SPEED_MIN)
		return -EINVAL;
	if (hz > NVT_SPI_SPEED_MAX)
		hz = NVT_SPI_SPEED_MAX;

	/* Fast no-op before taking ts->lock to avoid SPI churn & log spam */
	if (READ_ONCE(ts->client->max_speed_hz) == hz &&
	    READ_ONCE(ts->spi_max_hz_req) == hz)
		return 0;

	mutex_lock(&ts->lock);
	if (ts->client->max_speed_hz == hz && ts->spi_max_hz_req == hz) {
		mutex_unlock(&ts->lock);
		return 0;
	}
	ts->client->max_speed_hz = hz;
	ts->spi_max_hz_req = hz;
	ret = spi_setup(ts->client);
	mutex_unlock(&ts->lock);

	NVT_LOG("spi max_speed_hz set to %u ret=%d\n", hz, ret);
	return ret;
}

void nvt_reset_touch_stats(void)
{
	if (!ts)
		return;

	mutex_lock(&ts->lock);
	ts->irq_cnt = 0;
	ts->spi_err_cnt = 0;
	ts->csum_err_cnt = 0;
	ts->frame_cnt = 0;
	ts->dup_xy_cnt = 0;
	ts->micro_move_cnt = 0;
	ts->last_frame_kt = 0;
	ts->dt_us_last = 0;
	ts->dt_us_min = U32_MAX;
	ts->dt_us_max = 0;
	ts->dt_us_sum = 0;
	ts->dt_us_cnt = 0;
	ts->last_x = 0;
	ts->last_y = 0;
	ts->last_dx = 0;
	ts->last_dy = 0;
	ts->last_xy_valid = false;
	mutex_unlock(&ts->lock);
}

static void nvt_update_touch_qos(bool active)
{
	if (!ts || ts->touch_qos_active == active)
		return;
	ts->touch_qos_active = active;
	pm_qos_update_request(&ts->touch_qos, active ? 25 : PM_QOS_DEFAULT_VALUE);
}

static void nvt_reset_micro_slots(void)
{
	memset(ts->slot_active, 0, sizeof(ts->slot_active));
	memset(ts->slot_edge_lock, 0, sizeof(ts->slot_edge_lock));
	memset(ts->down_raw_x, 0, sizeof(ts->down_raw_x));
	memset(ts->down_raw_y, 0, sizeof(ts->down_raw_y));
	memset(ts->gain_off_x, 0, sizeof(ts->gain_off_x));
	memset(ts->gain_off_y, 0, sizeof(ts->gain_off_y));
	memset(ts->gain_acc_x, 0, sizeof(ts->gain_acc_x));
	memset(ts->gain_acc_y, 0, sizeof(ts->gain_acc_y));
}

void nvt_set_micro_gain(uint8_t gain)
{
	if (!ts)
		return;
	if (gain > NVT_MICRO_GAIN_MAX)
		gain = NVT_MICRO_GAIN_MAX;
	mutex_lock(&ts->lock);
	ts->micro_gain = gain;
	nvt_reset_micro_slots();
	mutex_unlock(&ts->lock);
}

static int __read_mostly sol_touch_gain_boot = -1;
static int __read_mostly sol_edge_guard_boot = -1;

static int __init sol_touch_gain_setup(char *str)
{
	unsigned int v;

	if (str && !kstrtouint(str, 10, &v)) {
		if (v > NVT_MICRO_GAIN_MAX)
			v = NVT_MICRO_GAIN_MAX;
		sol_touch_gain_boot = (int)v;
	}
	return 1;
}
__setup("sol_touch_gain=", sol_touch_gain_setup);

static int __init sol_edge_guard_setup(char *str)
{
	unsigned int v;

	if (str && !kstrtouint(str, 10, &v)) {
		if (v > NVT_EDGE_GUARD_MAX)
			v = NVT_EDGE_GUARD_MAX;
		sol_edge_guard_boot = (int)v;
	}
	return 1;
}
__setup("sol_edge_guard=", sol_edge_guard_setup);

static cpumask_t nvt_big_irq_mask;

static void nvt_pin_one_irq(int irq, const struct cpumask *mask, bool hint_enable)
{
	struct irq_desc *desc;

	if (irq <= 0)
		return;

	irq_set_affinity(irq, mask);
	irq_set_affinity_hint(irq, hint_enable ? mask : NULL);
	desc = irq_to_desc(irq);
	if (desc && desc->action && desc->action->thread)
		set_cpus_allowed_ptr(desc->action->thread, mask);
}

void nvt_set_irq_big_cores(bool enable)
{
	cpumask_t target_mask;

	if (!ts || !ts->client)
		return;

	ts->irq_big_cores = enable;
	if (enable) {
		cpumask_clear(&target_mask);
		cpumask_set_cpu(6, &target_mask);
		cpumask_set_cpu(7, &target_mask);
		cpumask_and(&target_mask, &target_mask, cpu_online_mask);
		if (cpumask_empty(&target_mask))
			cpumask_copy(&target_mask, cpu_online_mask);
		cpumask_copy(&nvt_big_irq_mask, &target_mask);
		nvt_pin_one_irq(ts->client->irq, &nvt_big_irq_mask, true);
		nvt_pin_one_irq(ts->spi_ctrl_irq, &nvt_big_irq_mask, true);
	} else {
		cpumask_copy(&target_mask, cpu_possible_mask);
		nvt_pin_one_irq(ts->client->irq, &target_mask, false);
		nvt_pin_one_irq(ts->spi_ctrl_irq, &target_mask, false);
	}
}

void nvt_set_edge_guard(uint16_t px)
{
	if (!ts)
		return;
	if (px > NVT_EDGE_GUARD_MAX)
		px = NVT_EDGE_GUARD_MAX;
	mutex_lock(&ts->lock);
	ts->edge_guard_px = px;
	nvt_reset_micro_slots();
	mutex_unlock(&ts->lock);
}

/*
 * Quarter-pixel fixed-point micro-displacement gain (1/4 px accumulator):
 *   gain 0..12 => 1.0x..7.0x (0.5x steps) on 1..8 px/frame deltas,
 *   tapered half-gain on 9..14 px/frame fast micro-twitches, and smooth
 *   bleed-back toward 0 on large >20 px/frame swipes.
 *   gain <= 4 keeps exact +/-36 px offset envelope; 5..12 scales up to +/-120 px.
 */
static uint32_t nvt_step_micro_axis(int32_t d, int32_t *acc, int32_t *off,
				      uint8_t gain, int32_t max_val, int32_t raw)
{
	int32_t ad = (d < 0) ? -d : d;
	int32_t max_off = (gain <= 4) ? NVT_MICRO_GAIN_MAX_OFF : ((int32_t)gain * 10);

	if (max_off > NVT_MICRO_GAIN_MAX_OFF_CEIL)
		max_off = NVT_MICRO_GAIN_MAX_OFF_CEIL;

	if (ad > 0 && ad <= 8) {
		int32_t extra;

		*acc += d * (int32_t)gain * 2;
		extra = *acc / 4;
		*acc -= extra * 4;
		*off = clamp_val(*off + extra, -max_off, max_off);
	} else if (ad >= 9 && ad <= 14) {
		int32_t extra;

		*acc += d * (int32_t)gain;
		extra = *acc / 4;
		*acc -= extra * 4;
		*off = clamp_val(*off + extra, -max_off, max_off);
	} else if (ad > 20) {
		int32_t max_bleed = ((int32_t)gain / 2 > 2) ? ((int32_t)gain / 2) : 2;
		int32_t bleed = clamp_val(*off, -max_bleed, max_bleed);

		*off -= bleed;
		*acc = 0;
	}
	return (uint32_t)clamp_val(raw + *off, 0, max_val);
}

static void nvt_apply_micro_gain(uint8_t slot, uint32_t *x, uint32_t *y)
{
	int32_t dx, dy, eg;
	int32_t raw_x = (int32_t)(*x);
	int32_t raw_y = (int32_t)(*y);

	if (slot >= TOUCH_MAX_FINGER_NUM)
		return;

	eg = (int32_t)ts->edge_guard_px;
	if (!ts->slot_active[slot]) {
		ts->slot_active[slot] = true;
		ts->down_raw_x[slot] = raw_x;
		ts->down_raw_y[slot] = raw_y;
		ts->prev_raw_x[slot] = raw_x;
		ts->prev_raw_y[slot] = raw_y;
		ts->gain_off_x[slot] = 0;
		ts->gain_off_y[slot] = 0;
		ts->gain_acc_x[slot] = 0;
		ts->gain_acc_y[slot] = 0;
		ts->slot_edge_lock[slot] = (eg > 0) &&
			(raw_x <= eg || raw_x >= (int32_t)ts->abs_x_max - eg ||
			 raw_y <= eg || raw_y >= (int32_t)ts->abs_y_max - eg);
		return;
	}

	dx = raw_x - ts->prev_raw_x[slot];
	dy = raw_y - ts->prev_raw_y[slot];
	ts->prev_raw_x[slot] = raw_x;
	ts->prev_raw_y[slot] = raw_y;

	if (ts->micro_gain == 0)
		return;

	if (ts->slot_edge_lock[slot]) {
		int32_t tx = raw_x - ts->down_raw_x[slot];
		int32_t ty = raw_y - ts->down_raw_y[slot];
		int32_t atx = (tx < 0) ? -tx : tx;
		int32_t aty = (ty < 0) ? -ty : ty;

		/* Hold raw 1:1 near bezel rims so edge presses never inflate into Back swipes */
		if (eg == 0 || atx > eg + 12 || aty > eg + 12)
			ts->slot_edge_lock[slot] = false;
		else
			return;
	}

	*x = nvt_step_micro_axis(dx, &ts->gain_acc_x[slot], &ts->gain_off_x[slot],
				 ts->micro_gain, (int32_t)ts->abs_x_max, raw_x);
	*y = nvt_step_micro_axis(dy, &ts->gain_acc_y[slot], &ts->gain_off_y[slot],
				 ts->micro_gain, (int32_t)ts->abs_y_max, raw_y);
}

void nvt_reapply_touch_modes(void)
{
	if (!ts || !ts->client || !bTouchIsAwake)
		return;

	if (ts->spi_max_hz_req >= NVT_SPI_SPEED_MIN && ts->spi_max_hz_req <= NVT_SPI_SPEED_MAX &&
	    ts->client->max_speed_hz != ts->spi_max_hz_req)
		nvt_set_spi_speed(ts->spi_max_hz_req);

	if (ts->compat_mode || ts->ext_cmd_unsupported) {
		if (ts->irq_big_cores)
			nvt_set_irq_big_cores(true);
		return;
	}

	if (ts->game_mode_enabled)
		nvt_set_game_mode(true);
	if (ts->hopping_fix_freq)
		nvt_send_host_cmd(EVENTBUFFER_HOPPING_FIX_FREQ_ON, 0, false, 0, false, NULL);
	if (ts->has_jitter_level)
		nvt_send_host_cmd(EVENTBUFFER_EXT_CMD, EVENTBUFFER_EXT_JITTER_LEVEL,
				  true, ts->jitter_level, true, NULL);
	if (ts->has_smooth_level)
		nvt_send_host_cmd(EVENTBUFFER_EXT_CMD, EVENTBUFFER_EXT_SMOOTH_LEVEL,
				  true, ts->smooth_level, true, NULL);
	if (ts->irq_big_cores)
		nvt_set_irq_big_cores(true);
}

/*******************************************************
Description:
	Novatek touchscreen enable hw bld crc function.

return:
	N/A.
*******************************************************/
void nvt_bld_crc_enable(void)
{
	uint8_t buf[2] = { 0 };

	//---set xdata index to BLD_CRC_EN_ADDR---
	nvt_set_page(ts->mmap->BLD_CRC_EN_ADDR);

	//---read data from index---
	buf[0] = ts->mmap->BLD_CRC_EN_ADDR & (0x7F);
	buf[1] = 0xFF;
	CTP_SPI_READ(ts->client, buf, 2);

	//---write data to index---
	buf[0] = ts->mmap->BLD_CRC_EN_ADDR & (0x7F);
	buf[1] = buf[1] | (0x01 << 7);
	CTP_SPI_WRITE(ts->client, buf, 2);
}

/*******************************************************
Description:
	Novatek touchscreen clear status & enable fw crc function.

return:
	N/A.
*******************************************************/
void nvt_fw_crc_enable(void)
{
	uint8_t buf[2] = { 0 };

	//---set xdata index to EVENT BUF ADDR---
	nvt_set_page(ts->mmap->EVENT_BUF_ADDR);

	//---clear fw reset status---
	buf[0] = EVENT_MAP_RESET_COMPLETE & (0x7F);
	buf[1] = 0x00;
	CTP_SPI_WRITE(ts->client, buf, 2);

	//---enable fw crc---
	buf[0] = EVENT_MAP_HOST_CMD & (0x7F);
	buf[1] = 0xAE;		//enable fw crc command
	CTP_SPI_WRITE(ts->client, buf, 2);
}

/*******************************************************
Description:
	Novatek touchscreen set boot ready function.

return:
	N/A.
*******************************************************/
void nvt_boot_ready(void)
{
	//---write BOOT_RDY status cmds---
	nvt_write_addr(ts->mmap->BOOT_RDY_ADDR, 1);

	mdelay(5);

	if (!ts->hw_crc) {
		//---write BOOT_RDY status cmds---
		nvt_write_addr(ts->mmap->BOOT_RDY_ADDR, 0);

		//---write POR_CD cmds---
		nvt_write_addr(ts->mmap->POR_CD_ADDR, 0xA0);
	}
}

/*******************************************************
Description:
	Novatek touchscreen eng reset cmd
    function.

return:
	n.a.
*******************************************************/
void nvt_eng_reset(void)
{
	//---eng reset cmds to ENG_RST_ADDR---
	nvt_write_addr(ENG_RST_ADDR, 0x5A);

	mdelay(1);		//wait tMCU_Idle2TP_REX_Hi after TP_RST
}

/*******************************************************
Description:
	Novatek touchscreen reset MCU
    function.

return:
	n.a.
*******************************************************/
void nvt_sw_reset(void)
{
	//---software reset cmds to SWRST_N8_ADDR---
	nvt_write_addr(SWRST_N8_ADDR, 0x55);

	msleep(10);
}

/*******************************************************
Description:
	Novatek touchscreen reset MCU then into idle mode
    function.

return:
	n.a.
*******************************************************/
void nvt_sw_reset_idle(void)
{
	//---MCU idle cmds to SWRST_N8_ADDR---
	nvt_write_addr(SWRST_N8_ADDR, 0xAA);

	msleep(15);
}

/*******************************************************
Description:
	Novatek touchscreen reset MCU (boot) function.

return:
	n.a.
*******************************************************/
void nvt_bootloader_reset(void)
{
	//---reset cmds to SWRST_N8_ADDR---
	nvt_write_addr(SWRST_N8_ADDR, 0x69);

	mdelay(10);		//wait tBRST2FR after Bootload RST (HZ=1000 safe)

	if (SPI_RD_FAST_ADDR) {
		/* disable SPI_RD_FAST */
		nvt_write_addr(SPI_RD_FAST_ADDR, 0x00);
		mdelay(2);
	}
}

/*******************************************************
Description:
	Novatek touchscreen clear FW status function.

return:
	Executive outcomes. 0---succeed. -1---fail.
*******************************************************/
int32_t nvt_clear_fw_status(void)
{
	uint8_t buf[8] = { 0 };
	int32_t i = 0;
	const int32_t retry = 20;

	for (i = 0; i < retry; i++) {
		//---set xdata index to EVENT BUF ADDR---
		nvt_set_page(ts->mmap->EVENT_BUF_ADDR | EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE);

		//---clear fw status---
		buf[0] = EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE;
		buf[1] = 0x00;
		CTP_SPI_WRITE(ts->client, buf, 2);

		//---read fw status---
		buf[0] = EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE;
		buf[1] = 0xFF;
		CTP_SPI_READ(ts->client, buf, 2);

		if (buf[1] == 0x00)
			break;

		usleep_range(10000, 10000);
	}

	if (i >= retry) {
		NVT_ERR("failed, i=%d, buf[1]=0x%02X\n", i, buf[1]);
		return -1;
	} else {
		return 0;
	}
}

/*******************************************************
Description:
	Novatek touchscreen check FW status function.

return:
	Executive outcomes. 0---succeed. -1---failed.
*******************************************************/
int32_t nvt_check_fw_status(void)
{
	uint8_t buf[8] = { 0 };
	int32_t i = 0;
	const int32_t retry = 50;

	for (i = 0; i < retry; i++) {
		//---set xdata index to EVENT BUF ADDR---
		nvt_set_page(ts->mmap->EVENT_BUF_ADDR | EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE);

		//---read fw status---
		buf[0] = EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE;
		buf[1] = 0x00;
		CTP_SPI_READ(ts->client, buf, 2);

		if ((buf[1] & 0xF0) == 0xA0)
			break;

		usleep_range(10000, 10000);
	}

	if (i >= retry) {
		NVT_ERR("failed, i=%d, buf[1]=0x%02X\n", i, buf[1]);
		return -1;
	} else {
		return 0;
	}
}

/*******************************************************
Description:
	Novatek touchscreen check FW reset state function.

return:
	Executive outcomes. 0---succeed. -1---failed.
*******************************************************/
int32_t nvt_check_fw_reset_state(RST_COMPLETE_STATE check_reset_state)
{
	uint8_t buf[8] = { 0 };
	int32_t ret = 0;
	int32_t retry = 0;
	int32_t retry_max = (check_reset_state == RESET_STATE_INIT) ? 10 : 50;

	//---set xdata index to EVENT BUF ADDR---
	nvt_set_page(ts->mmap->EVENT_BUF_ADDR | EVENT_MAP_RESET_COMPLETE);

	while (1) {
		//---read reset state---
		buf[0] = EVENT_MAP_RESET_COMPLETE;
		buf[1] = 0x00;
		CTP_SPI_READ(ts->client, buf, 6);

		if ((buf[1] >= check_reset_state) && (buf[1] <= RESET_STATE_MAX)) {
			ret = 0;
			break;
		}

		retry++;
		if (unlikely(retry > retry_max)) {
			NVT_ERR("error, retry=%d, buf[1]=0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X\n",
				retry, buf[1], buf[2], buf[3], buf[4], buf[5]);
			ret = -1;
			break;
		}

		usleep_range(10000, 10000);
	}

	if (ts && ts->mmap)
		nvt_set_page(ts->mmap->EVENT_BUF_ADDR);

	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen get novatek project id information
	function.

return:
	Executive outcomes. 0---success. -1---fail.
*******************************************************/
int32_t nvt_read_pid(void)
{
	uint8_t buf[4] = { 0 };
	int32_t ret = 0;
	int32_t retry = 0;
	uint16_t pid = 0;

	for (retry = 0; retry < 5; retry++) {
		//---set xdata index to EVENT BUF ADDR---
		nvt_set_page(ts->mmap->EVENT_BUF_ADDR | EVENT_MAP_PROJECTID);

		//---read project id---
		buf[0] = EVENT_MAP_PROJECTID;
		buf[1] = 0x00;
		buf[2] = 0x00;
		CTP_SPI_READ(ts->client, buf, 3);

		pid = (buf[2] << 8) + buf[1];
		if (ts->expected_pid == 0 || pid == ts->expected_pid)
			break;

		msleep(5);
	}

	ts->nvt_pid = pid;
	if (ts->expected_pid == 0 && ts->nvt_pid != 0x0000 && ts->nvt_pid != 0xFFFF)
		ts->expected_pid = ts->nvt_pid;

	//---set xdata index to EVENT BUF ADDR---
	nvt_set_page(ts->mmap->EVENT_BUF_ADDR);

	NVT_LOG("PID=%04X\n", ts->nvt_pid);

	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen get firmware related information
	function.

return:
	Executive outcomes. 0---success. -1---fail.
*******************************************************/
int32_t nvt_get_fw_info(void)
{
	uint8_t buf[64] = { 0 };
	uint32_t retry_count = 0;
	int32_t ret = 0;

info_retry:
	//---set xdata index to EVENT BUF ADDR---
	nvt_set_page(ts->mmap->EVENT_BUF_ADDR | EVENT_MAP_FWINFO);

	//---read fw info---
	buf[0] = EVENT_MAP_FWINFO;
	CTP_SPI_READ(ts->client, buf, 17);
	ts->fw_ver = buf[1];
	ts->x_num = buf[3];
	ts->y_num = buf[4];
	ts->abs_x_max = (uint16_t) ((buf[5] << 8) | buf[6]);
	ts->abs_y_max = (uint16_t) ((buf[7] << 8) | buf[8]);
	ts->max_button_num = buf[11];

	//---clear x_num, y_num if fw info is broken---
	if ((buf[1] + buf[2]) != 0xFF) {
		NVT_ERR("FW info is broken! fw_ver=0x%02X, ~fw_ver=0x%02X\n", buf[1], buf[2]);
		ts->fw_ver = 0;
		ts->x_num = 18;
		ts->y_num = 32;
		ts->abs_x_max = TOUCH_DEFAULT_MAX_WIDTH;
		ts->abs_y_max = TOUCH_DEFAULT_MAX_HEIGHT;
		ts->max_button_num = TOUCH_KEY_NUM;

		if (retry_count < 3) {
			retry_count++;
			NVT_ERR("retry_count=%d\n", retry_count);
			msleep(5);
			goto info_retry;
		} else {
			NVT_ERR("Set default fw_ver=%d, x_num=%d, y_num=%d, "
				"abs_x_max=%d, abs_y_max=%d, max_button_num=%d!\n",
				ts->fw_ver, ts->x_num, ts->y_num,
				ts->abs_x_max, ts->abs_y_max, ts->max_button_num);
			ret = -1;
		}
	} else {
		ret = 0;
	}

	NVT_LOG("fw_ver = 0x%02X, fw_type = 0x%02X\n", ts->fw_ver, buf[14]);

	//---Get Novatek PID---
	nvt_read_pid();

	return ret;
}

/*******************************************************
  Create Device Node (Proc Entry)
*******************************************************/
#if NVT_TOUCH_PROC
static struct proc_dir_entry *NVT_proc_entry;
#define DEVICE_NAME	"NVTSPI"

/*******************************************************
Description:
	Novatek touchscreen /proc/NVTSPI read function.

return:
	Executive outcomes. 2---succeed. -5,-14---failed.
*******************************************************/
static ssize_t nvt_flash_read(struct file *file, char __user *buff, size_t count, loff_t *offp)
{
	uint8_t *str = NULL;
	int32_t ret = 0;
	int32_t retries = 0;
	int8_t spi_wr = 0;
	uint8_t *buf;

	if ((count > NVT_TRANSFER_LEN + 3) || (count < 3)) {
		NVT_ERR("invalid transfer len!\n");
		return -EFAULT;
	}

	/* allocate buffer for spi transfer */
	str = (uint8_t *) kzalloc((count), GFP_KERNEL);
	if (str == NULL) {
		NVT_ERR("kzalloc for buf failed!\n");
		ret = -ENOMEM;
		goto kzalloc_failed;
	}

	buf = (uint8_t *) kzalloc((count), GFP_KERNEL | GFP_DMA);
	if (buf == NULL) {
		NVT_ERR("kzalloc for buf failed!\n");
		ret = -ENOMEM;
		kfree(str);
		str = NULL;
		goto kzalloc_failed;
	}

	if (copy_from_user(str, buff, count)) {
		NVT_ERR("copy from user error\n");
		ret = -EFAULT;
		goto out;
	}
#if NVT_TOUCH_ESD_PROTECT
	/*
	 * stop esd check work to avoid case that 0x77 report righ after here to enable esd check again
	 * finally lead to trigger esd recovery bootloader reset
	 */
	cancel_delayed_work_sync(&nvt_esd_check_work);
	nvt_esd_check_enable(false);
#endif				/* #if NVT_TOUCH_ESD_PROTECT */

	spi_wr = str[0] >> 7;
	memcpy(buf, str + 2, ((str[0] & 0x7F) << 8) | str[1]);

	if (spi_wr == NVTWRITE) {	//SPI write
		while (retries < 20) {
			ret = CTP_SPI_WRITE(ts->client, buf, ((str[0] & 0x7F) << 8) | str[1]);
			if (!ret)
				break;
			else
				NVT_ERR("error, retries=%d, ret=%d\n", retries, ret);

			retries++;
		}

		if (unlikely(retries == 20)) {
			NVT_ERR("error, ret = %d\n", ret);
			ret = -EIO;
			goto out;
		}
	} else if (spi_wr == NVTREAD) {	//SPI read
		while (retries < 20) {
			ret = CTP_SPI_READ(ts->client, buf, ((str[0] & 0x7F) << 8) | str[1]);
			if (!ret)
				break;
			else
				NVT_ERR("error, retries=%d, ret=%d\n", retries, ret);

			retries++;
		}

		memcpy(str + 2, buf, ((str[0] & 0x7F) << 8) | str[1]);
		// copy buff to user if spi transfer
		if (retries < 20) {
			if (copy_to_user(buff, str, count)) {
				ret = -EFAULT;
				goto out;
			}
		}

		if (unlikely(retries == 20)) {
			NVT_ERR("error, ret = %d\n", ret);
			ret = -EIO;
			goto out;
		}
	} else {
		NVT_ERR("Call error, str[0]=%d\n", str[0]);
		ret = -EFAULT;
		goto out;
	}

out:
	kfree(str);
	kfree(buf);
kzalloc_failed:
	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen /proc/NVTSPI open function.

return:
	Executive outcomes. 0---succeed. -12---failed.
*******************************************************/
static int32_t nvt_flash_open(struct inode *inode, struct file *file)
{
	struct nvt_flash_data *dev;

	dev = kmalloc(sizeof(struct nvt_flash_data), GFP_KERNEL);
	if (dev == NULL) {
		NVT_ERR("Failed to allocate memory for nvt flash data\n");
		return -ENOMEM;
	}

	rwlock_init(&dev->lock);
	file->private_data = dev;

	return 0;
}

/*******************************************************
Description:
	Novatek touchscreen /proc/NVTSPI close function.

return:
	Executive outcomes. 0---succeed.
*******************************************************/
static int32_t nvt_flash_close(struct inode *inode, struct file *file)
{
	struct nvt_flash_data *dev = file->private_data;

	if (dev)
		kfree(dev);

	return 0;
}

static const struct file_operations nvt_flash_fops = {
	.owner = THIS_MODULE,
	.open = nvt_flash_open,
	.release = nvt_flash_close,
	.read = nvt_flash_read,
};

/*******************************************************
Description:
	Novatek touchscreen /proc/NVTSPI initial function.

return:
	Executive outcomes. 0---succeed. -12---failed.
*******************************************************/
static int32_t nvt_flash_proc_init(void)
{
	NVT_proc_entry = proc_create(DEVICE_NAME, 0444, NULL, &nvt_flash_fops);
	if (NVT_proc_entry == NULL) {
		NVT_ERR("Failed!\n");
		return -ENOMEM;
	} else {
		NVT_LOG("Succeeded!\n");
	}

	NVT_LOG("============================================================\n");
	NVT_LOG("Create /proc/%s\n", DEVICE_NAME);
	NVT_LOG("============================================================\n");

	return 0;
}

/*******************************************************
Description:
	Novatek touchscreen /proc/NVTSPI deinitial function.

return:
	n.a.
*******************************************************/
static void nvt_flash_proc_deinit(void)
{
	if (NVT_proc_entry != NULL) {
		remove_proc_entry(DEVICE_NAME, NULL);
		NVT_proc_entry = NULL;
		NVT_LOG("Removed /proc/%s\n", DEVICE_NAME);
	}
}
#endif

#if WAKEUP_GESTURE
#define GESTURE_WORD_C          12
#define GESTURE_WORD_W          13
#define GESTURE_WORD_V          14
#define GESTURE_DOUBLE_CLICK    15
#define GESTURE_WORD_Z          16
#define GESTURE_WORD_M          17
#define GESTURE_WORD_O          18
#define GESTURE_WORD_e          19
#define GESTURE_WORD_S          20
#define GESTURE_SLIDE_UP        21
#define GESTURE_SLIDE_DOWN      22
#define GESTURE_SLIDE_LEFT      23
#define GESTURE_SLIDE_RIGHT     24
/* customized gesture id */
#define DATA_PROTOCOL           30

/* function page definition */
#define FUNCPAGE_GESTURE         1

/*******************************************************
Description:
	Novatek touchscreen wake up gesture key report function.

return:
	n.a.
*******************************************************/
void nvt_ts_wakeup_gesture_report(uint8_t gesture_id, uint8_t *data)
{
	uint32_t keycode = 0;
	uint8_t func_type = data[2];
	uint8_t func_id = data[3];

	/* support fw specifal data protocol */
	if ((gesture_id == DATA_PROTOCOL) && (func_type == FUNCPAGE_GESTURE)) {
		gesture_id = func_id;
	} else if (gesture_id > DATA_PROTOCOL) {
		NVT_ERR("gesture_id %d is invalid, func_type=%d, func_id=%d\n", gesture_id,
			func_type, func_id);
		return;
	}

	NVT_LOG("gesture_id = %d\n", gesture_id);

	switch (gesture_id) {
	case GESTURE_WORD_C:
		NVT_LOG("Gesture : Word-C.\n");
		keycode = gesture_key_array[0];
		break;
	case GESTURE_WORD_W:
		NVT_LOG("Gesture : Word-W.\n");
		keycode = gesture_key_array[1];
		break;
	case GESTURE_WORD_V:
		NVT_LOG("Gesture : Word-V.\n");
		keycode = gesture_key_array[2];
		break;
	case GESTURE_DOUBLE_CLICK:
		NVT_LOG("Gesture : Double Click.\n");
		keycode = gesture_key_array[3];
		break;
	case GESTURE_WORD_Z:
		NVT_LOG("Gesture : Word-Z.\n");
		keycode = gesture_key_array[4];
		break;
	case GESTURE_WORD_M:
		NVT_LOG("Gesture : Word-M.\n");
		keycode = gesture_key_array[5];
		break;
	case GESTURE_WORD_O:
		NVT_LOG("Gesture : Word-O.\n");
		keycode = gesture_key_array[6];
		break;
	case GESTURE_WORD_e:
		NVT_LOG("Gesture : Word-e.\n");
		keycode = gesture_key_array[7];
		break;
	case GESTURE_WORD_S:
		NVT_LOG("Gesture : Word-S.\n");
		keycode = gesture_key_array[8];
		break;
	case GESTURE_SLIDE_UP:
		NVT_LOG("Gesture : Slide UP.\n");
		keycode = gesture_key_array[9];
		break;
	case GESTURE_SLIDE_DOWN:
		NVT_LOG("Gesture : Slide DOWN.\n");
		keycode = gesture_key_array[10];
		break;
	case GESTURE_SLIDE_LEFT:
		NVT_LOG("Gesture : Slide LEFT.\n");
		keycode = gesture_key_array[11];
		break;
	case GESTURE_SLIDE_RIGHT:
		NVT_LOG("Gesture : Slide RIGHT.\n");
		keycode = gesture_key_array[12];
		break;
	default:
		break;
	}

	if (gesture_id == GESTURE_DOUBLE_CLICK) {
		input_report_key(ts->input_dev, KEY_WAKEUP, 1);
		input_sync(ts->input_dev);
		input_report_key(ts->input_dev, KEY_WAKEUP, 0);
		input_sync(ts->input_dev);
	} else if (keycode > 0) {
		input_report_key(ts->input_dev, keycode, 1);
		input_report_key(ts->input_dev, KEY_WAKEUP, 1);
		input_sync(ts->input_dev);
		input_report_key(ts->input_dev, keycode, 0);
		input_report_key(ts->input_dev, KEY_WAKEUP, 0);
		input_sync(ts->input_dev);
	}
}
#endif

/*******************************************************
Description:
	Novatek touchscreen parse device tree function.

return:
	n.a.
*******************************************************/
#ifdef CONFIG_OF
static int nvt_match_mtk_pio(struct gpio_chip *chip, void *data)
{
	if (!chip || !chip->label)
		return 0;
	return !strcmp(chip->label, "pinctrl_paris") ||
	       !strcmp(chip->label, "mt6781-pinctrl");
}

static int32_t nvt_parse_dt(struct device *dev)
{
	struct device_node *np = dev->of_node;
	struct gpio_chip *pio_chip = NULL;
	int gpio_base = 0;
	int32_t ret = 0;

	pio_chip = gpiochip_find(NULL, nvt_match_mtk_pio);
	if (pio_chip)
		gpio_base = pio_chip->base;

#if NVT_TOUCH_SUPPORT_HW_RST
	ts->reset_gpio = of_get_named_gpio_flags(np, "novatek,reset-gpio", 0, &ts->reset_flags);
	if (!gpio_is_valid(ts->reset_gpio) && pio_chip)
		ts->reset_gpio = gpio_base + 16;
	NVT_LOG("novatek,reset-gpio=%d (base=%d)\n", ts->reset_gpio, gpio_base);
#endif
	ts->irq_gpio = of_get_named_gpio_flags(np, "novatek,irq-gpio", 0, &ts->irq_flags);
	if (!gpio_is_valid(ts->irq_gpio) && pio_chip)
		ts->irq_gpio = gpio_base + 15;
	NVT_LOG("novatek,irq-gpio=%d (base=%d)\n", ts->irq_gpio, gpio_base);

	ret = of_property_read_u32(np, "novatek,swrst-n8-addr", &SWRST_N8_ADDR);
	if (ret) {
		NVT_ERR("error reading novatek,swrst-n8-addr. ret=%d\n", ret);
		return ret;
	} else {
		NVT_LOG("SWRST_N8_ADDR=0x%06X\n", SWRST_N8_ADDR);
	}

	ret = of_property_read_u32(np, "novatek,spi-rd-fast-addr", &SPI_RD_FAST_ADDR);
	if (ret) {
		NVT_LOG("not support novatek,spi-rd-fast-addr\n");
		SPI_RD_FAST_ADDR = 0;
		ret = 0;
	} else {
		NVT_LOG("SPI_RD_FAST_ADDR=0x%06X\n", SPI_RD_FAST_ADDR);
	}

	return ret;
}
#else
static int32_t nvt_parse_dt(struct device *dev)
{
#if NVT_TOUCH_SUPPORT_HW_RST
	ts->reset_gpio = NVTTOUCH_RST_PIN;
#endif
	ts->irq_gpio = NVTTOUCH_INT_PIN;
	return 0;
}
#endif

/*******************************************************
Description:
	Novatek touchscreen config and request gpio

return:
	Executive outcomes. 0---succeed. not 0---failed.
*******************************************************/
static int nvt_gpio_config(struct nvt_ts_data *ts)
{
	int32_t ret = 0;

#if NVT_TOUCH_SUPPORT_HW_RST
	/* request RST-pin (Output/High) */
	if (gpio_is_valid(ts->reset_gpio)) {
		ret = gpio_request_one(ts->reset_gpio, GPIOF_OUT_INIT_LOW, "NVT-tp-rst");
		if (ret) {
			NVT_ERR("Failed to request NVT-tp-rst GPIO %d, ignoring non-fatal error\n", ts->reset_gpio);
			ret = 0;
		}
	}
#endif

	/* request INT-pin (Input) */
	if (gpio_is_valid(ts->irq_gpio)) {
		ret = gpio_request_one(ts->irq_gpio, GPIOF_IN, "NVT-int");
		if (ret) {
			NVT_ERR("Failed to request NVT-int GPIO %d, ignoring non-fatal error\n", ts->irq_gpio);
			ret = 0;
		}
	}

	return 0;
}

/*******************************************************
Description:
	Novatek touchscreen deconfig gpio

return:
	n.a.
*******************************************************/
static void nvt_gpio_deconfig(struct nvt_ts_data *ts)
{
	if (gpio_is_valid(ts->irq_gpio))
		gpio_free(ts->irq_gpio);
#if NVT_TOUCH_SUPPORT_HW_RST
	if (gpio_is_valid(ts->reset_gpio))
		gpio_free(ts->reset_gpio);
#endif
}

static uint8_t nvt_fw_recovery(uint8_t *point_data)
{
	uint8_t i = 0;
	uint8_t detected = true;

	/* check pattern */
	for (i = 1; i < 7; i++) {
		if (point_data[i] != 0x77) {
			detected = false;
			break;
		}
	}

	return detected;
}

#if NVT_TOUCH_ESD_PROTECT
void nvt_esd_check_enable(uint8_t enable)
{
	/* update interrupt timer */
	irq_timer = jiffies;
	/* clear esd_retry counter, if protect function is enabled */
	esd_retry = enable ? 0 : esd_retry;
	/* enable/disable esd check flag */
	esd_check = enable;
}

static void nvt_esd_check_func(struct work_struct *work)
{
	unsigned int timer = jiffies_to_msecs(jiffies - irq_timer);

	//NVT_LOG("esd_check = %d (retry %d)\n", esd_check, esd_retry); //DEBUG

	if ((timer > NVT_TOUCH_ESD_CHECK_PERIOD) && esd_check) {
		mutex_lock(&ts->lock);
		NVT_ERR("do ESD recovery, timer = %d, retry = %d\n", timer, esd_retry);
		/* do esd recovery, reload fw */
		nvt_update_firmware(BOOT_UPDATE_FIRMWARE_NAME);
		mutex_unlock(&ts->lock);
		/* update interrupt timer */
		irq_timer = jiffies;
		/* update esd_retry counter */
		esd_retry++;
	}

	queue_delayed_work(nvt_esd_check_wq, &nvt_esd_check_work,
			   msecs_to_jiffies(NVT_TOUCH_ESD_CHECK_PERIOD));
}
#endif				/* #if NVT_TOUCH_ESD_PROTECT */

#if NVT_TOUCH_WDT_RECOVERY
static uint8_t recovery_cnt;
static uint8_t nvt_wdt_fw_recovery(uint8_t *point_data)
{
	uint32_t recovery_cnt_max = 10;
	uint8_t recovery_enable = false;
	uint8_t i = 0;

	recovery_cnt++;

	/* check pattern */
	for (i = 1; i < 7; i++) {
		if ((point_data[i] != 0xFD) && (point_data[i] != 0xFE)) {
			recovery_cnt = 0;
			break;
		}
	}

	if (recovery_cnt > recovery_cnt_max) {
		recovery_enable = true;
		recovery_cnt = 0;
	}

	return recovery_enable;
}
#endif				/* #if NVT_TOUCH_WDT_RECOVERY */

#if POINT_DATA_CHECKSUM
static bool nvt_point_checksum_ok(const uint8_t *buf, uint8_t length)
{
	uint8_t checksum = 0;
	int32_t i;

	for (i = 0; i < length - 1; i++)
		checksum += buf[i + 1];
	checksum = (~checksum + 1);
	return checksum == buf[length];
}

static int32_t nvt_ts_point_data_checksum(uint8_t *buf, uint8_t length)
{
	uint8_t checksum = 0;
	int32_t i = 0;

	// Generate checksum
	for (i = 0; i < length - 1; i++) {
		checksum += buf[i + 1];
	}
	checksum = (~checksum + 1);

	// Compare ckecksum and dump fail data
	if (checksum != buf[length]) {
		NVT_ERR
		    ("i2c/spi packet checksum not match. (point_data[%d]=0x%02X, checksum=0x%02X)\n",
		     length, buf[length], checksum);

		for (i = 0; i < 10; i++) {
			NVT_LOG("%02X %02X %02X %02X %02X %02X\n",
				buf[1 + i * 6], buf[2 + i * 6], buf[3 + i * 6], buf[4 + i * 6],
				buf[5 + i * 6], buf[6 + i * 6]);
		}

		NVT_LOG("%02X %02X %02X %02X %02X\n", buf[61], buf[62], buf[63], buf[64], buf[65]);

		return -1;
	}

	return 0;
}
#endif				/* POINT_DATA_CHECKSUM */

#define POINT_DATA_LEN 65
/*******************************************************
Description:
	Novatek touchscreen work function.

return:
	n.a.
*******************************************************/
static irqreturn_t nvt_ts_work_func(int irq, void *data)
{
	int32_t ret = -1;
	uint8_t point_data[POINT_DATA_LEN + 1 + DUMMY_BYTES] = { 0 };
	uint32_t position = 0;
	uint32_t input_x = 0;
	uint32_t input_y = 0;
	uint32_t input_w = 0;
	uint32_t input_p = 0;
	uint8_t input_id = 0;
#if MT_PROTOCOL_B
	uint8_t press_id[TOUCH_MAX_FINGER_NUM] = { 0 };
#endif				/* MT_PROTOCOL_B */
	int32_t i = 0;
	int32_t finger_cnt = 0;

#if WAKEUP_GESTURE
	if (bTouchIsAwake == 0) {
		pm_wakeup_event(&ts->input_dev->dev, 5000);
	}
#endif

	mutex_lock(&ts->lock);
	ts->irq_cnt++;

	ret = CTP_SPI_READ(ts->client, point_data, POINT_DATA_LEN + 1);
	if (ret < 0) {
		ts->spi_err_cnt++;
		NVT_ERR("CTP_SPI_READ failed.(%d)\n", ret);
		goto XFER_ERROR;
	}
#if NVT_TOUCH_WDT_RECOVERY
	/* ESD protect by WDT */
	if (nvt_wdt_fw_recovery(point_data)) {
		NVT_ERR("Recover for fw reset, %02X\n", point_data[1]);
		nvt_update_firmware(BOOT_UPDATE_FIRMWARE_NAME);
		goto XFER_ERROR;
	}
#endif				/* #if NVT_TOUCH_WDT_RECOVERY */

	/* ESD protect by FW handshake */
	if (nvt_fw_recovery(point_data)) {
#if NVT_TOUCH_ESD_PROTECT
		nvt_esd_check_enable(true);
#endif				/* #if NVT_TOUCH_ESD_PROTECT */
		goto XFER_ERROR;
	}
#if POINT_DATA_CHECKSUM
	if (POINT_DATA_LEN >= POINT_DATA_CHECKSUM_LEN) {
		unsigned long cmd_jiff = READ_ONCE(ts->last_host_cmd_jiffies);
		bool cmd_grace = cmd_jiff &&
			time_before(jiffies, cmd_jiff + msecs_to_jiffies(50));

		ret = cmd_grace ?
		      (nvt_point_checksum_ok(point_data, POINT_DATA_CHECKSUM_LEN) ? 0 : -1) :
		      nvt_ts_point_data_checksum(point_data, POINT_DATA_CHECKSUM_LEN);
		if (ret) {
			/*
			 * R1.261: Retry once immediately on transient SPI checksum glitch
			 * so a missed finger-UP packet heals in <1ms instead of freezing touch.
			 */
			udelay(150);
			nvt_set_page(ts->mmap->EVENT_BUF_ADDR);
			memset(point_data, 0, sizeof(point_data));
			ret = CTP_SPI_READ(ts->client, point_data, POINT_DATA_LEN + 1);
			if (ret < 0) {
				ts->spi_err_cnt++;
				if (!cmd_grace)
					ts->csum_err_cnt++;
				goto XFER_ERROR;
			}
#if NVT_TOUCH_WDT_RECOVERY
			if (nvt_wdt_fw_recovery(point_data)) {
				NVT_ERR("Recover for fw reset (retry), %02X\n", point_data[1]);
				nvt_update_firmware(BOOT_UPDATE_FIRMWARE_NAME);
				if (!cmd_grace)
					ts->csum_err_cnt++;
				goto XFER_ERROR;
			}
#endif
			if (nvt_fw_recovery(point_data)) {
#if NVT_TOUCH_ESD_PROTECT
				nvt_esd_check_enable(true);
#endif
				if (!cmd_grace)
					ts->csum_err_cnt++;
				goto XFER_ERROR;
			}
			ret = cmd_grace ?
			      (nvt_point_checksum_ok(point_data, POINT_DATA_CHECKSUM_LEN) ? 0 : -1) :
			      nvt_ts_point_data_checksum(point_data, POINT_DATA_CHECKSUM_LEN);
			if (ret) {
				if (!cmd_grace)
					ts->csum_err_cnt++;
				goto XFER_ERROR;
			}
		}
	}
#endif				/* POINT_DATA_CHECKSUM */

#if WAKEUP_GESTURE
	if (bTouchIsAwake == 0) {
		/*
		 * Auto-healing watchdog: check if IC is actively reporting valid finger touches
		 * (finger down = 0x01, finger moving = 0x02) rather than gesture packet.
		 * If so, auto-heal bTouchIsAwake = 1 so the touch is never dropped.
		 */
		uint8_t finger_status = point_data[1] & 0x07;
		uint8_t finger_id = point_data[1] >> 3;
		if ((finger_status == 0x01 || finger_status == 0x02) && (finger_id >= 1 && finger_id <= ts->max_touch_num)) {
			if (READ_ONCE(nvt_display_suspended)) {
				pr_info_ratelimited("[novatek,NVT-ts-spi] Ignoring residual normal touch during display suspend\n");
				mutex_unlock(&ts->lock);
				return IRQ_HANDLED;
			}
			NVT_LOG("Auto-healing: normal touch received while bTouchIsAwake=0, auto-resuming\n");
			bTouchIsAwake = 1;
		} else {
			input_id = (uint8_t) (point_data[1] >> 3);
			nvt_ts_wakeup_gesture_report(input_id, point_data);
			mutex_unlock(&ts->lock);
			return IRQ_HANDLED;
		}
	}
#endif

	finger_cnt = 0;

	for (i = 0; i < ts->max_touch_num; i++) {
		position = 1 + 6 * i;
		input_id = (uint8_t) (point_data[position + 0] >> 3);
		if ((input_id == 0) || (input_id > ts->max_touch_num))
			continue;

		if (((point_data[position] & 0x07) == 0x01) || ((point_data[position] & 0x07) == 0x02)) {	//finger down (enter & moving)
#if NVT_TOUCH_ESD_PROTECT
			/* update interrupt timer */
			irq_timer = jiffies;
#endif				/* #if NVT_TOUCH_ESD_PROTECT */
			input_x =
			    (uint32_t) (point_data[position + 1] << 4) +
			    (uint32_t) (point_data[position + 3] >> 4);
			input_y =
			    (uint32_t) (point_data[position + 2] << 4) +
			    (uint32_t) (point_data[position + 3] & 0x0F);
			if ((input_x < 0) || (input_y < 0))
				continue;
			if ((input_x > ts->abs_x_max) || (input_y > ts->abs_y_max))
				continue;
			input_w = (uint32_t) (point_data[position + 4]);
			if (input_w == 0)
				input_w = 1;
			if (i < 2) {
				input_p =
				    (uint32_t) (point_data[position + 5]) +
				    (uint32_t) (point_data[i + 63] << 8);
				if (input_p > TOUCH_FORCE_NUM)
					input_p = TOUCH_FORCE_NUM;
			} else {
				input_p = (uint32_t) (point_data[position + 5]);
			}
			if (input_p == 0)
				input_p = 1;

#if MT_PROTOCOL_B
			press_id[input_id - 1] = 1;
			input_mt_slot(ts->input_dev, input_id - 1);
			input_mt_report_slot_state(ts->input_dev, MT_TOOL_FINGER, true);
#else				/* MT_PROTOCOL_B */
			input_report_abs(ts->input_dev, ABS_MT_TRACKING_ID, input_id - 1);
			input_report_key(ts->input_dev, BTN_TOUCH, 1);
#endif				/* MT_PROTOCOL_B */

			{
				uint32_t rep_x = input_x;
				uint32_t rep_y = input_y;

				nvt_apply_micro_gain(input_id - 1, &rep_x, &rep_y);
				input_report_abs(ts->input_dev, ABS_MT_POSITION_X, rep_x);
				input_report_abs(ts->input_dev, ABS_MT_POSITION_Y, rep_y);
			}
			input_report_abs(ts->input_dev, ABS_MT_TOUCH_MAJOR, input_w);
			input_report_abs(ts->input_dev, ABS_MT_PRESSURE, input_p);

			if (finger_cnt == 0) {
				ktime_t now_kt = ktime_get();
				if (ts->last_frame_kt != 0) {
					s64 dt_us = ktime_us_delta(now_kt, ts->last_frame_kt);
					if (dt_us > 0 && dt_us < 500000) {
						u32 dtu = (u32)dt_us;
						ts->dt_us_last = dtu;
						if (dtu < ts->dt_us_min)
							ts->dt_us_min = dtu;
						if (dtu > ts->dt_us_max)
							ts->dt_us_max = dtu;
						if (dtu >= 1500 && dtu <= 40000) {
							ts->dt_us_sum += dtu;
							ts->dt_us_cnt++;
						}
					}
				}
				ts->last_frame_kt = now_kt;
				ts->frame_cnt++;
				if (ts->last_xy_valid) {
					int32_t dx = (int32_t)input_x - (int32_t)ts->last_x;
					int32_t dy = (int32_t)input_y - (int32_t)ts->last_y;
					uint32_t adx = (dx < 0) ? (uint32_t)(-dx) : (uint32_t)dx;
					uint32_t ady = (dy < 0) ? (uint32_t)(-dy) : (uint32_t)dy;

					ts->last_dx = dx;
					ts->last_dy = dy;
					if (adx + ady == 0)
						ts->dup_xy_cnt++;
					else if (adx + ady <= 4)
						ts->micro_move_cnt++;
				}
				ts->last_x = input_x;
				ts->last_y = input_y;
				ts->last_xy_valid = true;
			}

#if MT_PROTOCOL_B
#else				/* MT_PROTOCOL_B */
			input_mt_sync(ts->input_dev);
#endif				/* MT_PROTOCOL_B */

			finger_cnt++;
		}
	}

#if MT_PROTOCOL_B
	for (i = 0; i < ts->max_touch_num; i++) {
		if (press_id[i] != 1) {
			ts->slot_active[i] = false;
			ts->slot_edge_lock[i] = false;
			ts->down_raw_x[i] = 0;
			ts->down_raw_y[i] = 0;
			ts->gain_off_x[i] = 0;
			ts->gain_off_y[i] = 0;
			ts->gain_acc_x[i] = 0;
			ts->gain_acc_y[i] = 0;
			input_mt_slot(ts->input_dev, i);
			input_report_abs(ts->input_dev, ABS_MT_TOUCH_MAJOR, 0);
			input_report_abs(ts->input_dev, ABS_MT_PRESSURE, 0);
			input_mt_report_slot_state(ts->input_dev, MT_TOOL_FINGER, false);
		}
	}

	input_report_key(ts->input_dev, BTN_TOUCH, (finger_cnt > 0));
#else				/* MT_PROTOCOL_B */
	if (finger_cnt == 0) {
		input_report_key(ts->input_dev, BTN_TOUCH, 0);
		input_mt_sync(ts->input_dev);
	}
#endif				/* MT_PROTOCOL_B */

#if TOUCH_KEY_NUM > 0
	if (point_data[61] == 0xF8) {
#if NVT_TOUCH_ESD_PROTECT
		/* update interrupt timer */
		irq_timer = jiffies;
#endif				/* #if NVT_TOUCH_ESD_PROTECT */
		for (i = 0; i < ts->max_button_num; i++) {
			input_report_key(ts->input_dev, touch_key_array[i],
					 ((point_data[62] >> i) & 0x01));
		}
	} else {
		for (i = 0; i < ts->max_button_num; i++) {
			input_report_key(ts->input_dev, touch_key_array[i], 0);
		}
	}
#endif

	if (finger_cnt == 0) {
		ts->last_xy_valid = false;
		ts->last_frame_kt = 0;
	}

	nvt_update_touch_qos(finger_cnt > 0);
	input_sync(ts->input_dev);
	WRITE_ONCE(ts->last_irq_jiffies, jiffies);
	{
		bool had_active = ts->has_active_touch;
		bool now_active = (finger_cnt > 0);

		ts->has_active_touch = now_active;
		if (!had_active && now_active && ts->fw_alive_wq &&
		    bTouchIsAwake && !READ_ONCE(nvt_display_suspended))
			mod_delayed_work(ts->fw_alive_wq, &ts->fw_alive_work,
					 msecs_to_jiffies(NVT_FW_STUCK_CHECK_MS));
	}

	mutex_unlock(&ts->lock);
	return IRQ_HANDLED;

XFER_ERROR:
	if (ts->has_active_touch && ts->fw_alive_wq &&
	    bTouchIsAwake && !READ_ONCE(nvt_display_suspended))
		mod_delayed_work(ts->fw_alive_wq, &ts->fw_alive_work,
				 msecs_to_jiffies(NVT_FW_STUCK_XFER_MS));

	mutex_unlock(&ts->lock);

	return IRQ_HANDLED;
}


/*******************************************************
Description:
	Novatek touchscreen check chip version trim function.

return:
	Executive outcomes. 0---NVT IC. -1---not NVT IC.
*******************************************************/
static int8_t nvt_ts_check_chip_ver_trim(void)
{
	uint8_t buf[8] = { 0 };
	int32_t retry = 0;
	int32_t list = 0;
	int32_t i = 0;
	int32_t found_nvt_chip = 0;
	int32_t ret = -1;

	//---Check for 15 times (HZ=1000 safe cold-boot margin)---
	for (retry = 15; retry > 0; retry--) {

		if (retry < 15)
			nvt_sw_reset_idle();
		nvt_bootloader_reset();

		//---set xdata index to 0x1F600---
		nvt_set_page(0x1F64E);

		buf[0] = 0x4E;
		buf[1] = 0x00;
		buf[2] = 0x00;
		buf[3] = 0x00;
		buf[4] = 0x00;
		buf[5] = 0x00;
		buf[6] = 0x00;
		CTP_SPI_READ(ts->client, buf, 7);
		NVT_LOG
		    ("buf[1]=0x%02X, buf[2]=0x%02X, buf[3]=0x%02X, buf[4]=0x%02X, buf[5]=0x%02X, buf[6]=0x%02X\n",
		     buf[1], buf[2], buf[3], buf[4], buf[5], buf[6]);

		// compare read chip id on supported list
		for (list = 0; list < (sizeof(trim_id_table) / sizeof(struct nvt_ts_trim_id_table));
		     list++) {
			found_nvt_chip = 0;

			// compare each byte
			for (i = 0; i < NVT_ID_BYTE_MAX; i++) {
				if (trim_id_table[list].mask[i]) {
					if (buf[i + 1] != trim_id_table[list].id[i])
						break;
				}
			}

			if (i == NVT_ID_BYTE_MAX) {
				found_nvt_chip = 1;
			}

			if (found_nvt_chip) {
				NVT_LOG("This is NVT touch IC\n");
				ts->mmap = trim_id_table[list].mmap;
				ts->carrier_system = trim_id_table[list].hwinfo->carrier_system;
				ts->hw_crc = trim_id_table[list].hwinfo->hw_crc;
				ret = 0;
				goto out;
			} else {
				ts->mmap = NULL;
				ret = -1;
			}
		}

		msleep(25);
	}

out:
	return ret;
}

static void nvt_release_all_touches_locked(void)
{
#if MT_PROTOCOL_B
	uint32_t i;

	for (i = 0; i < ts->max_touch_num; i++) {
		input_mt_slot(ts->input_dev, i);
		input_report_abs(ts->input_dev, ABS_MT_TOUCH_MAJOR, 0);
		input_report_abs(ts->input_dev, ABS_MT_PRESSURE, 0);
		input_mt_report_slot_state(ts->input_dev, MT_TOOL_FINGER, false);
	}
#endif
	input_report_key(ts->input_dev, BTN_TOUCH, 0);
#if !MT_PROTOCOL_B
	input_mt_sync(ts->input_dev);
#endif
	input_sync(ts->input_dev);
	nvt_reset_micro_slots();
	nvt_update_touch_qos(false);
	ts->last_xy_valid = false;
	ts->last_frame_kt = 0;
	ts->has_active_touch = false;
	WRITE_ONCE(ts->last_irq_jiffies, jiffies);
}

static void nvt_fw_alive_work_func(struct work_struct *work)
{
	uint8_t buf[12] = { 0 };
	int32_t ret = -1;
	int32_t attempt;
	unsigned long last_irq;
	bool fw_ok = false;
	bool stuck_touch = false;
	bool doze_alive = false;
	uint16_t max_x = 0;
	uint16_t max_y = 0;
	uint16_t raw_id = 0;

	if (!ts || !ts->client || !ts->mmap || !bTouchIsAwake ||
	    READ_ONCE(nvt_display_suspended))
		return;

	last_irq = READ_ONCE(ts->last_irq_jiffies);
	if (!ts->has_active_touch &&
	    time_before(jiffies, last_irq + msecs_to_jiffies(NVT_FW_ALIVE_IDLE_GUARD_MS)))
		goto rearm;
	/* Never steal ts->lock or call nvt_set_page() while finger IRQs are streaming */
	if (ts->has_active_touch &&
	    time_before(jiffies, last_irq + msecs_to_jiffies(NVT_FW_ACTIVE_IRQ_GUARD_MS)))
		goto rearm;

	if (!mutex_trylock(&ts->lock))
		goto rearm;

	if (!bTouchIsAwake || READ_ONCE(nvt_display_suspended)) {
		mutex_unlock(&ts->lock);
		return;
	}

	last_irq = READ_ONCE(ts->last_irq_jiffies);
	if (ts->has_active_touch &&
	    time_before(jiffies, last_irq + msecs_to_jiffies(NVT_FW_ACTIVE_IRQ_GUARD_MS))) {
		mutex_unlock(&ts->lock);
		goto rearm;
	}

	/*
	 * R1.229: Internal 3-attempt wake read to prevent false-positive resets
	 * when the NT36672C TDDI chip is waking from 20Hz doze mode (where the
	 * first 1-2 SPI reads can legitimately return project ID 0x6243 / 0x6050
	 * before returning normal EVENT_MAP_FWINFO checksum).
	 */
	for (attempt = 0; attempt < 3; attempt++) {
		memset(buf, 0, sizeof(buf));
		ret = nvt_set_page(ts->mmap->EVENT_BUF_ADDR);
		if (ret >= 0) {
			buf[0] = EVENT_MAP_FWINFO;
			ret = CTP_SPI_READ(ts->client, buf, 10);
		}
		raw_id = (uint16_t)((buf[2] << 8) | buf[1]);
		max_x = (uint16_t)((buf[5] << 8) | buf[6]);
		max_y = (uint16_t)((buf[7] << 8) | buf[8]);

		doze_alive = (ret >= 0 &&
			      ((ts->expected_pid != 0 && raw_id == ts->expected_pid) ||
			       (ts->nvt_pid != 0 && raw_id == ts->nvt_pid) ||
			       raw_id == 0x6243 || raw_id == 0x6050));

		fw_ok = ((ret >= 0 && buf[1] != 0x00 && buf[1] != 0xFF &&
			  (uint8_t)(buf[1] + buf[2]) == 0xFF &&
			  buf[3] > 0 && buf[4] > 0 &&
			  max_x == ts->abs_x_max &&
			  max_y == ts->abs_y_max) || doze_alive);
		if (fw_ok)
			break;
		msleep(6);
	}
	ts->fw_alive_last_status = buf[1];

	{
		unsigned int idle_ms = jiffies_to_msecs(jiffies - READ_ONCE(ts->last_irq_jiffies));
		uint8_t ev[POINT_DATA_LEN + 1 + DUMMY_BYTES] = { 0 };
		int32_t ev_ret = -1;
		int ev_try;
		int sentinel_hits = 0;
		int irq_val = -1;
		bool ev_csum_ok = false;
		const char *stuck_reason = "none";

		if (ts->has_active_touch && fw_ok) {
			irq_val = gpio_is_valid(ts->irq_gpio) ? gpio_get_value(ts->irq_gpio) : -1;
			if (doze_alive) {
				stuck_touch = true;
				stuck_reason = "doze";
			} else {
				/*
				 * R1.239: Read EVENT_BUF_ADDR up to 3x to catch missed rising-edge UP IRQ
				 * or TDDI 0x6243/0x6050 sentinel left behind after internal reset/glitch.
				 */
				bool ev_valid = false;
				bool any_down = false;
				bool fwinfo_echo = false;
				uint8_t k;

				for (ev_try = 0; ev_try < 3; ev_try++) {
					bool is_sentinel;

					memset(ev, 0, sizeof(ev));
					ev_csum_ok = false;
					if (nvt_set_page(ts->mmap->EVENT_BUF_ADDR) >= 0) {
						udelay(200);
						ev_ret = CTP_SPI_READ(ts->client, ev, POINT_DATA_LEN + 1);
					} else {
						ev_ret = -EIO;
					}
					is_sentinel = (ev_ret >= 0 &&
						       ((ev[1] == 0x43 && ev[2] == 0x62 && ev[3] == 0xFF && ev[4] == 0xFF) ||
							(ev[1] == 0x50 && ev[2] == 0x60 && ev[3] == 0xFF && ev[4] == 0xFF) ||
							(ts->expected_pid != 0 &&
							 ev[1] == (uint8_t)(ts->expected_pid & 0xFF) &&
							 ev[2] == (uint8_t)(ts->expected_pid >> 8) &&
							 ev[3] == 0xFF && ev[4] == 0xFF)));
					if (ev_ret >= 0 && !is_sentinel) {
#if POINT_DATA_CHECKSUM
						ev_csum_ok = (POINT_DATA_LEN < POINT_DATA_CHECKSUM_LEN) ||
							     nvt_point_checksum_ok(ev, POINT_DATA_CHECKSUM_LEN);
#else
						ev_csum_ok = true;
#endif
						if (ev_csum_ok) {
							ev_valid = true;
							break;
						}
						if ((uint8_t)(ev[1] + ev[2]) == 0xFF)
							fwinfo_echo = true;
					} else if (is_sentinel) {
						sentinel_hits++;
					}
					if (ev_try < 2)
						msleep(5);
				}

				if (ev_valid) {
					for (k = 0; k < ts->max_touch_num; k++) {
						uint8_t st = ev[k * 6 + 1] & 0x07;
						uint8_t id = ev[k * 6 + 1] >> 3;
						if ((st == 0x01 || st == 0x02) &&
						    id >= 1 && id <= ts->max_touch_num) {
							any_down = true;
							break;
						}
					}
					if (!any_down) {
						stuck_touch = true;
						stuck_reason = "empty";
					}
				} else if (idle_ms >= NVT_FW_STUCK_CHECK_MS &&
					   (sentinel_hits >= 1 || fwinfo_echo || (irq_val == 1 && !ev_csum_ok))) {
					stuck_touch = true;
					stuck_reason = (sentinel_hits >= 1) ? "sentinel_partial" :
						       fwinfo_echo ? "fwinfo_echo" : "irq_idle_nocsum";
				} else if (idle_ms >= NVT_FW_STUCK_FALLBACK_MS) {
					stuck_touch = true;
					stuck_reason = "fallback5s";
				}
			}
		}

		if (fw_ok) {
			ts->fw_alive_fail_cnt = 0;
			/*
			 * R1.229/R1.230/R1.239: NEVER trigger a destructive bootloader/eng reset
			 * on a healthy TDDI MCU. Only release stuck input slots cleanly so shared
			 * LCD VCOM/gamma never glitches into white haze.
			 */
			if (stuck_touch) {
				NVT_LOG("Releasing stuck touch slots (%s, raw=0x%04X, doze=%d, idle=%ums, irq_gpio=%d, ev_ret=%d, ev=%02X%02X%02X%02X%02X%02X, sent=%d, csum=%d)\n",
					stuck_reason, raw_id, doze_alive ? 1 : 0, idle_ms, irq_val,
					ev_ret, ev[1], ev[2], ev[3], ev[4], ev[5], ev[6],
					sentinel_hits, ev_csum_ok ? 1 : 0);
				nvt_release_all_touches_locked();
				atomic_inc(&ts->fw_stuck_rel_cnt);
			}
			/* Always restore EVENT_BUF_ADDR page so next IRQ reads valid touch data */
			nvt_set_page(ts->mmap->EVENT_BUF_ADDR);
			mutex_unlock(&ts->lock);
			goto rearm;
		}
	}


	ts->fw_alive_fail_cnt++;
	if (ts->fw_alive_fail_cnt < 3) {
		mutex_unlock(&ts->lock);
		if (ts->fw_alive_wq && bTouchIsAwake &&
		    !READ_ONCE(nvt_display_suspended))
			queue_delayed_work(ts->fw_alive_wq, &ts->fw_alive_work,
					   msecs_to_jiffies(NVT_FW_ALIVE_RETRY_MS));
		return;
	}

	NVT_ERR("FW alive watchdog triggered after 3x3 failures (ret=%d, raw=0x%04X, xy=%ux%u, max=%ux%u)\n",
		ret, raw_id, buf[3], buf[4], max_x, max_y);
	nvt_irq_enable(false);
	nvt_release_all_touches_locked();

	/* Tier 1: Non-disruptive SW reset first (avoids TDDI LCD white-haze flash) */
	nvt_sw_reset();
	ret = nvt_check_fw_reset_state(RESET_STATE_INIT);
	if (ret == 0) {
		atomic_inc(&ts->fw_soft_rec_cnt);
		NVT_LOG("FW alive soft recovery succeeded\n");
	} else {
		/* Tier 2: Hard fallback ONLY if soft reset failed */
		NVT_ERR("FW alive soft reset failed (%d), escalating to bootloader reset\n", ret);
		nvt_bootloader_reset();
		nvt_boot_ready();
		ret = nvt_check_fw_reset_state(RESET_STATE_REK);
		if (ret != 0) {
			nvt_eng_reset();
			mdelay(5);
			nvt_bootloader_reset();
			nvt_boot_ready();
			ret = nvt_check_fw_reset_state(RESET_STATE_REK);
		}
#if BOOT_UPDATE_FIRMWARE
		if (ret != 0) {
			NVT_ERR("FW alive recovery REK failed (%d), reloading firmware\n", ret);
			if (nvt_update_firmware(BOOT_UPDATE_FIRMWARE_NAME) == 0) {
				nvt_boot_ready();
				ret = nvt_check_fw_reset_state(RESET_STATE_REK);
			}
		}
#endif
		atomic_inc(&ts->fw_hard_rec_cnt);
	}
	nvt_set_page(ts->mmap->EVENT_BUF_ADDR);
	nvt_irq_enable(true);
	atomic_inc(&ts->fw_rec_cnt);
	ts->fw_alive_fail_cnt = 0;
	WRITE_ONCE(ts->last_irq_jiffies, jiffies);
	mutex_unlock(&ts->lock);

	nvt_reapply_touch_modes();

rearm:
	if (ts->fw_alive_wq && bTouchIsAwake && !READ_ONCE(nvt_display_suspended))
		queue_delayed_work(ts->fw_alive_wq, &ts->fw_alive_work,
				   msecs_to_jiffies(ts->has_active_touch ?
						    NVT_FW_STUCK_POLL_MS :
						    NVT_FW_ALIVE_PERIOD_MS));
}

static int nvt_fw_watchdog_proc_show(struct seq_file *m, void *v)
{
	if (!ts)
		return -ENODEV;
	seq_printf(m,
		   "enabled=1 period_ms=%u awake=%u suspended=%u recoveries=%d soft_rec=%d hard_rec=%d stuck_rel=%d fail_cnt=%u last_status=0x%02x active_touch=%u spi_hz=%u pid=0x%04x exp_pid=0x%04x\n",
		   NVT_FW_ALIVE_PERIOD_MS,
		   bTouchIsAwake ? 1 : 0,
		   READ_ONCE(nvt_display_suspended) ? 1 : 0,
		   atomic_read(&ts->fw_rec_cnt),
		   atomic_read(&ts->fw_soft_rec_cnt),
		   atomic_read(&ts->fw_hard_rec_cnt),
		   atomic_read(&ts->fw_stuck_rel_cnt),
		   ts->fw_alive_fail_cnt,
		   ts->fw_alive_last_status,
		   ts->has_active_touch ? 1 : 0,
		   ts->client ? ts->client->max_speed_hz : 0,
		   ts->nvt_pid,
		   ts->expected_pid);
	return 0;
}

static int nvt_fw_watchdog_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, nvt_fw_watchdog_proc_show, NULL);
}

static const struct file_operations nvt_fw_watchdog_fops = {
	.owner = THIS_MODULE,
	.open = nvt_fw_watchdog_proc_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};


#ifdef CONFIG_DRM_MEDIATEK
static int nvt_tp_power_on_reinit(void)
{
	int32_t ret;

	pr_info("%s is called\n", __func__);
	if (!ts)
		return -ENODEV;

	/*
	 * When LCM sends DCS packets or toggles hardware reset on TDDI IC,
	 * touch controller must perform bootloader reset and REK calibration.
	 * Force unconditional reinit under ts->lock via nvt_ts_resume_internal().
	 */
	ret = nvt_ts_resume_internal(&ts->client->dev, true);
	if (ret)
		pr_info("%s is called resume failed %d\n", __func__, ret);

	return ret;
}
#endif


/*******************************************************
Description:
	Novatek touchscreen driver probe function.

return:
	Executive outcomes. 0---succeed. negative---failed
*******************************************************/
struct tag_videolfb {
	u64 fb_base;
	u32 islcmfound;
	u32 fps;
	u32 vram;
	char lcmname[1];
};

static int32_t nvt_ts_probe(struct spi_device *client)
{
	int32_t ret = 0;
	struct device_node *lcm_name;
	struct tag_videolfb *videolfb_tag = NULL;
	unsigned long size = 0;
	char firmware_name_jdi[] = "novatek_ts_fw_jdi.bin";
	char firmware_name_tm[] = "novatek_ts_fw_tm.bin";
	char firmware_name[] = "novatek_ts_fw.bin";
#if ((TOUCH_KEY_NUM > 0) || WAKEUP_GESTURE)
	int32_t retry = 0;
#endif

#ifdef CONFIG_DRM_MEDIATEK
	void **retval = NULL;
#endif


	NVT_LOG("start\n");

	ts = kzalloc(sizeof(struct nvt_ts_data), GFP_KERNEL);
	if (ts == NULL) {
		NVT_ERR("failed to allocated memory for nvt ts data\n");
		return -ENOMEM;
	}

	ts->xbuf = (uint8_t *) kzalloc((NVT_TRANSFER_LEN + 1), GFP_KERNEL);
	if (ts->xbuf == NULL) {
		NVT_ERR("kzalloc for xbuf failed!\n");
		if (ts) {
			kfree(ts);
			ts = NULL;
		}
		return -ENOMEM;
	}

	ts->client = client;
	spi_set_drvdata(client, ts);

	//---prepare for spi parameter---
	if (ts->client->master->flags & SPI_MASTER_HALF_DUPLEX) {
		NVT_ERR("Full duplex not supported by master\n");
		ret = -EIO;
		goto err_ckeck_full_duplex;
	}
	ts->client->bits_per_word = 8;
	ts->client->mode = SPI_MODE_0;

#ifdef CONFIG_MTK_SPI
	/* old usage of MTK spi API */
	memcpy(&ts->spi_ctrl, &spi_ctrdata, sizeof(struct mt_chip_conf));
	ts->client->controller_data = (void *)&ts->spi_ctrl;
#endif

#ifdef CONFIG_SPI_MT65XX
	/* new usage of MTK spi API */
	memcpy(&ts->spi_ctrl, &spi_ctrdata, sizeof(struct mtk_chip_config));
	ts->client->controller_data = (void *)&ts->spi_ctrl;
#endif

	if (ts->client->max_speed_hz == 0 || ts->client->max_speed_hz > NVT_SPI_SPEED_MAX)
		ts->client->max_speed_hz = NVT_SPI_SPEED_MAX;

	ret = spi_setup(ts->client);
	if (ret < 0) {
		NVT_ERR("Failed to perform SPI setup\n");
		goto err_spi_setup;
	}

	ts->spi_max_hz_req = ts->client->max_speed_hz;
	ts->game_mode_enabled = true;
	ts->hopping_fix_freq = false;
	ts->has_jitter_level = true;
	ts->jitter_level = 0x00;
	ts->has_smooth_level = true;
	ts->smooth_level = 0x00;
	ts->last_cmd_ret = 0;
	ts->micro_gain = (sol_touch_gain_boot >= 0) ?
		(uint8_t)sol_touch_gain_boot : NVT_MICRO_GAIN_DEFAULT;
	ts->edge_guard_px = (sol_edge_guard_boot >= 0) ?
		(uint16_t)sol_edge_guard_boot : NVT_EDGE_GUARD_DEFAULT;
	ts->irq_big_cores = true;
	ts->spi_ctrl_irq = -1;
	if (client->controller && client->controller->dev.parent &&
	    client->controller->dev.parent->bus == &platform_bus_type) {
		struct platform_device *spi_pdev =
			to_platform_device(client->controller->dev.parent);
		int sirq = platform_get_irq(spi_pdev, 0);

		if (sirq > 0)
			ts->spi_ctrl_irq = sirq;
	}
	ts->touch_qos_active = false;
	ts->dt_us_min = U32_MAX;

	NVT_LOG("mode=%d, max_speed_hz=%d\n", ts->client->mode, ts->client->max_speed_hz);

	//---parse dts---
	ret = nvt_parse_dt(&client->dev);
	if (ret) {
		NVT_ERR("parse dt error\n");
		goto err_spi_setup;
	}
	//---request and config GPIOs---
	ret = nvt_gpio_config(ts);
	if (ret) {
		NVT_ERR("gpio config error!\n");
		goto err_gpio_config_failed;
	}

	/* get pinctrl handler with multi-level fallback */
	nt36672_pinctrl = devm_pinctrl_get(&ts->client->dev);
	if (IS_ERR_OR_NULL(nt36672_pinctrl) && ts->client->controller)
		nt36672_pinctrl = devm_pinctrl_get(&ts->client->controller->dev);
	if (IS_ERR_OR_NULL(nt36672_pinctrl) && ts->client->controller && ts->client->controller->dev.parent)
		nt36672_pinctrl = devm_pinctrl_get(ts->client->controller->dev.parent);

	if (!IS_ERR_OR_NULL(nt36672_pinctrl)) {
		nt36672_spi_mode_default = pinctrl_lookup_state(
					nt36672_pinctrl, PINCTRL_STATE_SPI_DEFAULT);
		if (!IS_ERR_OR_NULL(nt36672_spi_mode_default)) {
			ret = pinctrl_select_state(nt36672_pinctrl,
						nt36672_spi_mode_default);
			if (ret < 0)
				NVT_ERR("Failed to select default pinstate, r:%d\n", ret);
			else
				NVT_LOG("Selected default pinstate: %s\n", PINCTRL_STATE_SPI_DEFAULT);
		} else {
			NVT_ERR("Pinctrl state %s not found (non-fatal)\n", PINCTRL_STATE_SPI_DEFAULT);
		}
	} else {
		NVT_LOG("Pinctrl handler not available, relying on spi master pins\n");
		nt36672_pinctrl = NULL;
	}

	mutex_init(&ts->lock);
	mutex_init(&ts->xbuf_lock);
	pm_qos_add_request(&ts->touch_qos, PM_QOS_CPU_DMA_LATENCY, PM_QOS_DEFAULT_VALUE);

	//---eng reset before TP_RESX high
	nvt_eng_reset();

#if NVT_TOUCH_SUPPORT_HW_RST
	gpio_set_value(ts->reset_gpio, 1);
#endif

	// need >=25ms delay after POR(power on reset) at HZ=1000
	msleep(25);

	//---check chip version trim (Virtues R1.034: -EPROBE_DEFER on cold-boot LCM/SPI race)---
	ret = nvt_ts_check_chip_ver_trim();
	if (ret) {
		static int nvt_probe_defer_cnt;
		if (nvt_probe_defer_cnt < 6) {
			nvt_probe_defer_cnt++;
			NVT_ERR("chip not ready yet, deferring probe (%d/6)\n", nvt_probe_defer_cnt);
			ret = -EPROBE_DEFER;
		} else {
			NVT_ERR("chip is not identified after retries\n");
			ret = -EINVAL;
		}
		goto err_chipvertrim_failed;
	}

	/*
	 * nvt_ts_check_chip_ver_trim() leaves IC in ROM bootloader mode.
	 * Immediately issue nvt_boot_ready() to boot the IC into normal touch runtime (RESET_STATE_REK).
	 */
	nvt_boot_ready();
	nvt_check_fw_reset_state(RESET_STATE_REK);

	ts->abs_x_max = TOUCH_DEFAULT_MAX_WIDTH;
	ts->abs_y_max = TOUCH_DEFAULT_MAX_HEIGHT;

	//---allocate input device---
	ts->input_dev = input_allocate_device();
	if (ts->input_dev == NULL) {
		NVT_ERR("allocate input device failed\n");
		ret = -ENOMEM;
		goto err_input_dev_alloc_failed;
	}

	ts->max_touch_num = TOUCH_MAX_FINGER_NUM;

#if TOUCH_KEY_NUM > 0
	ts->max_button_num = TOUCH_KEY_NUM;
#endif

	ts->int_trigger_type = INT_TRIGGER_TYPE;


	//---set input device info.---
	ts->input_dev->evbit[0] = BIT_MASK(EV_SYN) | BIT_MASK(EV_KEY) | BIT_MASK(EV_ABS);
	ts->input_dev->keybit[BIT_WORD(BTN_TOUCH)] = BIT_MASK(BTN_TOUCH);
	ts->input_dev->propbit[0] = BIT(INPUT_PROP_DIRECT);

#if MT_PROTOCOL_B
	input_mt_init_slots(ts->input_dev, ts->max_touch_num, 0);
#endif

	input_set_abs_params(ts->input_dev, ABS_MT_PRESSURE, 0, 1000, 0, 0);	//pressure = 1000
	input_set_abs_params(ts->input_dev, ABS_PRESSURE, 0, 255, 0, 0);

#if TOUCH_MAX_FINGER_NUM > 1
	input_set_abs_params(ts->input_dev, ABS_MT_TOUCH_MAJOR, 0, 100, 0, 0);	//area = 100
	input_set_abs_params(ts->input_dev, ABS_MT_TOUCH_MINOR, 0, 100, 0, 0);

	input_set_abs_params(ts->input_dev, ABS_MT_POSITION_X, 0, ts->abs_x_max, 0, 0);
	input_set_abs_params(ts->input_dev, ABS_MT_POSITION_Y, 0, ts->abs_y_max, 0, 0);
	input_set_abs_params(ts->input_dev, ABS_X, 0, ts->abs_x_max, 0, 0);
	input_set_abs_params(ts->input_dev, ABS_Y, 0, ts->abs_y_max, 0, 0);
	input_abs_set_res(ts->input_dev, ABS_X, ts->abs_x_max);
	input_abs_set_res(ts->input_dev, ABS_Y, ts->abs_y_max);
#if MT_PROTOCOL_B
	// no need to set ABS_MT_TRACKING_ID, input_mt_init_slots() already set it
#else
	input_set_abs_params(ts->input_dev, ABS_MT_TRACKING_ID, 0, ts->max_touch_num, 0, 0);
#endif				//MT_PROTOCOL_B
#endif				//TOUCH_MAX_FINGER_NUM > 1

#if TOUCH_KEY_NUM > 0
	for (retry = 0; retry < ts->max_button_num; retry++) {
		input_set_capability(ts->input_dev, EV_KEY, touch_key_array[retry]);
	}
#endif

#if WAKEUP_GESTURE
	for (retry = 0; retry < (sizeof(gesture_key_array) / sizeof(gesture_key_array[0])); retry++) {
		input_set_capability(ts->input_dev, EV_KEY, gesture_key_array[retry]);
	}
	input_set_capability(ts->input_dev, EV_KEY, KEY_WAKEUP);
#endif

	sprintf(ts->phys, "");
	ts->input_dev->name = NVT_TS_NAME;
	ts->input_dev->phys = "";
	ts->input_dev->id.bustype = 0;
	ts->input_dev->id.vendor = 0x0000;
	ts->input_dev->id.product = 0x0000;
	ts->input_dev->id.version = 0x0000;

	//---register input device---
	ret = input_register_device(ts->input_dev);
	if (ret) {
		NVT_ERR("register input device (%s) failed. ret=%d\n", ts->input_dev->name, ret);
		goto err_input_register_device_failed;
	}
	//---set int-pin & request irq---
	if (!client->irq && gpio_is_valid(ts->irq_gpio))
		client->irq = gpio_to_irq(ts->irq_gpio);
	if (client->irq <= 0)
		client->irq = 35;
	if (client->irq > 0) {
		NVT_LOG("int_trigger_type=%d, client->irq=%d\n", ts->int_trigger_type, client->irq);
		ts->irq_enabled = true;
		ret = request_threaded_irq(client->irq, NULL, nvt_ts_work_func,
					   ts->int_trigger_type | IRQF_ONESHOT, NVT_SPI_NAME, ts);
		if (ret != 0) {
			NVT_ERR("request irq failed. ret=%d\n", ret);
			goto err_int_request_failed;
		} else {
			nvt_set_irq_big_cores(true);
			nvt_irq_enable(false);
			NVT_LOG("request irq %d (spi_irq=%d) pinned to big cores\n",
				client->irq, ts->spi_ctrl_irq);
		}
	}
#if WAKEUP_GESTURE
	device_init_wakeup(&ts->input_dev->dev, 1);
	device_init_wakeup(&ts->client->dev, 1);
#endif

#if BOOT_UPDATE_FIRMWARE
	NVT_LOG("start to parse lcm name\n");
	strncpy(novatek_firmware, firmware_name, sizeof(firmware_name));
	lcm_name = of_find_node_by_path("/chosen");
	if (lcm_name) {
		videolfb_tag = (struct tag_videolfb *)of_get_property(lcm_name, "atag,videolfb", (int *)&size);
		if (videolfb_tag) {
			NVT_LOG("read lcm name : %s\n", videolfb_tag->lcmname);

#if defined(CONFIG_TOUCH_FW_MP_ONE)
			if (strcmp("nt36672c_fhdp_dsi_vdo_auo_cphy_90hz_jdi_lcm_drv", videolfb_tag->lcmname) == 0 ||
			    strcmp("nt36672c_fhdp_dsi_vdo_auo_cphy_90hz_jdi_hfp_lcm_drv", videolfb_tag->lcmname) == 0)
				strncpy(novatek_firmware, firmware_name_jdi, sizeof(firmware_name_jdi));
			else if (strcmp("nt36672c_fhdp_dsi_vdo_auo_cphy_90hz_tianma_lcm_drv", videolfb_tag->lcmname) == 0)
				strncpy(novatek_firmware, firmware_name_tm, sizeof(firmware_name_tm));
			else
				strncpy(novatek_firmware, firmware_name, sizeof(firmware_name));
#else
			if (strcmp("nt36672c_fhdp_dsi_vdo_90hz_jdi_rt4801_lcm_drv", videolfb_tag->lcmname) == 0 ||
			    strcmp("nt36672c_fhdp_dsi_vdo_cphy_90hz_jdi_rt4801_lcm_drv", videolfb_tag->lcmname) == 0 ||
			    strcmp("nt36672c_fhdp_dsi_vdo_cphy_90hz_jdi_rt4801_hfp_lcm_drv", videolfb_tag->lcmname) == 0)
				strncpy(novatek_firmware, firmware_name_jdi, sizeof(firmware_name_jdi));
			else if (strcmp("nt36672c_fhdp_dsi_vdo_cphy_90hz_tianma_rt4801_lcm_drv", videolfb_tag->lcmname) == 0 ||
				 strcmp("nt36672c_fhdp_dsi_vdo_cphy_90hz_tianma_rt4801_hfp_lcm_drv", videolfb_tag->lcmname) == 0)
				strncpy(novatek_firmware, firmware_name_tm, sizeof(firmware_name_tm));
			else
				strncpy(novatek_firmware, firmware_name, sizeof(firmware_name));
#endif
		} else {
			NVT_LOG("videolfb_tag not found, using default fw: %s\n", novatek_firmware);
		}

		NVT_LOG("nt36672c touch fw name : %s\n", BOOT_UPDATE_FIRMWARE_NAME);
	} else {
		NVT_ERR("Can't find node: chosen in dts\n");
	}
	
	nvt_fwu_worker = kthread_create_worker(0, "nvt_fwu_worker");
	if (!nvt_fwu_worker) {
		NVT_ERR("nvt_fwu_worker create kthread failed\n");
		ret = -ENOMEM;
		goto err_create_nvt_fwu_wq_failed;
	}
	kthread_init_delayed_work(&ts->nvt_fwu_dw, Boot_Update_Firmware);
	kthread_queue_delayed_work(nvt_fwu_worker, &ts->nvt_fwu_dw, msecs_to_jiffies(3000));
	NVT_LOG("start kthread_queue_delayed_work nt36672c\n");
#endif

	NVT_LOG("NVT_TOUCH_ESD_PROTECT is %d\n", NVT_TOUCH_ESD_PROTECT);
#if NVT_TOUCH_ESD_PROTECT
	INIT_DELAYED_WORK(&nvt_esd_check_work, nvt_esd_check_func);
	nvt_esd_check_wq = alloc_workqueue("nvt_esd_check_wq", WQ_MEM_RECLAIM, 1);
	if (!nvt_esd_check_wq) {
		NVT_ERR("nvt_esd_check_wq create workqueue failed\n");
		ret = -ENOMEM;
		goto err_create_nvt_esd_check_wq_failed;
	}
	queue_delayed_work(nvt_esd_check_wq, &nvt_esd_check_work,
			   msecs_to_jiffies(NVT_TOUCH_ESD_CHECK_PERIOD));
#endif				/* #if NVT_TOUCH_ESD_PROTECT */

	atomic_set(&ts->fw_rec_cnt, 0);
	atomic_set(&ts->fw_soft_rec_cnt, 0);
	atomic_set(&ts->fw_hard_rec_cnt, 0);
	atomic_set(&ts->fw_stuck_rel_cnt, 0);
	ts->fw_alive_fail_cnt = 0;
	ts->fw_alive_last_status = 0;
	ts->has_active_touch = false;
	WRITE_ONCE(ts->last_irq_jiffies, jiffies);
	INIT_DELAYED_WORK(&ts->fw_alive_work, nvt_fw_alive_work_func);
	ts->fw_alive_wq = create_singlethread_workqueue("nvt_fw_alive_wq");
	if (!ts->fw_alive_wq)
		NVT_ERR("create nvt_fw_alive_wq failed\n");
	ts->fw_watchdog_proc = proc_create("nvt_fw_watchdog", 0444, NULL, &nvt_fw_watchdog_fops);
	if (!ts->fw_watchdog_proc)
		NVT_ERR("create /proc/nvt_fw_watchdog failed\n");

	//---set device node---
#if NVT_TOUCH_PROC
	ret = nvt_flash_proc_init();
	if (ret != 0) {
		NVT_ERR("nvt flash proc init failed. ret=%d\n", ret);
		goto err_flash_proc_init_failed;
	}
#endif

#if NVT_TOUCH_EXT_PROC
	ret = nvt_extra_proc_init();
	if (ret != 0) {
		NVT_ERR("nvt extra proc init failed. ret=%d\n", ret);
		goto err_extra_proc_init_failed;
	}
#endif

#if NVT_TOUCH_MP
	ret = nvt_mp_proc_init();
	if (ret != 0) {
		NVT_ERR("nvt mp proc init failed. ret=%d\n", ret);
		goto err_mp_proc_init_failed;
	}
#endif

#if defined(CONFIG_FB)
#ifdef _MSM_DRM_NOTIFY_H_
	ts->drm_notif.notifier_call = nvt_drm_notifier_callback;
	ret = msm_drm_register_client(&ts->drm_notif);
	if (ret) {
		NVT_ERR("register drm_notifier failed. ret=%d\n", ret);
		goto err_register_drm_notif_failed;
	}
#else
	ts->fb_notif.notifier_call = nvt_fb_notifier_callback;
	ret = fb_register_client(&ts->fb_notif);
	if (ret) {
		NVT_ERR("register fb_notifier failed. ret=%d\n", ret);
		goto err_register_fb_notif_failed;
	}
#endif
#elif defined(CONFIG_HAS_EARLYSUSPEND)
	ts->early_suspend.level = EARLY_SUSPEND_LEVEL_BLANK_SCREEN + 1;
	ts->early_suspend.suspend = nvt_ts_early_suspend;
	ts->early_suspend.resume = nvt_ts_late_resume;
	ret = register_early_suspend(&ts->early_suspend);
	if (ret) {
		NVT_ERR("register early suspend failed. ret=%d\n", ret);
		goto err_register_early_suspend_failed;
	}
#endif

	bTouchIsAwake = 1;
	NVT_LOG("end\n");

#ifdef CONFIG_DRM_MEDIATEK
	pr_info("%s, disp notifier register func!\n", __func__);
	if (mtk_panel_tch_handle_init()) {
		retval = mtk_panel_tch_handle_init();
		*retval = (void *)nvt_tp_power_on_reinit;
	}
	/* Ensure touch is awake, calibrated and armed at cold boot since continuous splash bypasses lcm_prepare */
	nvt_tp_power_on_reinit();
#else
	bTouchIsAwake = 1;
	nvt_irq_enable(true);
	if (ts->fw_alive_wq)
		mod_delayed_work(ts->fw_alive_wq, &ts->fw_alive_work,
				 msecs_to_jiffies(NVT_FW_ALIVE_PERIOD_MS));
#endif

	return 0;

#if defined(CONFIG_FB)
#ifdef _MSM_DRM_NOTIFY_H_
	if (msm_drm_unregister_client(&ts->drm_notif))
		NVT_ERR("Error occurred while unregistering drm_notifier.\n");
err_register_drm_notif_failed:
#else
	if (fb_unregister_client(&ts->fb_notif))
		NVT_ERR("Error occurred while unregistering fb_notifier.\n");
err_register_fb_notif_failed:
#endif
#elif defined(CONFIG_HAS_EARLYSUSPEND)
	unregister_early_suspend(&ts->early_suspend);
err_register_early_suspend_failed:
#endif
#if NVT_TOUCH_MP
	nvt_mp_proc_deinit();
err_mp_proc_init_failed:
#endif
#if NVT_TOUCH_EXT_PROC
	nvt_extra_proc_deinit();
err_extra_proc_init_failed:
#endif
#if NVT_TOUCH_PROC
	nvt_flash_proc_deinit();
err_flash_proc_init_failed:
#endif
#if NVT_TOUCH_ESD_PROTECT
	if (nvt_esd_check_wq) {
		cancel_delayed_work_sync(&nvt_esd_check_work);
		destroy_workqueue(nvt_esd_check_wq);
		nvt_esd_check_wq = NULL;
	}
err_create_nvt_esd_check_wq_failed:
#endif
#if BOOT_UPDATE_FIRMWARE
	if (nvt_fwu_worker) {
		kthread_cancel_delayed_work_sync(&ts->nvt_fwu_dw);
		kthread_destroy_worker(nvt_fwu_worker);
		NVT_LOG("kthread_destroy_worker err_create nt36672c\n");
		nvt_fwu_worker = NULL;
	}
err_create_nvt_fwu_wq_failed:
#endif
#if WAKEUP_GESTURE
	device_init_wakeup(&ts->input_dev->dev, 0);
#endif
	free_irq(client->irq, ts);
err_int_request_failed:
	input_unregister_device(ts->input_dev);
	ts->input_dev = NULL;
err_input_register_device_failed:
	if (ts->input_dev) {
		input_free_device(ts->input_dev);
		ts->input_dev = NULL;
	}
err_input_dev_alloc_failed:
err_chipvertrim_failed:
	nvt_update_touch_qos(false);
	pm_qos_remove_request(&ts->touch_qos);
	mutex_destroy(&ts->xbuf_lock);
	mutex_destroy(&ts->lock);
	nvt_gpio_deconfig(ts);
err_gpio_config_failed:
err_pinctrl_failed:
	if (nt36672_pinctrl && !IS_ERR(nt36672_pinctrl)) {
		pinctrl_put(nt36672_pinctrl);
		nt36672_pinctrl = NULL;
	}
err_spi_setup:
err_ckeck_full_duplex:
	spi_set_drvdata(client, NULL);
	if (ts) {
		kfree(ts);
		ts = NULL;
	}
	return ret;
}

/*******************************************************
Description:
	Novatek touchscreen driver release function.

return:
	Executive outcomes. 0---succeed.
*******************************************************/
static int32_t nvt_ts_remove(struct spi_device *client)
{
	NVT_LOG("Removing driver...\n");

#if defined(CONFIG_FB)
#ifdef _MSM_DRM_NOTIFY_H_
	if (msm_drm_unregister_client(&ts->drm_notif))
		NVT_ERR("Error occurred while unregistering drm_notifier.\n");
#else
	if (fb_unregister_client(&ts->fb_notif))
		NVT_ERR("Error occurred while unregistering fb_notifier.\n");
#endif
#elif defined(CONFIG_HAS_EARLYSUSPEND)
	unregister_early_suspend(&ts->early_suspend);
#endif

#if NVT_TOUCH_MP
	nvt_mp_proc_deinit();
#endif
#if NVT_TOUCH_EXT_PROC
	nvt_extra_proc_deinit();
#endif
#if NVT_TOUCH_PROC
	nvt_flash_proc_deinit();
#endif

#if NVT_TOUCH_ESD_PROTECT
	if (nvt_esd_check_wq) {
		cancel_delayed_work_sync(&nvt_esd_check_work);
		nvt_esd_check_enable(false);
		destroy_workqueue(nvt_esd_check_wq);
		nvt_esd_check_wq = NULL;
	}
#endif
	if (ts->fw_watchdog_proc) {
		remove_proc_entry("nvt_fw_watchdog", NULL);
		ts->fw_watchdog_proc = NULL;
	}
	if (ts->fw_alive_wq) {
		cancel_delayed_work_sync(&ts->fw_alive_work);
		destroy_workqueue(ts->fw_alive_wq);
		ts->fw_alive_wq = NULL;
	}

#if BOOT_UPDATE_FIRMWARE
	if (nvt_fwu_worker) {
		kthread_cancel_delayed_work_sync(&ts->nvt_fwu_dw);
		kthread_destroy_worker(nvt_fwu_worker);
		NVT_LOG("kthread_destroy_worker remove nt36672c\n");
		nvt_fwu_worker = NULL;
	}
#endif

#if WAKEUP_GESTURE
	device_init_wakeup(&ts->input_dev->dev, 0);
#endif

	nvt_irq_enable(false);
	if (client->irq > 0)
		irq_set_affinity_hint(client->irq, NULL);
	if (ts->spi_ctrl_irq > 0)
		irq_set_affinity_hint(ts->spi_ctrl_irq, NULL);
	free_irq(client->irq, ts);

	nvt_update_touch_qos(false);
	pm_qos_remove_request(&ts->touch_qos);
	mutex_destroy(&ts->xbuf_lock);
	mutex_destroy(&ts->lock);

	nvt_gpio_deconfig(ts);

	if (ts->input_dev) {
		input_unregister_device(ts->input_dev);
		ts->input_dev = NULL;
	}

	spi_set_drvdata(client, NULL);

	if (ts) {
		kfree(ts);
		ts = NULL;
	}

	return 0;
}

static void nvt_ts_shutdown(struct spi_device *client)
{
	NVT_LOG("Shutdown driver...\n");

	nvt_irq_enable(false);

#if defined(CONFIG_FB)
#ifdef _MSM_DRM_NOTIFY_H_
	if (msm_drm_unregister_client(&ts->drm_notif))
		NVT_ERR("Error occurred while unregistering drm_notifier.\n");
#else
	if (fb_unregister_client(&ts->fb_notif))
		NVT_ERR("Error occurred while unregistering fb_notifier.\n");
#endif
#elif defined(CONFIG_HAS_EARLYSUSPEND)
	unregister_early_suspend(&ts->early_suspend);
#endif

#if NVT_TOUCH_MP
	nvt_mp_proc_deinit();
#endif
#if NVT_TOUCH_EXT_PROC
	nvt_extra_proc_deinit();
#endif
#if NVT_TOUCH_PROC
	nvt_flash_proc_deinit();
#endif

#if NVT_TOUCH_ESD_PROTECT
	if (nvt_esd_check_wq) {
		cancel_delayed_work_sync(&nvt_esd_check_work);
		nvt_esd_check_enable(false);
		destroy_workqueue(nvt_esd_check_wq);
		nvt_esd_check_wq = NULL;
	}
#endif
	if (ts->fw_watchdog_proc) {
		remove_proc_entry("nvt_fw_watchdog", NULL);
		ts->fw_watchdog_proc = NULL;
	}
	if (ts->fw_alive_wq) {
		cancel_delayed_work_sync(&ts->fw_alive_work);
		destroy_workqueue(ts->fw_alive_wq);
		ts->fw_alive_wq = NULL;
	}

#if BOOT_UPDATE_FIRMWARE
	if (nvt_fwu_worker) {
		kthread_cancel_delayed_work_sync(&ts->nvt_fwu_dw);
		kthread_destroy_worker(nvt_fwu_worker);
		NVT_LOG("kthread_destroy_worker shutdown nt36672c\n");
		nvt_fwu_worker = NULL;
	}

#endif

#if WAKEUP_GESTURE
	device_init_wakeup(&ts->input_dev->dev, 0);
#endif
}

/*******************************************************
Description:
	Novatek touchscreen driver suspend function.

return:
	Executive outcomes. 0---succeed.
*******************************************************/
static int32_t nvt_ts_suspend(struct device *dev)
{
	uint8_t buf[4] = { 0 };
#if MT_PROTOCOL_B
	uint32_t i = 0;
#endif

	if (!bTouchIsAwake && READ_ONCE(nvt_display_suspended)) {
		NVT_LOG("Touch is already suspend\n");
		return 0;
	}
#if WAKEUP_GESTURE
	if (!atomic_read(&nvt_dt2w_enabled))
		nvt_irq_enable(false);
#else
	nvt_irq_enable(false);
#endif

#if NVT_TOUCH_ESD_PROTECT
	NVT_LOG("cancel delayed work sync\n");
	cancel_delayed_work_sync(&nvt_esd_check_work);
	nvt_esd_check_enable(false);
#endif				/* #if NVT_TOUCH_ESD_PROTECT */
	if (ts->fw_alive_wq)
		cancel_delayed_work_sync(&ts->fw_alive_work);

	mutex_lock(&ts->lock);

	if (!bTouchIsAwake && READ_ONCE(nvt_display_suspended)) {
		mutex_unlock(&ts->lock);
		NVT_LOG("Touch is already suspend\n");
		return 0;
	}

	NVT_LOG("start\n");

	WRITE_ONCE(nvt_display_suspended, true);
	bTouchIsAwake = 0;
	nvt_update_touch_qos(false);
	nvt_reset_micro_slots();
	ts->has_active_touch = false;

#if WAKEUP_GESTURE
	if (atomic_read(&nvt_dt2w_enabled)) {
		//---write command to enter "wakeup gesture mode"---
		buf[0] = EVENT_MAP_HOST_CMD;
		buf[1] = 0x13;
		CTP_SPI_WRITE(ts->client, buf, 2);

		if (!nvt_irq_wake_enabled) {
			enable_irq_wake(ts->client->irq);
			nvt_irq_wake_enabled = true;
		}

		NVT_LOG("Enabled touch wakeup gesture\n");
	} else {
		if (nvt_irq_wake_enabled) {
			disable_irq_wake(ts->client->irq);
			nvt_irq_wake_enabled = false;
		}
		//---write command to enter "deep sleep mode"---
		buf[0] = EVENT_MAP_HOST_CMD;
		buf[1] = 0x11;
		CTP_SPI_WRITE(ts->client, buf, 2);

		NVT_LOG("DT2W disabled, entered touch deep sleep\n");
	}

#else				// WAKEUP_GESTURE
	//---write command to enter "deep sleep mode"---
	buf[0] = EVENT_MAP_HOST_CMD;
	buf[1] = 0x11;
	CTP_SPI_WRITE(ts->client, buf, 2);
#endif				// WAKEUP_GESTURE

	mutex_unlock(&ts->lock);

	/* release all touches */
#if MT_PROTOCOL_B
	for (i = 0; i < ts->max_touch_num; i++) {
		input_mt_slot(ts->input_dev, i);
		input_report_abs(ts->input_dev, ABS_MT_TOUCH_MAJOR, 0);
		input_report_abs(ts->input_dev, ABS_MT_PRESSURE, 0);
		input_mt_report_slot_state(ts->input_dev, MT_TOOL_FINGER, 0);
	}
#endif
	input_report_key(ts->input_dev, BTN_TOUCH, 0);
#if !MT_PROTOCOL_B
	input_mt_sync(ts->input_dev);
#endif
	input_sync(ts->input_dev);

	msleep(50);

	NVT_LOG("end\n");

	return 0;
}

/*******************************************************
Description:
	Novatek touchscreen driver resume function.

return:
	Executive outcomes. 0---succeed.
*******************************************************/
static int32_t nvt_ts_resume_internal(struct device *dev, bool force_reinit)
{
	int32_t ret;

	mutex_lock(&ts->lock);

	WRITE_ONCE(nvt_display_suspended, false);

	if (!force_reinit && bTouchIsAwake) {
		mutex_unlock(&ts->lock);
		NVT_LOG("Touch is already resume\n");
		return 0;
	}

	NVT_LOG("start\n");

#if WAKEUP_GESTURE
	if (nvt_irq_wake_enabled) {
		disable_irq_wake(ts->client->irq);
		nvt_irq_wake_enabled = false;
	}
#endif

	// please make sure display reset(RESX) sequence and mipi dsi cmds sent before this
#if NVT_TOUCH_SUPPORT_HW_RST
	gpio_set_value(ts->reset_gpio, 1);
#endif
	nvt_bootloader_reset();
	nvt_boot_ready();
	ret = nvt_check_fw_reset_state(RESET_STATE_REK);
	if (ret != 0) {
		NVT_ERR("nvt_ts_resume: RESET_STATE_REK failed (%d), retrying eng+bootloader reset\n", ret);
		nvt_eng_reset();
		mdelay(5);
		nvt_bootloader_reset();
		nvt_boot_ready();
		ret = nvt_check_fw_reset_state(RESET_STATE_REK);
#if BOOT_UPDATE_FIRMWARE
		if (ret != 0 && ts->fw_ver > 0) {
			NVT_ERR("nvt_ts_resume: REK retry failed (%d), reloading firmware\n", ret);
			if (nvt_update_firmware(BOOT_UPDATE_FIRMWARE_NAME) == 0) {
				nvt_boot_ready();
				ret = nvt_check_fw_reset_state(RESET_STATE_REK);
			}
		}
#endif
	}

	/* Always ensure IRQ is re-armed on resume */
	nvt_irq_enable(true);

#if NVT_TOUCH_ESD_PROTECT
	nvt_esd_check_enable(false);
	queue_delayed_work(nvt_esd_check_wq, &nvt_esd_check_work,
			   msecs_to_jiffies(NVT_TOUCH_ESD_CHECK_PERIOD));
#endif				/* #if NVT_TOUCH_ESD_PROTECT */

	bTouchIsAwake = 1;
	ts->fw_alive_fail_cnt = 0;
	ts->has_active_touch = false;
	WRITE_ONCE(ts->last_irq_jiffies, jiffies);

	mutex_unlock(&ts->lock);

	nvt_reapply_touch_modes();

	if (ts->fw_alive_wq && !READ_ONCE(nvt_display_suspended))
		mod_delayed_work(ts->fw_alive_wq, &ts->fw_alive_work,
				 msecs_to_jiffies(ts->fw_ver == 0 ? 5000 : NVT_FW_ALIVE_PERIOD_MS));

	NVT_LOG("end\n");

	return ret;
}

static int32_t nvt_ts_resume(struct device *dev)
{
	return nvt_ts_resume_internal(dev, false);
}


#if defined(CONFIG_FB)
#ifdef _MSM_DRM_NOTIFY_H_
static int nvt_drm_notifier_callback(struct notifier_block *self, unsigned long event, void *data)
{
	struct msm_drm_notifier *evdata = data;
	int *blank;
	struct nvt_ts_data *ts = container_of(self, struct nvt_ts_data, drm_notif);

	if (!evdata || (evdata->id != 0))
		return 0;

	if (evdata->data && ts) {
		blank = evdata->data;
		if (event == MSM_DRM_EARLY_EVENT_BLANK) {
			if (*blank == MSM_DRM_BLANK_POWERDOWN) {
				NVT_LOG("event=%lu, *blank=%d\n", event, *blank);
				nvt_ts_suspend(&ts->client->dev);
			}
		} else if (event == MSM_DRM_EVENT_BLANK) {
			if (*blank == MSM_DRM_BLANK_UNBLANK) {
				NVT_LOG("event=%lu, *blank=%d\n", event, *blank);
				nvt_ts_resume(&ts->client->dev);
			}
		}
	}

	return 0;
}
#else
static int nvt_fb_notifier_callback(struct notifier_block *self, unsigned long event, void *data)
{
	struct fb_event *evdata = data;
	int *blank;
	struct nvt_ts_data *ts = container_of(self, struct nvt_ts_data, fb_notif);

	if (evdata && evdata->data && event == FB_EARLY_EVENT_BLANK) {
		blank = evdata->data;
		if (*blank == FB_BLANK_POWERDOWN) {
			NVT_LOG("event=%lu, *blank=%d\n", event, *blank);
			nvt_ts_suspend(&ts->client->dev);
		}
	} else if (evdata && evdata->data && event == FB_EVENT_BLANK) {
		blank = evdata->data;
		if (*blank == FB_BLANK_UNBLANK) {
			NVT_LOG("event=%lu, *blank=%d\n", event, *blank);
			nvt_ts_resume(&ts->client->dev);
		}
	}

	return 0;
}
#endif
#elif defined(CONFIG_HAS_EARLYSUSPEND)
/*******************************************************
Description:
	Novatek touchscreen driver early suspend function.

return:
	n.a.
*******************************************************/
static void nvt_ts_early_suspend(struct early_suspend *h)
{
	nvt_ts_suspend(ts->client, PMSG_SUSPEND);
}

/*******************************************************
Description:
	Novatek touchscreen driver late resume function.

return:
	n.a.
*******************************************************/
static void nvt_ts_late_resume(struct early_suspend *h)
{
	nvt_ts_resume(ts->client);
}
#endif

static const struct spi_device_id nvt_ts_id[] = {
	{NVT_SPI_NAME, 0},
	{}
};

#ifdef CONFIG_OF
static const struct of_device_id nvt_match_table[] = {
	{.compatible = "novatek,NVT-ts-spi",},
	{},
};
#endif

static struct spi_driver nvt_spi_driver = {
	.probe = nvt_ts_probe,
	.remove = nvt_ts_remove,
	.shutdown = nvt_ts_shutdown,
	.id_table = nvt_ts_id,
	.driver = {
		   .name = NVT_SPI_NAME,
		   .owner = THIS_MODULE,
#ifdef CONFIG_OF
		   .of_match_table = nvt_match_table,
#endif
		   },
};

/*******************************************************
Description:
	Driver Install function.

return:
	Executive Outcomes. 0---succeed. not 0---failed.
********************************************************/
static int32_t __init nvt_driver_init(void)
{
	int32_t ret = 0;

	NVT_LOG("start\n");

	//---add spi driver---
	ret = spi_register_driver(&nvt_spi_driver);
	if (ret) {
		NVT_ERR("failed to add spi driver");
		goto err_driver;
	}

	NVT_LOG("finished\n");

err_driver:
	return ret;
}

/*******************************************************
Description:
	Driver uninstall function.

return:
	n.a.
********************************************************/
static void __exit nvt_driver_exit(void)
{
	spi_unregister_driver(&nvt_spi_driver);
}

//late_initcall(nvt_driver_init);
late_initcall(nvt_driver_init);
module_exit(nvt_driver_exit);

MODULE_DESCRIPTION("Novatek Touchscreen Driver");
MODULE_LICENSE("GPL");
