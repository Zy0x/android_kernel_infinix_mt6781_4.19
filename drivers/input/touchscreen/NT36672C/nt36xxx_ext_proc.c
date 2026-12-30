/*
 * Copyright (C) 2010 - 2018 Novatek, Inc.
 *
 * $Revision: 47376 $
 * $Date: 2019-07-12 09:06:29 +0800 (週五, 12 七月 2019) $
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


#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>
#include <linux/string.h>
#include <linux/math64.h>

#include "nt36xxx.h"

#if NVT_TOUCH_EXT_PROC
#define NVT_FW_VERSION "nvt_fw_version"
#define NVT_BASELINE "nvt_baseline"
#define NVT_RAW "nvt_raw"
#define NVT_DIFF "nvt_diff"
#define NVT_GAME_MODE "nvt_game_mode"
#define NVT_TOUCH_CMD "nvt_touch_cmd"
#define NVT_SPI_SPEED "nvt_spi_speed"
#define NVT_TOUCH_STATS "nvt_touch_stats"
#define NVT_MICRO_GAIN "nvt_micro_gain"
#define NVT_EDGE_GUARD "nvt_edge_guard"
#define NVT_IRQ_BIG_CORES "nvt_irq_big_cores"
#define NVT_WAKEUP_GESTURE "nvt_wakeup_gesture"
#define NVT_COMPAT_MODE "nvt_compat_mode"

#define BUS_TRANSFER_LENGTH  256

#define NORMAL_MODE 0x00
#define TEST_MODE_1 0x21
#define TEST_MODE_2 0x22
#define HANDSHAKING_HOST_READY 0xBB

#define XDATA_SECTOR_SIZE   256

static uint8_t xdata_tmp[2048] = { 0 };
static int32_t xdata[2048] = { 0 };

static struct proc_dir_entry *NVT_proc_fw_version_entry;
static struct proc_dir_entry *NVT_proc_baseline_entry;
static struct proc_dir_entry *NVT_proc_raw_entry;
static struct proc_dir_entry *NVT_proc_diff_entry;
static struct proc_dir_entry *NVT_proc_game_mode_entry;
static struct proc_dir_entry *NVT_proc_touch_cmd_entry;
static struct proc_dir_entry *NVT_proc_spi_speed_entry;
static struct proc_dir_entry *NVT_proc_touch_stats_entry;
static struct proc_dir_entry *NVT_proc_micro_gain_entry;
static struct proc_dir_entry *NVT_proc_edge_guard_entry;
static struct proc_dir_entry *NVT_proc_irq_big_cores_entry;
static struct proc_dir_entry *NVT_proc_wakeup_gesture_entry;
static struct proc_dir_entry *NVT_proc_compat_mode_entry;

/*******************************************************
Description:
	Novatek touchscreen change mode function.

return:
	n.a.
*******************************************************/
void nvt_change_mode(uint8_t mode)
{
	uint8_t buf[8] = { 0 };

	//---set xdata index to EVENT BUF ADDR---
	nvt_set_page(ts->mmap->EVENT_BUF_ADDR | EVENT_MAP_HOST_CMD);

	//---set mode---
	buf[0] = EVENT_MAP_HOST_CMD;
	buf[1] = mode;
	CTP_SPI_WRITE(ts->client, buf, 2);

	if (mode == NORMAL_MODE) {
		buf[0] = EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE;
		buf[1] = HANDSHAKING_HOST_READY;
		CTP_SPI_WRITE(ts->client, buf, 2);
		msleep(20);
	}
}

/*******************************************************
Description:
	Novatek touchscreen get firmware pipe function.

return:
	Executive outcomes. 0---pipe 0. 1---pipe 1.
*******************************************************/
uint8_t nvt_get_fw_pipe(void)
{
	uint8_t buf[8] = { 0 };

	//---set xdata index to EVENT BUF ADDR---
	nvt_set_page(ts->mmap->EVENT_BUF_ADDR | EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE);

	//---read fw status---
	buf[0] = EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE;
	buf[1] = 0x00;
	CTP_SPI_READ(ts->client, buf, 2);

	//NVT_LOG("FW pipe=%d, buf[1]=0x%02X\n", (buf[1]&0x01), buf[1]);

	return (buf[1] & 0x01);
}

/*******************************************************
Description:
	Novatek touchscreen read meta data function.

return:
	n.a.
*******************************************************/
void nvt_read_mdata(uint32_t xdata_addr, uint32_t xdata_btn_addr)
{
	int32_t i = 0;
	int32_t j = 0;
	int32_t k = 0;
	uint8_t buf[BUS_TRANSFER_LENGTH + 1] = { 0 };
	uint32_t head_addr = 0;
	int32_t dummy_len = 0;
	int32_t data_len = 0;
	int32_t residual_len = 0;

	//---set xdata sector address & length---
	head_addr = xdata_addr - (xdata_addr % XDATA_SECTOR_SIZE);
	dummy_len = xdata_addr - head_addr;
	data_len = ts->x_num * ts->y_num * 2;
	residual_len = (head_addr + dummy_len + data_len) % XDATA_SECTOR_SIZE;

	//read xdata : step 1
	for (i = 0; i < ((dummy_len + data_len) / XDATA_SECTOR_SIZE); i++) {
		//---change xdata index---
		nvt_set_page(head_addr + XDATA_SECTOR_SIZE * i);

		//---read xdata by BUS_TRANSFER_LENGTH
		for (j = 0; j < (XDATA_SECTOR_SIZE / BUS_TRANSFER_LENGTH); j++) {
			//---read data---
			buf[0] = BUS_TRANSFER_LENGTH * j;
			CTP_SPI_READ(ts->client, buf, BUS_TRANSFER_LENGTH + 1);

			//---copy buf to xdata_tmp---
			for (k = 0; k < BUS_TRANSFER_LENGTH; k++) {
				xdata_tmp[XDATA_SECTOR_SIZE * i + BUS_TRANSFER_LENGTH * j + k] =
				    buf[k + 1];
			}
		}
	}

	//read xdata : step2
	if (residual_len != 0) {
		//---change xdata index---
		nvt_set_page(xdata_addr + data_len - residual_len);

		//---read xdata by BUS_TRANSFER_LENGTH
		for (j = 0; j < (residual_len / BUS_TRANSFER_LENGTH + 1); j++) {
			//---read data---
			buf[0] = BUS_TRANSFER_LENGTH * j;
			CTP_SPI_READ(ts->client, buf, BUS_TRANSFER_LENGTH + 1);

			//---copy buf to xdata_tmp---
			for (k = 0; k < BUS_TRANSFER_LENGTH; k++) {
				xdata_tmp[(dummy_len + data_len - residual_len) +
					  BUS_TRANSFER_LENGTH * j + k] = buf[k + 1];
			}
		}
	}
	//---remove dummy data and 2bytes-to-1data---
	for (i = 0; i < (data_len / 2); i++) {
		xdata[i] =
		    (int16_t) (xdata_tmp[dummy_len + i * 2] +
			       256 * xdata_tmp[dummy_len + i * 2 + 1]);
	}

#if TOUCH_KEY_NUM > 0
	//read button xdata : step3
	//---change xdata index---
	nvt_set_page(xdata_btn_addr);

	//---read data---
	buf[0] = (xdata_btn_addr & 0xFF);
	CTP_SPI_READ(ts->client, buf, (TOUCH_KEY_NUM * 2 + 1));

	//---2bytes-to-1data---
	for (i = 0; i < TOUCH_KEY_NUM; i++) {
		xdata[ts->x_num * ts->y_num + i] =
		    (int16_t) (buf[1 + i * 2] + 256 * buf[1 + i * 2 + 1]);
	}
#endif

	//---set xdata index to EVENT BUF ADDR---
	nvt_set_page(ts->mmap->EVENT_BUF_ADDR);
}

/*******************************************************
Description:
    Novatek touchscreen get meta data function.

return:
    n.a.
*******************************************************/
void nvt_get_mdata(int32_t *buf, uint8_t *m_x_num, uint8_t *m_y_num)
{
	*m_x_num = ts->x_num;
	*m_y_num = ts->y_num;
	memcpy(buf, xdata, ((ts->x_num * ts->y_num + TOUCH_KEY_NUM) * sizeof(int32_t)));
}

/*******************************************************
Description:
	Novatek touchscreen firmware version show function.

return:
	Executive outcomes. 0---succeed.
*******************************************************/
static int32_t c_fw_version_show(struct seq_file *m, void *v)
{
	seq_printf(m, "fw_ver=%d, x_num=%d, y_num=%d, button_num=%d\n", ts->fw_ver, ts->x_num,
		   ts->y_num, ts->max_button_num);
	return 0;
}

/*******************************************************
Description:
	Novatek touchscreen xdata sequence print show
	function.

return:
	Executive outcomes. 0---succeed.
*******************************************************/
static int32_t c_show(struct seq_file *m, void *v)
{
	int32_t i = 0;
	int32_t j = 0;

	for (i = 0; i < ts->y_num; i++) {
		for (j = 0; j < ts->x_num; j++) {
			seq_printf(m, "%5d, ", xdata[i * ts->x_num + j]);
		}
		seq_puts(m, "\n");
	}

#if TOUCH_KEY_NUM > 0
	for (i = 0; i < TOUCH_KEY_NUM; i++) {
		seq_printf(m, "%5d, ", xdata[ts->x_num * ts->y_num + i]);
	}
	seq_puts(m, "\n");
#endif

	seq_printf(m, "\n\n");
	return 0;
}

/*******************************************************
Description:
	Novatek touchscreen xdata sequence print start
	function.

return:
	Executive outcomes. 1---call next function.
	NULL---not call next function and sequence loop
	stop.
*******************************************************/
static void *c_start(struct seq_file *m, loff_t *pos)
{
	return *pos < 1 ? (void *)1 : NULL;
}

/*******************************************************
Description:
	Novatek touchscreen xdata sequence print next
	function.

return:
	Executive outcomes. NULL---no next and call sequence
	stop function.
*******************************************************/
static void *c_next(struct seq_file *m, void *v, loff_t *pos)
{
	++*pos;
	return NULL;
}

/*******************************************************
Description:
	Novatek touchscreen xdata sequence print stop
	function.

return:
	n.a.
*******************************************************/
static void c_stop(struct seq_file *m, void *v)
{
	return;
}

const struct seq_operations nvt_fw_version_seq_ops = {
	.start = c_start,
	.next = c_next,
	.stop = c_stop,
	.show = c_fw_version_show
};

const struct seq_operations nvt_seq_ops = {
	.start = c_start,
	.next = c_next,
	.stop = c_stop,
	.show = c_show
};

/*******************************************************
Description:
	Novatek touchscreen /proc/nvt_fw_version open
	function.

return:
	n.a.
*******************************************************/
static int32_t nvt_fw_version_open(struct inode *inode, struct file *file)
{
	if (mutex_lock_interruptible(&ts->lock)) {
		return -ERESTARTSYS;
	}

	if (!bTouchIsAwake || nvt_is_display_suspended()) {
		mutex_unlock(&ts->lock);
		return -EAGAIN;
	}

	NVT_LOG("++\n");

#if NVT_TOUCH_ESD_PROTECT
	nvt_esd_check_enable(false);
#endif				/* #if NVT_TOUCH_ESD_PROTECT */

	if (nvt_get_fw_info()) {
		mutex_unlock(&ts->lock);
		return -EAGAIN;
	}

	mutex_unlock(&ts->lock);

	NVT_LOG("--\n");

	return seq_open(file, &nvt_fw_version_seq_ops);
}

static const struct file_operations nvt_fw_version_fops = {
	.owner = THIS_MODULE,
	.open = nvt_fw_version_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = seq_release,
};

/*******************************************************
Description:
	Novatek touchscreen /proc/nvt_baseline open function.

return:
	Executive outcomes. 0---succeed.
*******************************************************/
static int32_t nvt_baseline_open(struct inode *inode, struct file *file)
{
	if (mutex_lock_interruptible(&ts->lock)) {
		return -ERESTARTSYS;
	}

	NVT_LOG("++\n");

#if NVT_TOUCH_ESD_PROTECT
	nvt_esd_check_enable(false);
#endif				/* #if NVT_TOUCH_ESD_PROTECT */

	if (nvt_clear_fw_status()) {
		mutex_unlock(&ts->lock);
		return -EAGAIN;
	}

	nvt_change_mode(TEST_MODE_2);

	if (nvt_check_fw_status()) {
		mutex_unlock(&ts->lock);
		return -EAGAIN;
	}

	if (nvt_get_fw_info()) {
		mutex_unlock(&ts->lock);
		return -EAGAIN;
	}

	nvt_read_mdata(ts->mmap->BASELINE_ADDR, ts->mmap->BASELINE_BTN_ADDR);

	nvt_change_mode(NORMAL_MODE);

	mutex_unlock(&ts->lock);

	NVT_LOG("--\n");

	return seq_open(file, &nvt_seq_ops);
}

static const struct file_operations nvt_baseline_fops = {
	.owner = THIS_MODULE,
	.open = nvt_baseline_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = seq_release,
};

/*******************************************************
Description:
	Novatek touchscreen /proc/nvt_raw open function.

return:
	Executive outcomes. 0---succeed.
*******************************************************/
static int32_t nvt_raw_open(struct inode *inode, struct file *file)
{
	if (mutex_lock_interruptible(&ts->lock)) {
		return -ERESTARTSYS;
	}

	NVT_LOG("++\n");

#if NVT_TOUCH_ESD_PROTECT
	nvt_esd_check_enable(false);
#endif				/* #if NVT_TOUCH_ESD_PROTECT */

	if (nvt_clear_fw_status()) {
		mutex_unlock(&ts->lock);
		return -EAGAIN;
	}

	nvt_change_mode(TEST_MODE_2);

	if (nvt_check_fw_status()) {
		mutex_unlock(&ts->lock);
		return -EAGAIN;
	}

	if (nvt_get_fw_info()) {
		mutex_unlock(&ts->lock);
		return -EAGAIN;
	}

	if (nvt_get_fw_pipe() == 0)
		nvt_read_mdata(ts->mmap->RAW_PIPE0_ADDR, ts->mmap->RAW_BTN_PIPE0_ADDR);
	else
		nvt_read_mdata(ts->mmap->RAW_PIPE1_ADDR, ts->mmap->RAW_BTN_PIPE1_ADDR);

	nvt_change_mode(NORMAL_MODE);

	mutex_unlock(&ts->lock);

	NVT_LOG("--\n");

	return seq_open(file, &nvt_seq_ops);
}

static const struct file_operations nvt_raw_fops = {
	.owner = THIS_MODULE,
	.open = nvt_raw_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = seq_release,
};

/*******************************************************
Description:
	Novatek touchscreen /proc/nvt_diff open function.

return:
	Executive outcomes. 0---succeed. negative---failed.
*******************************************************/
static int32_t nvt_diff_open(struct inode *inode, struct file *file)
{
	if (mutex_lock_interruptible(&ts->lock)) {
		return -ERESTARTSYS;
	}

	NVT_LOG("++\n");

#if NVT_TOUCH_ESD_PROTECT
	nvt_esd_check_enable(false);
#endif				/* #if NVT_TOUCH_ESD_PROTECT */

	if (nvt_clear_fw_status()) {
		mutex_unlock(&ts->lock);
		return -EAGAIN;
	}

	nvt_change_mode(TEST_MODE_2);

	if (nvt_check_fw_status()) {
		mutex_unlock(&ts->lock);
		return -EAGAIN;
	}

	if (nvt_get_fw_info()) {
		mutex_unlock(&ts->lock);
		return -EAGAIN;
	}

	if (nvt_get_fw_pipe() == 0)
		nvt_read_mdata(ts->mmap->DIFF_PIPE0_ADDR, ts->mmap->DIFF_BTN_PIPE0_ADDR);
	else
		nvt_read_mdata(ts->mmap->DIFF_PIPE1_ADDR, ts->mmap->DIFF_BTN_PIPE1_ADDR);

	nvt_change_mode(NORMAL_MODE);

	mutex_unlock(&ts->lock);

	NVT_LOG("--\n");

	return seq_open(file, &nvt_seq_ops);
}

static const struct file_operations nvt_diff_fops = {
	.owner = THIS_MODULE,
	.open = nvt_diff_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = seq_release,
};

static int nvt_game_mode_show(struct seq_file *m, void *v)
{
	if (!ts || !ts->client)
		return -ENODEV;

	seq_printf(m, "game_mode=%d pid=0x%04X fw_ver=0x%02X spi_hz=%u irq=%d last_cmd=0x%02X sub=0x%02X val=0x%02X ack=0x%02X ret=%d\n",
		   ts->game_mode_enabled ? 1 : 0, ts->nvt_pid, ts->fw_ver,
		   ts->client->max_speed_hz, ts->client->irq,
		   ts->last_cmd, ts->last_cmd_sub, ts->last_cmd_val,
		   ts->last_cmd_ack, ts->last_cmd_ret);
	return 0;
}

static int nvt_game_mode_open(struct inode *inode, struct file *file)
{
	return single_open(file, nvt_game_mode_show, NULL);
}

static ssize_t nvt_game_mode_write(struct file *file, const char __user *buf,
				   size_t count, loff_t *ppos)
{
	char kbuf[16];
	unsigned int val;
	int32_t ret;

	if (count == 0 || count >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, count))
		return -EFAULT;
	kbuf[count] = '\0';

	if (kstrtouint(strim(kbuf), 10, &val))
		return -EINVAL;

	ret = nvt_set_game_mode(val != 0);
	return ret < 0 ? ret : (ssize_t)count;
}

static int nvt_compat_mode_show(struct seq_file *m, void *v)
{
	if (!ts || !ts->client)
		return -ENODEV;
	seq_printf(m, "compat=%d ext_unsup=%d fail_streak=%u pid=0x%04X fw_ver=0x%02X xy=%ux%u spi_hz=%u\n",
		   ts->compat_mode ? 1 : 0, ts->ext_cmd_unsupported ? 1 : 0,
		   ts->cmd_fail_streak, ts->nvt_pid, ts->fw_ver,
		   ts->x_num, ts->y_num, ts->client->max_speed_hz);
	return 0;
}

static int nvt_compat_mode_open(struct inode *inode, struct file *file)
{
	return single_open(file, nvt_compat_mode_show, NULL);
}

static ssize_t nvt_compat_mode_write(struct file *file, const char __user *buf,
				     size_t count, loff_t *ppos)
{
	char kbuf[16];
	long val = 0;

	if (count == 0 || count >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, count))
		return -EFAULT;
	kbuf[count] = '\0';
	if (kstrtol(strim(kbuf), 0, &val))
		return -EINVAL;
	nvt_set_compat_mode(val != 0);
	return count;
}

static const struct file_operations nvt_compat_mode_fops = {
	.owner = THIS_MODULE,
	.open = nvt_compat_mode_open,
	.read = seq_read,
	.write = nvt_compat_mode_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static const struct file_operations nvt_game_mode_fops = {
	.owner = THIS_MODULE,
	.open = nvt_game_mode_open,
	.read = seq_read,
	.write = nvt_game_mode_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int nvt_touch_cmd_show(struct seq_file *m, void *v)
{
	if (!ts)
		return -ENODEV;

	seq_printf(m, "last_cmd=0x%02X sub=0x%02X val=0x%02X ack=0x%02X ret=%d\n",
		   ts->last_cmd, ts->last_cmd_sub, ts->last_cmd_val,
		   ts->last_cmd_ack, ts->last_cmd_ret);
	return 0;
}

static int nvt_touch_cmd_open(struct inode *inode, struct file *file)
{
	return single_open(file, nvt_touch_cmd_show, NULL);
}

static ssize_t nvt_touch_cmd_write(struct file *file, const char __user *buf,
				   size_t count, loff_t *ppos)
{
	char kbuf[32];
	unsigned int b0 = 0, b1 = 0, b2 = 0;
	int n;
	uint8_t ack = 0xFF;
	int32_t ret;

	if (count == 0 || count >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, count))
		return -EFAULT;
	kbuf[count] = '\0';

	n = sscanf(strim(kbuf), "%x %x %x", &b0, &b1, &b2);
	if (n < 1 || b0 > 0xFF || b1 > 0xFF || b2 > 0xFF)
		return -EINVAL;

	ret = nvt_send_host_cmd((uint8_t)b0, (uint8_t)b1, (n >= 2),
				(uint8_t)b2, (n >= 3), &ack);
	return ret < 0 ? ret : (ssize_t)count;
}

static const struct file_operations nvt_touch_cmd_fops = {
	.owner = THIS_MODULE,
	.open = nvt_touch_cmd_open,
	.read = seq_read,
	.write = nvt_touch_cmd_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int nvt_spi_speed_show(struct seq_file *m, void *v)
{
	if (!ts || !ts->client)
		return -ENODEV;

	seq_printf(m, "spi_hz=%u req=%u\n",
		   ts->client->max_speed_hz, ts->spi_max_hz_req);
	return 0;
}

static int nvt_spi_speed_open(struct inode *inode, struct file *file)
{
	return single_open(file, nvt_spi_speed_show, NULL);
}

static ssize_t nvt_spi_speed_write(struct file *file, const char __user *buf,
				   size_t count, loff_t *ppos)
{
	char kbuf[24];
	unsigned int hz;
	int32_t ret;

	if (count == 0 || count >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, count))
		return -EFAULT;
	kbuf[count] = '\0';

	if (kstrtouint(strim(kbuf), 10, &hz))
		return -EINVAL;

	ret = nvt_set_spi_speed((uint32_t)hz);
	return ret < 0 ? ret : (ssize_t)count;
}

static const struct file_operations nvt_spi_speed_fops = {
	.owner = THIS_MODULE,
	.open = nvt_spi_speed_open,
	.read = seq_read,
	.write = nvt_spi_speed_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int nvt_touch_stats_show(struct seq_file *m, void *v)
{
	uint32_t ev_addr = 0;

	if (!ts || !ts->client)
		return -ENODEV;

	mutex_lock(&ts->lock);
	ev_addr = ts->mmap ? ts->mmap->EVENT_BUF_ADDR : 0;
	{
		u32 dt_avg = ts->dt_us_cnt ? (u32)div64_u64(ts->dt_us_sum, ts->dt_us_cnt) : 0;
		u32 hz_x10 = dt_avg ? (10000000U / dt_avg) : 0;

		seq_printf(m, "awake=%u pid=0x%04X fw_ver=0x%02X xy=%ux%u ev_buf=0x%05X spi_hz=%u spi_req=%u game=%d compat=%d ext_unsup=%d hop_fix=%d jitter=%d(0x%02X) smooth=%d(0x%02X) gain=%u eg=%u qos=%d irq_big=%d\n",
			   bTouchIsAwake, ts->nvt_pid, ts->fw_ver, ts->x_num, ts->y_num, ev_addr,
			   ts->client->max_speed_hz, ts->spi_max_hz_req,
			   ts->game_mode_enabled ? 1 : 0, ts->compat_mode ? 1 : 0,
			   ts->ext_cmd_unsupported ? 1 : 0, ts->hopping_fix_freq ? 1 : 0,
			   ts->has_jitter_level ? 1 : 0, ts->jitter_level,
			   ts->has_smooth_level ? 1 : 0, ts->smooth_level,
			   ts->micro_gain, ts->edge_guard_px, ts->touch_qos_active ? 1 : 0,
			   ts->irq_big_cores ? 1 : 0);
		seq_printf(m, "irq=%llu frame=%llu spi_err=%llu csum_err=%llu dup_xy=%llu micro_move=%llu\n",
			   ts->irq_cnt, ts->frame_cnt, ts->spi_err_cnt, ts->csum_err_cnt,
			   ts->dup_xy_cnt, ts->micro_move_cnt);
		seq_printf(m, "dt_us(last/avg/min/max)=%u/%u/%u/%u hz_avg=%u.%u samples=%u last_xy=(%u,%u) last_d=(%d,%d)\n",
			   ts->dt_us_last, dt_avg,
			   (ts->dt_us_min == U32_MAX) ? 0 : ts->dt_us_min,
			   ts->dt_us_max, hz_x10 / 10, hz_x10 % 10, ts->dt_us_cnt,
			   ts->last_x, ts->last_y, ts->last_dx, ts->last_dy);
	}
	seq_printf(m, "last_cmd=0x%02X sub=0x%02X val=0x%02X ack=0x%02X ret=%d\n",
		   ts->last_cmd, ts->last_cmd_sub, ts->last_cmd_val,
		   ts->last_cmd_ack, ts->last_cmd_ret);
	mutex_unlock(&ts->lock);

	return 0;
}

static int nvt_touch_stats_open(struct inode *inode, struct file *file)
{
	return single_open(file, nvt_touch_stats_show, NULL);
}

static ssize_t nvt_touch_stats_write(struct file *file, const char __user *buf,
				     size_t count, loff_t *ppos)
{
	char kbuf[16];

	if (count == 0 || count >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, count))
		return -EFAULT;

	nvt_reset_touch_stats();
	return (ssize_t)count;
}

static int nvt_micro_gain_show(struct seq_file *m, void *v)
{
	seq_printf(m, "%u\n", ts ? ts->micro_gain : 0);
	return 0;
}

static int nvt_micro_gain_open(struct inode *inode, struct file *file)
{
	return single_open(file, nvt_micro_gain_show, NULL);
}

static ssize_t nvt_micro_gain_write(struct file *file, const char __user *buf,
				    size_t count, loff_t *ppos)
{
	char kbuf[16];
	unsigned int val;

	if (count == 0 || count >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, count))
		return -EFAULT;
	kbuf[count] = '\0';
	if (kstrtouint(strim(kbuf), 10, &val) || val > NVT_MICRO_GAIN_MAX)
		return -EINVAL;
	nvt_set_micro_gain((uint8_t)val);
	return (ssize_t)count;
}

static const struct file_operations nvt_micro_gain_fops = {
	.owner = THIS_MODULE,
	.open = nvt_micro_gain_open,
	.read = seq_read,
	.write = nvt_micro_gain_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int nvt_edge_guard_show(struct seq_file *m, void *v)
{
	seq_printf(m, "%u\n", ts ? ts->edge_guard_px : 0);
	return 0;
}

static int nvt_edge_guard_open(struct inode *inode, struct file *file)
{
	return single_open(file, nvt_edge_guard_show, NULL);
}

static ssize_t nvt_edge_guard_write(struct file *file, const char __user *buf,
				    size_t count, loff_t *ppos)
{
	char kbuf[16];
	unsigned int val;

	if (count == 0 || count >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, count))
		return -EFAULT;
	kbuf[count] = '\0';
	if (kstrtouint(strim(kbuf), 10, &val) || val > NVT_EDGE_GUARD_MAX)
		return -EINVAL;
	nvt_set_edge_guard((uint16_t)val);
	return (ssize_t)count;
}

static const struct file_operations nvt_edge_guard_fops = {
	.owner = THIS_MODULE,
	.open = nvt_edge_guard_open,
	.read = seq_read,
	.write = nvt_edge_guard_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int nvt_irq_big_cores_show(struct seq_file *m, void *v)
{
	seq_printf(m, "%u\n", (ts && ts->irq_big_cores) ? 1 : 0);
	return 0;
}

static int nvt_irq_big_cores_open(struct inode *inode, struct file *file)
{
	return single_open(file, nvt_irq_big_cores_show, NULL);
}

static ssize_t nvt_irq_big_cores_write(struct file *file, const char __user *buf,
				       size_t count, loff_t *ppos)
{
	char kbuf[16];
	unsigned int val;

	if (count == 0 || count >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, count))
		return -EFAULT;
	kbuf[count] = '\0';
	if (kstrtouint(strim(kbuf), 10, &val) || val > 1)
		return -EINVAL;
	nvt_set_irq_big_cores(val != 0);
	return (ssize_t)count;
}

static const struct file_operations nvt_irq_big_cores_fops = {
	.owner = THIS_MODULE,
	.open = nvt_irq_big_cores_open,
	.read = seq_read,
	.write = nvt_irq_big_cores_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static const struct file_operations nvt_touch_stats_fops = {
	.owner = THIS_MODULE,
	.open = nvt_touch_stats_open,
	.read = seq_read,
	.write = nvt_touch_stats_write,
	.llseek = seq_lseek,
	.release = single_release,
};


static int nvt_wakeup_gesture_show(struct seq_file *m, void *v)
{
	seq_printf(m, "%d\n", atomic_read(&nvt_dt2w_enabled) ? 1 : 0);
	return 0;
}

static int nvt_wakeup_gesture_open(struct inode *inode, struct file *file)
{
	return single_open(file, nvt_wakeup_gesture_show, NULL);
}

static ssize_t nvt_wakeup_gesture_write(struct file *file, const char __user *buf,
					size_t count, loff_t *ppos)
{
	char kbuf[16];
	unsigned int val;

	if (count == 0 || count >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, count))
		return -EFAULT;
	kbuf[count] = '\0';

	if (kstrtouint(strim(kbuf), 10, &val))
		return -EINVAL;

	atomic_set(&nvt_dt2w_enabled, val ? 1 : 0);
	NVT_LOG("nvt_dt2w_enabled=%d\n", val ? 1 : 0);
	return (ssize_t)count;
}

static const struct file_operations nvt_wakeup_gesture_fops = {
	.owner = THIS_MODULE,
	.open = nvt_wakeup_gesture_open,
	.read = seq_read,
	.write = nvt_wakeup_gesture_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/*******************************************************
Description:
	Novatek touchscreen extra function proc. file node
	initial function.

return:
	Executive outcomes. 0---succeed. -12---failed.
*******************************************************/
int32_t nvt_extra_proc_init(void)
{
	NVT_proc_fw_version_entry = proc_create(NVT_FW_VERSION, 0444, NULL, &nvt_fw_version_fops);
	if (NVT_proc_fw_version_entry == NULL) {
		NVT_ERR("create proc/%s Failed!\n", NVT_FW_VERSION);
		return -ENOMEM;
	} else {
		NVT_LOG("create proc/%s Succeeded!\n", NVT_FW_VERSION);
	}

	NVT_proc_baseline_entry = proc_create(NVT_BASELINE, 0444, NULL, &nvt_baseline_fops);
	if (NVT_proc_baseline_entry == NULL) {
		NVT_ERR("create proc/%s Failed!\n", NVT_BASELINE);
		return -ENOMEM;
	} else {
		NVT_LOG("create proc/%s Succeeded!\n", NVT_BASELINE);
	}

	NVT_proc_raw_entry = proc_create(NVT_RAW, 0444, NULL, &nvt_raw_fops);
	if (NVT_proc_raw_entry == NULL) {
		NVT_ERR("create proc/%s Failed!\n", NVT_RAW);
		return -ENOMEM;
	} else {
		NVT_LOG("create proc/%s Succeeded!\n", NVT_RAW);
	}

	NVT_proc_diff_entry = proc_create(NVT_DIFF, 0444, NULL, &nvt_diff_fops);
	if (NVT_proc_diff_entry == NULL) {
		NVT_ERR("create proc/%s Failed!\n", NVT_DIFF);
		return -ENOMEM;
	} else {
		NVT_LOG("create proc/%s Succeeded!\n", NVT_DIFF);
	}

	NVT_proc_game_mode_entry = proc_create(NVT_GAME_MODE, 0664, NULL, &nvt_game_mode_fops);
	if (NVT_proc_game_mode_entry == NULL)
		NVT_ERR("create proc/%s Failed!\n", NVT_GAME_MODE);

	NVT_proc_touch_cmd_entry = proc_create(NVT_TOUCH_CMD, 0664, NULL, &nvt_touch_cmd_fops);
	if (NVT_proc_touch_cmd_entry == NULL)
		NVT_ERR("create proc/%s Failed!\n", NVT_TOUCH_CMD);

	NVT_proc_spi_speed_entry = proc_create(NVT_SPI_SPEED, 0664, NULL, &nvt_spi_speed_fops);
	if (NVT_proc_spi_speed_entry == NULL)
		NVT_ERR("create proc/%s Failed!\n", NVT_SPI_SPEED);

	NVT_proc_touch_stats_entry = proc_create(NVT_TOUCH_STATS, 0664, NULL, &nvt_touch_stats_fops);
	if (NVT_proc_touch_stats_entry == NULL)
		NVT_ERR("create proc/%s Failed!\n", NVT_TOUCH_STATS);

	NVT_proc_micro_gain_entry = proc_create(NVT_MICRO_GAIN, 0664, NULL, &nvt_micro_gain_fops);
	if (NVT_proc_micro_gain_entry == NULL)
		NVT_ERR("create proc/%s Failed!\n", NVT_MICRO_GAIN);

	NVT_proc_edge_guard_entry = proc_create(NVT_EDGE_GUARD, 0664, NULL, &nvt_edge_guard_fops);
	if (NVT_proc_edge_guard_entry == NULL)
		NVT_ERR("create proc/%s Failed!\n", NVT_EDGE_GUARD);

	NVT_proc_irq_big_cores_entry = proc_create(NVT_IRQ_BIG_CORES, 0664, NULL, &nvt_irq_big_cores_fops);
	if (NVT_proc_irq_big_cores_entry == NULL)
		NVT_ERR("create proc/%s Failed!\n", NVT_IRQ_BIG_CORES);

	NVT_proc_wakeup_gesture_entry = proc_create(NVT_WAKEUP_GESTURE, 0664, NULL, &nvt_wakeup_gesture_fops);
	if (NVT_proc_wakeup_gesture_entry == NULL)
		NVT_ERR("create proc/%s Failed!\n", NVT_WAKEUP_GESTURE);

	NVT_proc_compat_mode_entry = proc_create(NVT_COMPAT_MODE, 0664, NULL, &nvt_compat_mode_fops);
	if (NVT_proc_compat_mode_entry == NULL)
		NVT_ERR("create proc/%s Failed!\n", NVT_COMPAT_MODE);

	return 0;
}

/*******************************************************
Description:
	Novatek touchscreen extra function proc. file node
	deinitial function.

return:
	n.a.
*******************************************************/
void nvt_extra_proc_deinit(void)
{
	if (NVT_proc_fw_version_entry != NULL) {
		remove_proc_entry(NVT_FW_VERSION, NULL);
		NVT_proc_fw_version_entry = NULL;
		NVT_LOG("Removed /proc/%s\n", NVT_FW_VERSION);
	}

	if (NVT_proc_baseline_entry != NULL) {
		remove_proc_entry(NVT_BASELINE, NULL);
		NVT_proc_baseline_entry = NULL;
		NVT_LOG("Removed /proc/%s\n", NVT_BASELINE);
	}

	if (NVT_proc_raw_entry != NULL) {
		remove_proc_entry(NVT_RAW, NULL);
		NVT_proc_raw_entry = NULL;
		NVT_LOG("Removed /proc/%s\n", NVT_RAW);
	}

	if (NVT_proc_diff_entry != NULL) {
		remove_proc_entry(NVT_DIFF, NULL);
		NVT_proc_diff_entry = NULL;
		NVT_LOG("Removed /proc/%s\n", NVT_DIFF);
	}

	if (NVT_proc_game_mode_entry != NULL) {
		remove_proc_entry(NVT_GAME_MODE, NULL);
		NVT_proc_game_mode_entry = NULL;
	}

	if (NVT_proc_touch_cmd_entry != NULL) {
		remove_proc_entry(NVT_TOUCH_CMD, NULL);
		NVT_proc_touch_cmd_entry = NULL;
	}

	if (NVT_proc_spi_speed_entry != NULL) {
		remove_proc_entry(NVT_SPI_SPEED, NULL);
		NVT_proc_spi_speed_entry = NULL;
	}

	if (NVT_proc_touch_stats_entry != NULL) {
		remove_proc_entry(NVT_TOUCH_STATS, NULL);
		NVT_proc_touch_stats_entry = NULL;
	}

	if (NVT_proc_micro_gain_entry != NULL) {
		remove_proc_entry(NVT_MICRO_GAIN, NULL);
		NVT_proc_micro_gain_entry = NULL;
	}

	if (NVT_proc_edge_guard_entry != NULL) {
		remove_proc_entry(NVT_EDGE_GUARD, NULL);
		NVT_proc_edge_guard_entry = NULL;
	}

	if (NVT_proc_irq_big_cores_entry != NULL) {
		remove_proc_entry(NVT_IRQ_BIG_CORES, NULL);
		NVT_proc_irq_big_cores_entry = NULL;
	}

	if (NVT_proc_wakeup_gesture_entry != NULL) {
		remove_proc_entry(NVT_WAKEUP_GESTURE, NULL);
		NVT_proc_wakeup_gesture_entry = NULL;
	}

	if (NVT_proc_compat_mode_entry != NULL) {
		remove_proc_entry(NVT_COMPAT_MODE, NULL);
		NVT_proc_compat_mode_entry = NULL;
	}
}
#endif
