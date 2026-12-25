// SPDX-License-Identifier: GPL-2.0+
/*
 * Mediatek Watchdog Driver
 *
 * Copyright (C) 2014 Matthias Brugger
 *
 * Matthias Brugger <matthias.bgg@gmail.com>
 *
 * Based on sunxi_wdt.c
 */

#include <dt-bindings/reset-controller/mt2712-resets.h>
#include <dt-bindings/reset-controller/mt8183-resets.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/notifier.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/reset-controller.h>
#include <linux/types.h>
#include <linux/watchdog.h>
#include <linux/arm-smccc.h>
#include <uapi/linux/psci.h>
extern int pmic_pre_wdt_reset(void);
extern unsigned int pmic_config_interface_nolock(unsigned int RegNum,
						 unsigned int val,
						 unsigned int MASK,
						 unsigned int SHIFT);
extern void pwrap_disable(void);
extern int pwrap_pmic_update_bits_direct(u32 adr, u32 mask, u32 val);
extern int mtk_dbgtop_dram_reserved(int enable);
extern int mtk_dbgtop_dfd_count_en(int value);
#define MT6358_RG_CRST_ADDR	0x0a08
#define MT6358_RG_CRST_MASK	0x1
#define MT6358_RG_CRST_SHIFT	8
#define MT6358_RG_WRST_SHIFT	9
#define WDT_MODE_DDR_RESERVE	(1 << 7)
#define WDT_NONRST2_STAGE_OFS	29
#define RGU_STAGE_MASK		0x7U
#define RGU_STAGE_KERNEL	0x3U
static unsigned int rst_mode = 1;
module_param(rst_mode, uint, 0644);
MODULE_PARM_DESC(rst_mode, "0=RGU SWRST, 1=PMIC RG_CRST, 2=PSCI, 3=PMIC RG_WRST");

#ifdef CONFIG_MTK_RTC
#include "../misc/mediatek/include/mt-plat/mtk_rtc.h"
#endif

#define WDT_MAX_TIMEOUT		31
#define WDT_MIN_TIMEOUT		1
#define WDT_LENGTH_TIMEOUT(n)	((n) << 5)

#define WDT_LENGTH		0x04
#define WDT_LENGTH_KEY		0x8

#define WDT_RST			0x08
#define WDT_RST_RELOAD		0x1971

#define WDT_MODE		0x00
#define WDT_MODE_EN		(1 << 0)
#define WDT_MODE_EXT_POL_LOW	(0 << 1)
#define WDT_MODE_EXT_POL_HIGH	(1 << 1)
#define WDT_MODE_EXRST_EN	(1 << 2)
#define WDT_MODE_IRQ_EN		(1 << 3)
#define WDT_MODE_AUTO_START	(1 << 4)
#define WDT_MODE_DUAL_EN	(1 << 6)
#define WDT_MODE_KEY		0x22000000

#define WDT_STATUS		0x0c
#define WDT_NONRST_REG		0x20
#define WDT_NONRST_REG2		0x24
#define WDT_NONRST2_BYPASS_PWR_KEY	(1U << 13)

#define WDT_SWRST		0x14
#define WDT_SWRST_KEY		0x1209

#define WDT_SWSYSRST		0x18U
#define WDT_SWSYS_RST_KEY	0x88000000
#define WDT_LATCH_CTL2		0x48
#define WDT_DFD_EN		(1 << 17)
#define WDT_DFD_THERMAL1_DIS	(1 << 18)
#define WDT_DFD_THERMAL2_DIS	(1 << 19)
#define WDT_DFD_TIMEOUT_MASK	0x1FFFF
#define WDT_LATCH_CTL2_KEY	0x95000000

#define DRV_NAME		"mtk-wdt"
#define DRV_VERSION		"1.0"

static bool nowayout = WATCHDOG_NOWAYOUT;
static unsigned int timeout;

static int mtk_wdt_set_timeout(struct watchdog_device *wdt_dev,
			       unsigned int timeout);
static int mtk_wdt_start(struct watchdog_device *wdt_dev);
static int mtk_wdt_stop(struct watchdog_device *wdt_dev);

struct mtk_wdt_dev {
	struct watchdog_device wdt_dev;
	void __iomem *wdt_base;
	spinlock_t lock; /* protects WDT_SWSYSRST reg */
	struct reset_controller_dev rcdev;
	struct notifier_block reboot_notifier;
};

struct mtk_wdt_data {
	int toprgu_sw_rst_num;
};

static const struct mtk_wdt_data mt2712_data = {
	.toprgu_sw_rst_num = MT2712_TOPRGU_SW_RST_NUM,
};

static const struct mtk_wdt_data mt8183_data = {
	.toprgu_sw_rst_num = MT8183_TOPRGU_SW_RST_NUM,
};

static int toprgu_reset_update(struct reset_controller_dev *rcdev,
			       unsigned long id, bool assert)
{
	unsigned int tmp;
	unsigned long flags;
	struct mtk_wdt_dev *data =
		 container_of(rcdev, struct mtk_wdt_dev, rcdev);

	spin_lock_irqsave(&data->lock, flags);

	tmp = readl(data->wdt_base + WDT_SWSYSRST);
	if (assert)
		tmp |= BIT(id);
	else
		tmp &= ~BIT(id);
	tmp |= WDT_SWSYS_RST_KEY;
	writel(tmp, data->wdt_base + WDT_SWSYSRST);

	spin_unlock_irqrestore(&data->lock, flags);

	return 0;
}

static int toprgu_reset_assert(struct reset_controller_dev *rcdev,
			       unsigned long id)
{
	return toprgu_reset_update(rcdev, id, true);
}

static int toprgu_reset_deassert(struct reset_controller_dev *rcdev,
				 unsigned long id)
{
	return toprgu_reset_update(rcdev, id, false);
}

static int toprgu_reset(struct reset_controller_dev *rcdev,
			unsigned long id)
{
	int ret;

	ret = toprgu_reset_assert(rcdev, id);
	if (ret)
		return ret;

	return toprgu_reset_deassert(rcdev, id);
}

static const struct reset_control_ops toprgu_reset_ops = {
	.assert = toprgu_reset_assert,
	.deassert = toprgu_reset_deassert,
	.reset = toprgu_reset,
};

static int toprgu_register_reset_controller(struct platform_device *pdev,
					    int rst_num)
{
	int ret;
	struct mtk_wdt_dev *mtk_wdt = platform_get_drvdata(pdev);

	spin_lock_init(&mtk_wdt->lock);

	mtk_wdt->rcdev.owner = THIS_MODULE;
	mtk_wdt->rcdev.nr_resets = rst_num;
	mtk_wdt->rcdev.ops = &toprgu_reset_ops;
	mtk_wdt->rcdev.of_node = pdev->dev.of_node;
	ret = devm_reset_controller_register(&pdev->dev, &mtk_wdt->rcdev);
	if (ret != 0)
		pr_info("couldn't register wdt reset controller: %d\n", ret);
	return ret;
}

static void mtk_wdt_parse_dt(struct device_node *np,
				struct watchdog_device *wdt_dev)
{
	struct mtk_wdt_dev *mtk_wdt = watchdog_get_drvdata(wdt_dev);
	void __iomem *wdt_base;
	int ret = 0;
	unsigned int reg = 0, tmp = 0, dfd_timeout = 0;

	if (!np || !mtk_wdt)
		return;

	ret = of_property_read_u32(np, "mediatek,rg_dfd_timeout",
					&dfd_timeout);

	wdt_base = mtk_wdt->wdt_base;
	if (wdt_base && !ret) {
		tmp = dfd_timeout & WDT_DFD_TIMEOUT_MASK;

		/* enable dfd_en and setup timeout */
		reg = readl(wdt_base + WDT_LATCH_CTL2);
		reg &= ~(WDT_DFD_THERMAL2_DIS | WDT_DFD_TIMEOUT_MASK);
		reg |= (WDT_DFD_EN | WDT_DFD_THERMAL1_DIS |
			WDT_LATCH_CTL2_KEY | tmp);
		writel(reg, wdt_base + WDT_LATCH_CTL2);
	}
}

static void mtk_wdt_mark_stage(void __iomem *wdt_base, u32 stage)
{
	u32 reg = readl(wdt_base + WDT_NONRST_REG2);

	reg = (reg & ~(RGU_STAGE_MASK << WDT_NONRST2_STAGE_OFS)) |
	      ((stage & RGU_STAGE_MASK) << WDT_NONRST2_STAGE_OFS);
	writel(reg, wdt_base + WDT_NONRST_REG2);
}

static ssize_t wdt_regs_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct mtk_wdt_dev *mtk_wdt = dev_get_drvdata(dev);
	void __iomem *b = mtk_wdt->wdt_base;

	return scnprintf(buf, PAGE_SIZE,
		"WDT_MODE=0x%08x\nWDT_LENGTH=0x%08x\nWDT_STATUS=0x%08x\n"
		"WDT_NONRST_REG=0x%08x\nWDT_NONRST_REG2=0x%08x\n"
		"WDT_LATCH_CTL2=0x%08x\nrst_mode=%u\n",
		readl(b + WDT_MODE), readl(b + WDT_LENGTH),
		readl(b + WDT_STATUS), readl(b + WDT_NONRST_REG),
		readl(b + WDT_NONRST_REG2), readl(b + WDT_LATCH_CTL2),
		rst_mode);
}
static DEVICE_ATTR_RO(wdt_regs);

static void mtk_wdt_init(struct device_node *np,
			struct watchdog_device *wdt_dev)
{
	struct mtk_wdt_dev *mtk_wdt = watchdog_get_drvdata(wdt_dev);
	void __iomem *wdt_base = mtk_wdt->wdt_base;
	u32 reg, non_rst2;

	pr_info("[mtk-wdt] boot regs BEFORE init: MODE=0x%x STATUS=0x%x NONRST=0x%x NONRST2=0x%x LATCH2=0x%x\n",
		readl(wdt_base + WDT_MODE), readl(wdt_base + WDT_STATUS),
		readl(wdt_base + WDT_NONRST_REG), readl(wdt_base + WDT_NONRST_REG2),
		readl(wdt_base + WDT_LATCH_CTL2));

	if (np)
		mtk_wdt_parse_dt(np, wdt_dev);

	/* Match 4.14 mtk_wdt_v2 probe: mark RGU_STAGE_KERNEL + EXT_POL=LOW + BYPASS_PWR_KEY */
	mtk_wdt_mark_stage(wdt_base, RGU_STAGE_KERNEL);
	non_rst2 = readl(wdt_base + WDT_NONRST_REG2);
	writel(non_rst2 | WDT_NONRST2_BYPASS_PWR_KEY, wdt_base + WDT_NONRST_REG2);

	reg = readl(wdt_base + WDT_MODE);
	reg &= ~WDT_MODE_EXT_POL_HIGH;
	reg |= (WDT_MODE_EXRST_EN | WDT_MODE_AUTO_START);
	writel(reg | WDT_MODE_KEY, wdt_base + WDT_MODE);

	if (readl(wdt_base + WDT_MODE) & WDT_MODE_EN) {
		set_bit(WDOG_HW_RUNNING, &wdt_dev->status);
		mtk_wdt_set_timeout(wdt_dev, wdt_dev->timeout);
	}

	pr_info("[mtk-wdt] boot regs AFTER init: MODE=0x%x NONRST2=0x%x\n",
		readl(wdt_base + WDT_MODE), readl(wdt_base + WDT_NONRST_REG2));
}

static bool mtk_wdt_cmd_bypass_pwr_key(const char *cmd)
{
	if (cmd && (!strcmp(cmd, "charger") || !strcmp(cmd, "kpoc")))
		return false;
	return true;
}

static void mtk_wdt_mark_rtc_reason(const char *cmd)
{
#ifdef CONFIG_MTK_RTC
	/* Match 4.14 wd_api.c: only mark special boot modes; never set RTC_BYPASS_PWR */
	if (cmd && !strcmp(cmd, "kpoc"))
		rtc_mark_kpoc();
	else if (cmd && !strcmp(cmd, "recovery"))
		rtc_mark_recovery();
	else if (cmd && (!strcmp(cmd, "bootloader") || !strcmp(cmd, "fastboot")))
		rtc_mark_fast();
#endif
}

/* Pure MMIO register setup — exact 4.14 mtk_wdt_v2 sequence */
static void mtk_wdt_hw_prepare_reboot(struct mtk_wdt_dev *mtk_wdt, const char *cmd)
{
	void __iomem *wdt_base = mtk_wdt->wdt_base;
	u32 reg, non_rst2;
	bool bypass_pwr_key = mtk_wdt_cmd_bypass_pwr_key(cmd);

	/* Kick watchdog counter first (matches 4.14 wdt_arch_reset) */
	writel(WDT_RST_RELOAD, wdt_base + WDT_RST);

	non_rst2 = readl(wdt_base + WDT_NONRST_REG2);
	non_rst2 &= ~WDT_NONRST2_BYPASS_PWR_KEY;

	reg = readl(wdt_base + WDT_MODE);
	/* Exact 4.14 mtk_wdt_v2: EXT_POL=LOW(0), EN=1, EXRST_EN=1, clear IRQ/DUAL/DDR_RESERVE */
	reg &= ~(WDT_MODE_DUAL_EN | WDT_MODE_IRQ_EN |
		 WDT_MODE_DDR_RESERVE | WDT_MODE_EXT_POL_HIGH);

	if (bypass_pwr_key) {
		non_rst2 |= WDT_NONRST2_BYPASS_PWR_KEY;
		reg |= (WDT_MODE_AUTO_START | WDT_MODE_EXRST_EN | WDT_MODE_EN);
	} else {
		reg &= ~WDT_MODE_AUTO_START;
		reg |= (WDT_MODE_EXRST_EN | WDT_MODE_EN);
	}

	writel(non_rst2, wdt_base + WDT_NONRST_REG2);
	writel(readl(wdt_base + WDT_STATUS) | readl(wdt_base + WDT_NONRST_REG),
	       wdt_base + WDT_NONRST_REG);
	writel(reg | WDT_MODE_KEY, wdt_base + WDT_MODE);
	writel(readl(wdt_base + WDT_STATUS), wdt_base + WDT_NONRST_REG);

	/* Clear DBGTOP DDR reserve & DFD count on normal reboot (matches 4.14) */
	if (!cmd || strcmp(cmd, "ddr-reserve")) {
		mtk_dbgtop_dfd_count_en(0);
		mtk_dbgtop_dram_reserved(0);
	}
}

static int mtk_wdt_reboot_notifier(struct notifier_block *nb,
				   unsigned long action, void *data)
{
	struct mtk_wdt_dev *mtk_wdt =
		container_of(nb, struct mtk_wdt_dev, reboot_notifier);
	void __iomem *wdt_base = mtk_wdt->wdt_base;
	u32 reg, non_rst2;

	if (action == SYS_RESTART) {
		const char *cmd = (const char *)data;

		pr_emerg("[mtk-wdt] reboot notifier: cmd=%s\n", cmd ? cmd : "NULL");
		/* Only mark RTC boot mode while IRQs are enabled; defer WDT HW prep to restart */
		mtk_wdt_mark_rtc_reason(cmd);
	} else if (action == SYS_POWER_OFF || action == SYS_HALT) {
		non_rst2 = readl(wdt_base + WDT_NONRST_REG2);
		non_rst2 &= ~WDT_NONRST2_BYPASS_PWR_KEY;
		writel(non_rst2, wdt_base + WDT_NONRST_REG2);

		reg = readl(wdt_base + WDT_MODE);
		reg &= ~WDT_MODE_AUTO_START;
		writel(reg | WDT_MODE_KEY, wdt_base + WDT_MODE);
	}

	return NOTIFY_DONE;
}

static int mtk_wdt_restart(struct watchdog_device *wdt_dev,
			   unsigned long action, void *data)
{
	struct mtk_wdt_dev *mtk_wdt = watchdog_get_drvdata(wdt_dev);
	void __iomem *wdt_base = mtk_wdt->wdt_base;
	const char *cmd = (const char *)data;
	bool bypass_pwr_key = mtk_wdt_cmd_bypass_pwr_key(cmd);
	struct arm_smccc_res res;
	unsigned int ipi_ret = 0;
	int pwrap_ret = 0;
	int i;

	pr_emerg("[mtk-wdt] restart: cmd=%s bypass=%d rst_mode=%u\n",
		 cmd ? cmd : "NULL", bypass_pwr_key ? 1 : 0, rst_mode);

	pmic_pre_wdt_reset();
	mtk_wdt_hw_prepare_reboot(mtk_wdt, cmd);
	udelay(100);

	if (rst_mode == 1 && bypass_pwr_key) {
		/* Exact 4.14 WDT_RST_MODE_PMIC: RG_CRST via SSPM IPI + direct PWRAP MMIO fallback */
		ipi_ret = pmic_config_interface_nolock(MT6358_RG_CRST_ADDR, 1,
						       MT6358_RG_CRST_MASK,
						       MT6358_RG_CRST_SHIFT);
		mdelay(200);
		/* If still alive (e.g. SSPM IPI wedged post-shutdown), write 0x0a08 bit 8 directly via PWRAP */
		pwrap_ret = pwrap_pmic_update_bits_direct(
			MT6358_RG_CRST_ADDR,
			MT6358_RG_CRST_MASK << MT6358_RG_CRST_SHIFT,
			1U << MT6358_RG_CRST_SHIFT);
		pr_emerg("[mtk-wdt] RG_CRST ipi_ret=%u pwrap_ret=%d\n",
			 ipi_ret, pwrap_ret);
		for (i = 0; i < 20; i++) {
			mdelay(100);
			cpu_relax();
		}
	} else if (rst_mode == 2) {
		/* ATF EL3 PSCI_0_2_FN_SYSTEM_RESET */
		arm_smccc_smc(PSCI_0_2_FN_SYSTEM_RESET, 0, 0, 0, 0, 0, 0, 0, &res);
		mdelay(500);
	} else if (rst_mode == 3 && bypass_pwr_key) {
		/* MT6358 RG_WRST (PMIC Warm Reset) */
		pwrap_pmic_update_bits_direct(
			MT6358_RG_CRST_ADDR,
			MT6358_RG_CRST_MASK << MT6358_RG_WRST_SHIFT,
			1U << MT6358_RG_WRST_SHIFT);
		mdelay(500);
	}

	/* RGU SW Reset (charger/kpoc or absolute last-resort fallback) */
	pwrap_disable();
	while (1) {
		writel(WDT_SWRST_KEY, wdt_base + WDT_SWRST);
		mdelay(5);
	}

	return 0;
}

static int mtk_wdt_ping(struct watchdog_device *wdt_dev)
{
	struct mtk_wdt_dev *mtk_wdt = watchdog_get_drvdata(wdt_dev);
	void __iomem *wdt_base = mtk_wdt->wdt_base;

	iowrite32(WDT_RST_RELOAD, wdt_base + WDT_RST);
	pr_debug("[wdtk] kick watchdog\n");

	return 0;
}

static int mtk_wdt_set_timeout(struct watchdog_device *wdt_dev,
				unsigned int timeout)
{
	struct mtk_wdt_dev *mtk_wdt = watchdog_get_drvdata(wdt_dev);
	void __iomem *wdt_base = mtk_wdt->wdt_base;
	u32 reg;

	wdt_dev->timeout = timeout;

	/*
	 * One bit is the value of 512 ticks
	 * The clock has 32 KHz
	 */
	reg = WDT_LENGTH_TIMEOUT(timeout << 6) | WDT_LENGTH_KEY;
	iowrite32(reg, wdt_base + WDT_LENGTH);

	mtk_wdt_ping(wdt_dev);

	return 0;
}

static int mtk_wdt_stop(struct watchdog_device *wdt_dev)
{
	struct mtk_wdt_dev *mtk_wdt = watchdog_get_drvdata(wdt_dev);
	void __iomem *wdt_base = mtk_wdt->wdt_base;
	u32 reg;

	reg = readl(wdt_base + WDT_MODE);
	reg &= ~WDT_MODE_EN;
	reg |= WDT_MODE_KEY;
	iowrite32(reg, wdt_base + WDT_MODE);

	clear_bit(WDOG_HW_RUNNING, &wdt_dev->status);

	return 0;
}

static int mtk_wdt_start(struct watchdog_device *wdt_dev)
{
	u32 reg;
	struct mtk_wdt_dev *mtk_wdt = watchdog_get_drvdata(wdt_dev);
	void __iomem *wdt_base = mtk_wdt->wdt_base;
	int ret;

	ret = mtk_wdt_set_timeout(wdt_dev, wdt_dev->timeout);
	if (ret < 0)
		return ret;

	reg = ioread32(wdt_base + WDT_MODE);
	reg |= (WDT_MODE_EN | WDT_MODE_KEY);
	iowrite32(reg, wdt_base + WDT_MODE);

	set_bit(WDOG_HW_RUNNING, &wdt_dev->status);

	return 0;
}

static const struct watchdog_info mtk_wdt_info = {
	.identity	= DRV_NAME,
	.options	= WDIOF_SETTIMEOUT |
			  WDIOF_KEEPALIVEPING |
			  WDIOF_MAGICCLOSE,
};

static const struct watchdog_ops mtk_wdt_ops = {
	.owner		= THIS_MODULE,
	.start		= mtk_wdt_start,
	.stop		= mtk_wdt_stop,
	.ping		= mtk_wdt_ping,
	.set_timeout	= mtk_wdt_set_timeout,
	.restart	= mtk_wdt_restart,
};

static int mtk_wdt_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_wdt_dev *mtk_wdt;
	struct resource *res;
	const struct mtk_wdt_data *wdt_data;
	int err;

	mtk_wdt = devm_kzalloc(dev, sizeof(*mtk_wdt), GFP_KERNEL);
	if (!mtk_wdt)
		return -ENOMEM;

	platform_set_drvdata(pdev, mtk_wdt);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	mtk_wdt->wdt_base = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(mtk_wdt->wdt_base))
		return PTR_ERR(mtk_wdt->wdt_base);

	mtk_wdt->wdt_dev.info = &mtk_wdt_info;
	mtk_wdt->wdt_dev.ops = &mtk_wdt_ops;
	mtk_wdt->wdt_dev.timeout = WDT_MAX_TIMEOUT;
	mtk_wdt->wdt_dev.max_hw_heartbeat_ms = WDT_MAX_TIMEOUT * 1000;
	mtk_wdt->wdt_dev.min_timeout = WDT_MIN_TIMEOUT;
	mtk_wdt->wdt_dev.parent = dev;

	watchdog_init_timeout(&mtk_wdt->wdt_dev, timeout, dev);
	watchdog_set_nowayout(&mtk_wdt->wdt_dev, nowayout);
	watchdog_set_restart_priority(&mtk_wdt->wdt_dev, 255);

	watchdog_set_drvdata(&mtk_wdt->wdt_dev, mtk_wdt);

	mtk_wdt_init(pdev->dev.of_node, &mtk_wdt->wdt_dev);

	/* Keep WDT_MODE armed across reboot notifier for MT6358 RG_CRST / RGU reset */
	err = devm_watchdog_register_device(dev, &mtk_wdt->wdt_dev);
	if (unlikely(err))
		return err;

	mtk_wdt->reboot_notifier.notifier_call = mtk_wdt_reboot_notifier;
	mtk_wdt->reboot_notifier.priority = 128;
	err = register_reboot_notifier(&mtk_wdt->reboot_notifier);
	if (err)
		dev_warn(dev, "cannot register reboot notifier (err=%d)\n", err);
	else
		dev_info(dev, "registered MTK RTC/WDT reboot notifier for PSCI reset\n");

	if (device_create_file(dev, &dev_attr_wdt_regs))
		dev_warn(dev, "failed to create wdt_regs sysfs\n");

	dev_info(dev, "Watchdog enabled (timeout=%d sec, nowayout=%d)\n",
		 mtk_wdt->wdt_dev.timeout, nowayout);

	wdt_data = of_device_get_match_data(dev);
	if (wdt_data) {
		err = toprgu_register_reset_controller(pdev,
						       wdt_data->toprgu_sw_rst_num);
		if (err)
			return err;
	}
	return 0;
}

#if defined(CONFIG_PM_SLEEP) && defined(CONFIG_MEDIATEK_WATCHDOG_PM)
static int mtk_wdt_suspend(struct device *dev)
{
	struct mtk_wdt_dev *mtk_wdt = dev_get_drvdata(dev);
	if (watchdog_hw_running(&mtk_wdt->wdt_dev))
		mtk_wdt_stop(&mtk_wdt->wdt_dev);

	return 0;
}

static int mtk_wdt_resume(struct device *dev)
{
	struct mtk_wdt_dev *mtk_wdt = dev_get_drvdata(dev);

	if (watchdog_hw_running(&mtk_wdt->wdt_dev)) {
		mtk_wdt_start(&mtk_wdt->wdt_dev);
		mtk_wdt_ping(&mtk_wdt->wdt_dev);
	}

	return 0;
}

static const struct dev_pm_ops mtk_wdt_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(mtk_wdt_suspend,
				mtk_wdt_resume)
};
#endif

static const struct of_device_id mtk_wdt_dt_ids[] = {
	{ .compatible = "mediatek,mt2712-wdt", .data = &mt2712_data },
	{ .compatible = "mediatek,mt6589-wdt" },
	{ .compatible = "mediatek,mt8183-wdt", .data = &mt8183_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_wdt_dt_ids);

static struct platform_driver mtk_wdt_driver = {
	.probe		= mtk_wdt_probe,
	.driver		= {
		.name		= DRV_NAME,
#if defined(CONFIG_PM_SLEEP) && defined(CONFIG_MEDIATEK_WATCHDOG_PM)
		.pm		= &mtk_wdt_pm_ops,
#endif
		.of_match_table	= mtk_wdt_dt_ids,
	},
};

module_platform_driver(mtk_wdt_driver);

module_param(timeout, uint, 0);
MODULE_PARM_DESC(timeout, "Watchdog heartbeat in seconds");

module_param(nowayout, bool, 0);
MODULE_PARM_DESC(nowayout, "Watchdog cannot be stopped once started (default="
			__MODULE_STRING(WATCHDOG_NOWAYOUT) ")");

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Matthias Brugger <matthias.bgg@gmail.com>");
MODULE_DESCRIPTION("Mediatek WatchDog Timer Driver");
MODULE_VERSION(DRV_VERSION);
