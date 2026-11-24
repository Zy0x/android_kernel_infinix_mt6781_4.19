/*
 * @file   silead_fp_mtk.c
 * @brief  Contains silead_fp device implements for Mediatek platform.
 *
 *
 * Copyright 2016-2017 Slead Inc.
 *
 * The code contained herein is licensed under the GNU General Public
 * License. You may obtain a copy of the GNU General Public License
 * Version 2 or later at the following locations:
 *
 * http://www.opensource.org/licenses/gpl-license.html
 * http://www.gnu.org/copyleft/gpl.html
 *
 * ------------------- Revision History ------------------------------
 * <author>    <date>   <version>     <desc>
 * Bill Yu    2018/5/2    0.1.0      Init version
 * Bill Yu    2018/5/20   0.1.1      Default wait 3ms after reset
 * Bill Yu    2018/6/5    0.1.2      Support chip enter power down
 * Bill Yu    2018/6/27   0.1.3      Expand pwdn I/F
 *
 */

#ifdef BSP_SIL_PLAT_MTK

#ifndef __SILEAD_FP_MTK__
#define __SILEAD_FP_MTK__

#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/pinctrl/consumer.h>
#include <linux/regulator/consumer.h>
//#include "nt_smc_call.h"
#include <linux/gpio.h>
#include <upmu_common.h>

#if !defined(CONFIG_MTK_CLKMGR)
#include <linux/clk.h>
#endif	/* !defined(CONFIG_MTK_CLKMGR) */

#if (!defined(CONFIG_SILEAD_FP_PLATFORM))
//#include "mtk_spi.h"
//#include "mtk_spi_hal.h"

struct mt_spi_t {
    struct platform_device *pdev;
    void __iomem *regs;
    int irq;
    int running;
    u32 pad_macro;
    struct wakeup_source *wk_lock;
    struct mt_chip_conf *config;
    struct spi_master *master;

    struct spi_transfer *cur_transfer;
    struct spi_transfer *next_transfer;

    spinlock_t lock;
    struct list_head queue;
#if !defined(CONFIG_MTK_CLKMGR)
    struct clk *clk_main;	/* main clock for spi bus */
#endif				/* !defined(CONFIG_MTK_LEGACY) */
};

extern void mt_spi_enable_master_clk(struct spi_device *spidev);
extern void mt_spi_disable_master_clk(struct spi_device *spidev);
#endif /* !CONFIG_SILEAD_FP_PLATFORM */

#define FP_IRQ_OF  "sil,silead_fp-pins"
#define FP_PINS_OF "sil,silead_fp-pins"
#define SIL_COMPATIBLE_NODE "mediatek,finger-fp"
static int SIL_LDO_DISBALE;
int vmch_enable =0;
const static uint8_t TANAME[] = { 0x51, 0x1E, 0xAD, 0x0D, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };

static irqreturn_t silfp_irq_handler(int irq, void *dev_id);
static void silfp_work_func(struct work_struct *work);
static int silfp_input_init(struct silfp_data *fp_dev);

/* -------------------------------------------------------------------- */
/*                            power supply                              */
/* -------------------------------------------------------------------- */
static int silfp_hw_poweron(struct silfp_data *fp_dev)
{
    int err = 0;
    //LOG_MSG_DEBUG(INFO_LOG, "[%s] enter.\n", __func__);

#ifdef BSP_SIL_POWER_SUPPLY_REGULATOR
    /* Power control by Regulators(LDO) */
	if( SIL_LDO_DISBALE == 0 ) {
	    LOG_MSG_DEBUG(INFO_LOG, "%s: enter :%d \n", __func__, err);
	    if ( fp_dev->avdd_ldo ) {
	        if (regulator_count_voltages(fp_dev->avdd_ldo) > 0) {
	            err = regulator_set_voltage(fp_dev->avdd_ldo, AVDD_MIN, AVDD_MAX);	/*set 2.8v*/
	            LOG_MSG_DEBUG(INFO_LOG, "%s: set voltage :%d \n", __func__, err);
	        }
	        if (fp_dev->power_is_off) {
	            err = regulator_enable(fp_dev->avdd_ldo);	/*enable regulator*/
	            LOG_MSG_DEBUG(INFO_LOG, "%s: regulator_enable :%d \n", __func__, err);
	            if (err) {
	                goto last;
	            }
	        }
	    }
	    if ( fp_dev->vddio_ldo ) {
		LOG_MSG_DEBUG(INFO_LOG, "%s: set vddio:%d \n", __func__, err);
	        if (regulator_count_voltages(fp_dev->vddio_ldo) > 0) {
	            err = regulator_set_voltage(fp_dev->vddio_ldo, VDDIO_MIN, VDDIO_MAX);	/*set 1.8v*/
	            if (err) {
	                goto last;
	            }
	        }
	        if (fp_dev->power_is_off) {
	            err = regulator_enable(fp_dev->vddio_ldo);	/*enable regulator*/
	            if (err) {
	                goto last;
	            }
	        }
	    }
	}
#endif /* BSP_SIL_POWER_SUPPLY_REGULATOR */

    /* Power control by GPIOs pins_avdd_h means high, pins_vddio_h means low  */
	if( SIL_LDO_DISBALE == 1 ) {/* BSP_SIL_POWER_SUPPLY_PINCTRL */
		if ( fp_dev->pin.pins_avdd_h ) {
			err = pinctrl_select_state(fp_dev->pin.pinctrl, fp_dev->pin.pins_avdd_h);
			if (err) {
				goto last;
			}
		}
	}

#ifdef BSP_SIL_POWER_SUPPLY_GPIO
    if ( fp_dev->avdd_port > 0 ) {
        err = gpio_direction_output(fp_dev->avdd_port, 1);
        if (err) {
            goto last;
        }
    }
    if ( fp_dev->vddio_port > 0 ) {
        err = gpio_direction_output(fp_dev->vddio_port, 1);
        if (err) {
            goto last;
        }
    }
#endif /* BSP_SIL_POWER_SUPPLY_GPIO */
    fp_dev->power_is_off = 0;

last:
    LOG_MSG_DEBUG(INFO_LOG, "%s: power supply ret:%d \n", __func__, err);
    return err;
}

static void silfp_hw_poweroff(struct silfp_data *fp_dev)
{
    LOG_MSG_DEBUG(INFO_LOG, "[%s] enter.\n", __func__);
#ifdef BSP_SIL_POWER_SUPPLY_REGULATOR
	if( SIL_LDO_DISBALE == 0 ) {
	    /* Power control by Regulators(LDO) */
	    if ( fp_dev->avdd_ldo && !fp_dev->power_is_off && (regulator_is_enabled(fp_dev->avdd_ldo) > 0)) {
	        regulator_disable(fp_dev->avdd_ldo);    /*disable regulator*/
	    }
	    if ( fp_dev->vddio_ldo && !fp_dev->power_is_off && (regulator_is_enabled(fp_dev->vddio_ldo) > 0)) {
	        regulator_disable(fp_dev->vddio_ldo);   /*disable regulator*/
	    }
	}
#endif /* BSP_SIL_POWER_SUPPLY_REGULATOR */

    /* Power control by GPIOs */
    //fp_dev->pin.pins_avdd_h = NULL;
    //fp_dev->pin.pins_vddio_h = NULL;
	/* Power control by GPIOs pins_avdd_h means high, pins_vddio_h means low  */
	if (SIL_LDO_DISBALE == 1) { /* BSP_SIL_POWER_SUPPLY_PINCTRL */
		int err = -1;
		if ( fp_dev->pin.pins_vddio_h ) {
			err = pinctrl_select_state(fp_dev->pin.pinctrl, fp_dev->pin.pins_vddio_h);
			if (err) {
			 LOG_MSG_DEBUG(ERR_LOG, "[%s] enter,pinctrl_select_state fail\n", __func__);
			}
		}
	}

#ifdef BSP_SIL_POWER_SUPPLY_GPIO
    if ( fp_dev->avdd_port > 0 ) {
        gpio_direction_output(fp_dev->avdd_port, 0);
    }
    if ( fp_dev->vddio_port > 0 ) {
        gpio_direction_output(fp_dev->vddio_port, 0);
    }
#endif /* BSP_SIL_POWER_SUPPLY_GPIO */
    fp_dev->power_is_off = 1;
}

static void silfp_power_deinit(struct silfp_data *fp_dev)
{
    LOG_MSG_DEBUG(INFO_LOG, "[%s] enter.\n", __func__);
#ifdef BSP_SIL_POWER_SUPPLY_REGULATOR
	if (SIL_LDO_DISBALE == 0 ) {
	    /* Power control by Regulators(LDO) */
	    if ( fp_dev->avdd_ldo ) {
	        if (!fp_dev->power_is_off)
	            regulator_disable(fp_dev->avdd_ldo);	/*disable regulator*/
	        regulator_put(fp_dev->avdd_ldo);
	        fp_dev->avdd_ldo = NULL;
	    }
	    if ( fp_dev->vddio_ldo ) {
	        if (!fp_dev->power_is_off)
	            regulator_disable(fp_dev->vddio_ldo);	/*disable regulator*/
	        regulator_put(fp_dev->vddio_ldo);
	        fp_dev->vddio_ldo = NULL;
	    }
	    fp_dev->power_is_off = 1;
	}
#endif /* BSP_SIL_POWER_SUPPLY_REGULATOR */

	if (SIL_LDO_DISBALE == 1 ) { /* BSP_SIL_POWER_SUPPLY_PINCTRL */
	    /* Power control by GPIOs */
	    fp_dev->pin.pins_avdd_h = NULL;
	    fp_dev->pin.pins_vddio_h = NULL;
	}

#ifdef BSP_SIL_POWER_SUPPLY_GPIO
    if ( fp_dev->avdd_port > 0 ) {
        gpio_direction_output(fp_dev->avdd_port, 0);
        gpio_free(fp_dev->avdd_port);
        fp_dev->avdd_port = 0;
    }
    if ( fp_dev->vddio_port > 0 ) {
        gpio_direction_output(fp_dev->vddio_port, 0);
        gpio_free(fp_dev->vddio_port);
        fp_dev->vddio_port = 0;
    }
#endif /* BSP_SIL_POWER_SUPPLY_GPIO */
}

/* -------------------------------------------------------------------- */
/*                            hardware reset                            */
/* -------------------------------------------------------------------- */
static void silfp_hw_reset(struct silfp_data *fp_dev, u8 delay)
{
    LOG_MSG_DEBUG(INFO_LOG, "[%s] enter, port=%d\n", __func__, fp_dev->rst_port);

    //if ( fp_dev->rst_port > 0 ) {
    pinctrl_select_state(fp_dev->pin.pinctrl, fp_dev->pin.pins_rst_l);
    mdelay((delay?delay:5)*RESET_TIME_MULTIPLE);
    pinctrl_select_state(fp_dev->pin.pinctrl, fp_dev->pin.pins_rst_h);

    mdelay((delay?delay:3)*RESET_TIME_MULTIPLE);
    //}
}

static int silfp_set_spi_cs_low(struct silfp_data *fp_dev)
{
    int ret = 0;
#ifdef BSP_SIL_CTRL_SPI
    struct pinctrl_state *spi_cs = pinctrl_lookup_state(fp_dev->pin.pinctrl, "tran_fp_spi_default");
    if (IS_ERR(spi_cs)) {
        spi_cs = pinctrl_lookup_state(fp_dev->pin.pinctrl, "cs-low");
    }

    if (IS_ERR(spi_cs)) {
        ret = PTR_ERR(spi_cs);
        pr_info("%s can't find silfp cs-low or tran_fp_spi_default\n", __func__);
        return 0; /* non-fatal on Transsion hardware */
    }

    pinctrl_select_state(fp_dev->pin.pinctrl, spi_cs);
    LOG_MSG_DEBUG(DBG_LOG, "%s set spi cs low\n", __func__);
#endif /* BSP_SIL_CTRL_SPI */
    return ret;
}

/* -------------------------------------------------------------------- */
/*                            power  down                               */
/* -------------------------------------------------------------------- */
static void silfp_pwdn(struct silfp_data *fp_dev, u8 flag_avdd)
{
    LOG_MSG_DEBUG(INFO_LOG, "[%s] enter, port=%d\n", __func__, fp_dev->rst_port);

    if (SIFP_PWDN_FLASH == flag_avdd) {
        silfp_hw_poweroff(fp_dev);
        msleep(200*RESET_TIME_MULTIPLE);
        silfp_hw_poweron(fp_dev);
    }

    pinctrl_select_state(fp_dev->pin.pinctrl, fp_dev->pin.pins_rst_l);

    if (SIFP_PWDN_POWEROFF == flag_avdd) {
        silfp_hw_poweroff(fp_dev);
        silfp_set_spi_cs_low(fp_dev);
    }
}

/* -------------------------------------------------------------------- */
/*                         init/deinit functions                        */
/* -------------------------------------------------------------------- */
static int silfp_parse_dts(struct silfp_data* fp_dev)
{
#ifdef CONFIG_OF
    struct device_node *node = NULL;
    struct platform_device *pdev = NULL;
    struct device *dev = NULL;
    int  ret;

    if (fp_dev->spi && fp_dev->spi->dev.of_node)
        node = fp_dev->spi->dev.of_node;
    if (!node)
        node = of_find_compatible_node(NULL, NULL, FP_PINS_OF);
    if (!node)
        node = of_find_compatible_node(NULL, NULL, SIL_COMPATIBLE_NODE);
    if (!node)
        node = of_find_compatible_node(NULL, NULL, "tran_fp");

    if (node) {
        pdev = of_find_device_by_node(node);
    }
    dev = pdev ? &pdev->dev : (fp_dev->spi ? &fp_dev->spi->dev : NULL);
    if (!dev) {
        LOG_MSG_DEBUG(ERR_LOG, "%s can not find valid device or spi dev \n", __func__);
        return -1;
    }

	ret = of_property_read_u32(node, "sil,ldo_disable", &SIL_LDO_DISBALE);
	if (ret) {
		SIL_LDO_DISBALE = 0;
	}

    /* get silead irq_gpio resource */
    fp_dev->irq_gpio = of_get_named_gpio(node, "sil,silead_irq", 0);
    if (!gpio_is_valid(fp_dev->irq_gpio))
        fp_dev->irq_gpio = of_get_named_gpio(node, "irq-gpio-std", 0);
    if (!gpio_is_valid(fp_dev->irq_gpio))
        fp_dev->irq_gpio = of_get_named_gpio(node, "irq-gpio", 0);
    if (!gpio_is_valid(fp_dev->irq_gpio) && pdev && pdev->dev.of_node)
        fp_dev->irq_gpio = of_get_named_gpio(pdev->dev.of_node, "sil,silead_irq", 0);

    if (!gpio_is_valid(fp_dev->irq_gpio)) {
		LOG_MSG_DEBUG(ERR_LOG, "%s IRQ GPIO invalid \n", __func__);
		return -1;
	}

    /* get reset gpio resource */
    fp_dev->rst_port = of_get_named_gpio(node, "reset-gpio-std", 0);
    if (!gpio_is_valid(fp_dev->rst_port))
        fp_dev->rst_port = of_get_named_gpio(node, "reset-gpio", 0);

    /* get interrupt port: prefer DT interrupt mapping, fall back to gpio */
    fp_dev->int_port = irq_of_parse_and_map(node, 0);
    if (fp_dev->int_port <= 0)
        fp_dev->int_port = gpio_to_irq(fp_dev->irq_gpio);
    LOG_MSG_DEBUG(INFO_LOG, "%s, irq = %d, rst_port = %d\n", __func__, fp_dev->int_port, fp_dev->rst_port);

    if (IS_ERR_OR_NULL(fp_dev->pin.pinctrl)) {
        fp_dev->pin.pinctrl = devm_pinctrl_get(dev);
        if (IS_ERR(fp_dev->pin.pinctrl) && fp_dev->spi)
            fp_dev->pin.pinctrl = devm_pinctrl_get(&fp_dev->spi->dev);
        if (IS_ERR(fp_dev->pin.pinctrl)) {
            ret = PTR_ERR(fp_dev->pin.pinctrl);
            fp_dev->pin.pinctrl = NULL;
            LOG_MSG_DEBUG(ERR_LOG, "%s can't find silfp pinctrl\n", __func__);
            return ret;
        }
    }

    if (IS_ERR_OR_NULL(fp_dev->pin.pins_irq)) {
        fp_dev->pin.pins_irq = pinctrl_lookup_state(fp_dev->pin.pinctrl, "irq-init");
        if (IS_ERR(fp_dev->pin.pins_irq))
            fp_dev->pin.pins_irq = pinctrl_lookup_state(fp_dev->pin.pinctrl, "tran_fp_pin_irq");
        if (IS_ERR(fp_dev->pin.pins_irq)) {
            ret = PTR_ERR(fp_dev->pin.pins_irq);
            fp_dev->pin.pins_irq = NULL;
            LOG_MSG_DEBUG(ERR_LOG, "%s can't find silfp pins_irq\n", __func__);
            return ret;
        }
    }

    if (IS_ERR_OR_NULL(fp_dev->pin.pins_rst_h)) {
        fp_dev->pin.pins_rst_h = pinctrl_lookup_state(fp_dev->pin.pinctrl, "rst-high");
        if (IS_ERR(fp_dev->pin.pins_rst_h))
            fp_dev->pin.pins_rst_h = pinctrl_lookup_state(fp_dev->pin.pinctrl, "tran_fp_reset_high");
        if (IS_ERR(fp_dev->pin.pins_rst_h)) {
            ret = PTR_ERR(fp_dev->pin.pins_rst_h);
            fp_dev->pin.pins_rst_h = NULL;
            LOG_MSG_DEBUG(ERR_LOG, "%s can't find silfp rst-high\n", __func__);
            return ret;
        }
    }

    if (IS_ERR_OR_NULL(fp_dev->pin.pins_rst_l)) {
        fp_dev->pin.pins_rst_l = pinctrl_lookup_state(fp_dev->pin.pinctrl, "rst-low");
        if (IS_ERR(fp_dev->pin.pins_rst_l))
            fp_dev->pin.pins_rst_l = pinctrl_lookup_state(fp_dev->pin.pinctrl, "tran_fp_reset_low");
        if (IS_ERR(fp_dev->pin.pins_rst_l)) {
            ret = PTR_ERR(fp_dev->pin.pins_rst_l);
            fp_dev->pin.pins_rst_l = NULL;
            LOG_MSG_DEBUG(ERR_LOG, "%s can't find silfp rst-low\n", __func__);
            return ret;
        }
    }

	if( SIL_LDO_DISBALE == 0 ) {
	    ret = of_property_read_u32(node,"vmch_enable",&vmch_enable );
		if (ret) {
			vmch_enable = 1;
	    }
	}
    /* Get power settings */

	if( SIL_LDO_DISBALE == 1 ) { /* BSP_SIL_POWER_SUPPLY_PINCTRL */
		fp_dev->pin.pins_avdd_h = pinctrl_lookup_state(fp_dev->pin.pinctrl, "power_high");
	    if (IS_ERR_OR_NULL(fp_dev->pin.pins_avdd_h)) {
	        fp_dev->pin.pins_avdd_h = NULL;
	        LOG_MSG_DEBUG(ERR_LOG, "%s can't find silfp avdd-enable\n", __func__);
	    }

	    fp_dev->pin.pins_vddio_h = pinctrl_lookup_state(fp_dev->pin.pinctrl, "power_low");
	    if (IS_ERR_OR_NULL(fp_dev->pin.pins_vddio_h)) {
	        fp_dev->pin.pins_vddio_h = NULL;
	        LOG_MSG_DEBUG(ERR_LOG, "%s can't find silfp vddio-enable\n", __func__);
	    }
	}

#ifdef BSP_SIL_POWER_SUPPLY_REGULATOR
	if ( SIL_LDO_DISBALE == 0 && !fp_dev->avdd_ldo ) {
		if (vmch_enable == 1) {
		    fp_dev->avdd_ldo = regulator_get(&fp_dev->spi->dev, "vmch");
		} else {
	        fp_dev->avdd_ldo = regulator_get(&fp_dev->spi->dev, "dvdd");
		}
        if (IS_ERR_OR_NULL(fp_dev->avdd_ldo)) {
            fp_dev->avdd_ldo = regulator_get(&fp_dev->spi->dev, "vmch");
        }
        if (IS_ERR(fp_dev->avdd_ldo)) {
            LOG_MSG_DEBUG(ERR_LOG, "%s regulator_get failed: %ld\n", __func__, PTR_ERR(fp_dev->avdd_ldo));
            fp_dev->avdd_ldo = NULL;
        }
	}
#endif /* BSP_SIL_POWER_SUPPLY_REGULATOR */

#if (!defined(CONFIG_SILEAD_FP_PLATFORM))
    if ( fp_dev->spi->dev.of_node ) {
        /* Get the SPI ID (#1-6) */
        ret = of_property_read_u32(fp_dev->spi->dev.of_node,"spi-id", &fp_dev->pin.spi_id);
        if (ret) {
            fp_dev->pin.spi_id = 0;
            pr_info("Error getting spi_id\n");
        }
        ret = of_property_read_u32(fp_dev->spi->dev.of_node,"spi-irq", &fp_dev->pin.spi_irq);
        if (ret) {
            fp_dev->pin.spi_irq = 0;
            pr_info("Error getting spi_irq\n");
        }
        ret = of_property_read_u32(fp_dev->spi->dev.of_node,"spi-reg", &fp_dev->pin.spi_reg);
        if (ret) {
            fp_dev->pin.spi_reg = 0;
            pr_info("Error getting spi_reg\n");
        }
    }

    LOG_MSG_DEBUG(INFO_LOG, "EXIT  %s\n", __func__);
#endif /* !CONFIG_SILEAD_FP_PLATFORM */
#endif /* CONFIG_OF */
    return 0;
}

/* -------------------------------------------------------------------- */
/*                 set spi to default status                            */
/* -------------------------------------------------------------------- */
static int silfp_set_spi_default_status (struct silfp_data *fp_dev)
{
    int ret = 0;
#ifdef BSP_SIL_CTRL_SPI
	fp_dev->pin.spi_default = pinctrl_lookup_state(fp_dev->pin.pinctrl, "spi-default");
	if (IS_ERR(fp_dev->pin.spi_default)) {
        fp_dev->pin.spi_default = pinctrl_lookup_state(fp_dev->pin.pinctrl, "tran_fp_spi_default");
    }
	if (!IS_ERR_OR_NULL(fp_dev->pin.spi_default)) {
        pinctrl_select_state(fp_dev->pin.pinctrl, fp_dev->pin.spi_default);
        LOG_MSG_DEBUG(DBG_LOG, "set spi default status");
    }
#endif /* BSP_SIL_CTRL_SPI */
    return ret;
}

static int silfp_set_spi(struct silfp_data *fp_dev, bool enable)
{
#if (!defined(CONFIG_SILEAD_FP_PLATFORM))
#if (!defined(CONFIG_MT_SPI_FPGA_ENABLE))
#if defined(CONFIG_MTK_CLKMGR)
    if ( enable && !atomic_read(&fp_dev->spionoff_count) ) {
        atomic_inc(&fp_dev->spionoff_count);
        enable_clock(MT_CG_PERI_SPI0, "spi");
    } else if (!enable && atomic_read(&fp_dev->spionoff_count)) {
        atomic_dec(&fp_dev->spionoff_count);
        disable_clock(MT_CG_PERI_SPI0, "spi");
    }
    LOG_MSG_DEBUG(DBG_LOG, "[%s] done\n",__func__);
#else
    if (!fp_dev || !fp_dev->spi)
        return -EINVAL;

    if (enable) {
        if (!atomic_read(&fp_dev->spionoff_count)) {
            atomic_inc(&fp_dev->spionoff_count);
            mt_spi_enable_master_clk(fp_dev->spi);
        }
    } else {
        if (atomic_read(&fp_dev->spionoff_count)) {
            atomic_dec(&fp_dev->spionoff_count);
            mt_spi_disable_master_clk(fp_dev->spi);
        }
    }
    LOG_MSG_DEBUG(DBG_LOG, "[%s] done (enable=%d).\n", __func__, enable);
#endif /* CONFIG_MTK_CLKMGR */
#endif /* !CONFIG_MT_SPI_FPGA_ENABLE */
#endif /* !CONFIG_SILEAD_FP_PLATFORM */
    return 0;
}

static int silfp_resource_init(struct silfp_data *fp_dev, struct fp_dev_init_t *dev_info)
{
    int status = 0;
    int ret;

    if (atomic_read(&fp_dev->init)) {
        atomic_inc(&fp_dev->init);
        LOG_MSG_DEBUG(DBG_LOG, "[%s] dev already init(%d).\n",__func__,atomic_read(&fp_dev->init));
        return status;
    }

    status = silfp_parse_dts(fp_dev);
    if (status < 0){
        goto err;
    }
    if (fp_dev->power_is_off) {
        status = silfp_hw_poweron(fp_dev);
        if (status < 0){
            goto err;
        }
    }
    /*fp_dev->int_port = of_get_named_gpio(fp_dev->spi->dev.of_node, "irq-gpios", 0);
    fp_dev->rst_port = of_get_named_gpio(fp_dev->spi->dev.of_node, "rst-gpios", 0); */
    LOG_MSG_DEBUG(INFO_LOG, "[%s] int_port %d, rst_port %d.\n",__func__,fp_dev->int_port,fp_dev->rst_port);
    /*if (fp_dev->int_port > 0 ) {
        gpio_free(fp_dev->int_port);
    }

    if (fp_dev->rst_port > 0 ) {
        gpio_free(fp_dev->rst_port);
    }*/
    pinctrl_select_state(fp_dev->pin.pinctrl, fp_dev->pin.pins_irq);
    fp_dev->irq = fp_dev->int_port; //gpio_to_irq(fp_dev->int_port);
    fp_dev->irq_is_disable = 0;

    ret  = request_irq(fp_dev->irq,
                       silfp_irq_handler,
                       IRQ_TYPE_EDGE_RISING, //IRQ_TYPE_LEVEL_HIGH, //irq_table[ts->int_trigger_type],
                       "silfp",
                       fp_dev);
    if ( ret < 0 ) {
        LOG_MSG_DEBUG(ERR_LOG, "[%s] Filed to request_irq (%d), ert=%d",__func__,fp_dev->irq, ret);
        status = -ENODEV;
        goto err_irq;
    } else {
        LOG_MSG_DEBUG(INFO_LOG,"[%s] Enable_irq_wake.\n",__func__);
        enable_irq_wake(fp_dev->irq);
        silfp_irq_disable(fp_dev);
    }

    ret = 0;
    if ((IS_ERR_OR_NULL(fp_dev->pin.pins_rst_l) || IS_ERR_OR_NULL(fp_dev->pin.pins_rst_h)) && fp_dev->rst_port > 0) {
        ret = gpio_request(fp_dev->rst_port, "SILFP_RST_PIN");
        if (ret < 0) {
            LOG_MSG_DEBUG(ERR_LOG, "[%s] GPIO=%d request failed (%d)\n", __func__, (s32)fp_dev->rst_port, ret);
            ret = 0;
        }
    }
    if (!IS_ERR_OR_NULL(fp_dev->pin.pins_rst_l)) {
        pinctrl_select_state(fp_dev->pin.pinctrl, fp_dev->pin.pins_rst_l);
    }

    mdelay(5);

    /* Pull RST high to enable Silead sensor */
    if (!IS_ERR_OR_NULL(fp_dev->pin.pins_rst_h)) {
        pinctrl_select_state(fp_dev->pin.pinctrl, fp_dev->pin.pins_rst_h);
    }
    mdelay(3);

    silfp_set_spi_default_status(fp_dev);

    if (!ret) {
        if (silfp_input_init(fp_dev)) {
            goto err_input;
        }
        atomic_set(&fp_dev->init,1);
    }

    dev_info->reserve = PKG_SIZE;
    dev_info->reserve <<= 12;

    if (dev_info) {
        if (fp_dev->pin.spi_id) {
            dev_info->dev_id = (uint8_t)fp_dev->pin.spi_id;
        }
        dev_info->reserve |= fp_dev->pin.spi_irq & 0x0FFF;
        dev_info->reg = fp_dev->pin.spi_reg ? fp_dev->pin.spi_reg : 0x1100a000;
        memcpy(dev_info->ta, TANAME, sizeof(dev_info->ta));
    }

    return status;

err_input:
    if (fp_dev->rst_port > 0 ) {
        //gpio_free(fp_dev->rst_port);
    }

    free_irq(fp_dev->irq, fp_dev);
    if (gpio_is_valid(fp_dev->irq_gpio))
        gpio_direction_input(fp_dev->irq_gpio);
    else if (fp_dev->int_port)
        gpio_direction_input(fp_dev->int_port);

err_irq:
    //gpio_free(fp_dev->int_port);

err:
    fp_dev->int_port = 0;
    fp_dev->rst_port = 0;

    return status;
}

#endif /* __SILEAD_FP_MTK__ */

#endif /* BSP_SIL_PLAT_MTK */

/* End of file spilead_fp_mtk.c */
