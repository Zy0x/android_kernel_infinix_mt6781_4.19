#
# Makefile for trusty components
#

ccflags-y += -I$(srctree)/drivers/misc/mediatek/geniezone/public

obj-$(CONFIG_MTK_ENABLE_GENIEZONE) += trusty.o trusty-irq.o trusty-mem.o trusty-virtio.o trusty-ipc.o smcnr-table.o
ifeq ($(CONFIG_MT_GZ_TRUSTY_DEBUGFS),y)
obj-$(CONFIG_MTK_ENABLE_GENIEZONE) += trusty-debugfs.o
endif
