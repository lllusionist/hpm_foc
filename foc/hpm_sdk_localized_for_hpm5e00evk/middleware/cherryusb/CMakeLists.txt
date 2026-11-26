# Copyright (c) 2021-2024 HPMicro
# SPDX-License-Identifier: BSD-3-Clause
#
# 本地化 SDK 只保留了 CherryUSB 的 device CDC ACM / FreeRTOS 子集
# (class/cdc、class/hub、core、common、osal、port/hpmicro)。
# 对照官方 SDK middleware/cherryusb/CMakeLists.txt 裁剪到本工程所需:
#   - device 端 CDC ACM (CONFIG_USB_DEVICE_CDC_ACM)
#   - FreeRTOS osal
# 不含 host 端 (port/ehci、class/msc 等目录已随 SDK 精简被删除)。

sdk_inc(common)
sdk_inc(osal)
sdk_inc(core)
sdk_inc(class/cdc)
sdk_inc(class/hub)
sdk_inc(port/hpmicro)

sdk_src(port/hpmicro/usb_glue_hpm.c)
sdk_src(core/usbotg_core.c)

if(CONFIG_USB_DEVICE_CDC OR CONFIG_USB_DEVICE_CDC_ACM OR CONFIG_USB_DEVICE_CDC_ECM)
  set(CONFIG_CHERRYUSB_DEVICE 1)
endif()

if(CONFIG_CHERRYUSB_DEVICE)
  sdk_src(core/usbd_core.c)
  sdk_src(port/hpmicro/usb_dc_hpm.c)
  sdk_src_ifdef(CONFIG_USB_DEVICE_CDC class/cdc/usbd_cdc_acm.c)  ## legacy for old version
  sdk_src_ifdef(CONFIG_USB_DEVICE_CDC_ACM class/cdc/usbd_cdc_acm.c)
  sdk_src_ifdef(CONFIG_USB_DEVICE_CDC_ECM class/cdc/usbd_cdc_ecm.c)
endif()

if(CONFIG_FREERTOS)
  sdk_src(osal/usb_osal_freertos.c)
endif()
