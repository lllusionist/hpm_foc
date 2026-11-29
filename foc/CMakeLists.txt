# Copyright (c) 2021 HPMicro
# SPDX-License-Identifier: BSD-3-Clause

cmake_minimum_required(VERSION 3.13)

# 硬件单精度浮点 ABI（必须在 find_package 之前设置，SDK 电机类例程均如此）
set(RV_ABI "ilp32f")
set(RV_ARCH "rv32imafc")

# 产物名，缺省为 demo（SDK application.cmake: if(NOT APP_NAME) set(APP_NAME demo)）
set(APP_NAME foc)

# SEGGER RTT 关闭: 其 SEGGER_RTT_Syscalls_GCC.c 强定义 _write, 会与 log.c
# 的 _write 重复定义导致 GCC/newlib 构建链接失败. 输出统一走 log.c 环形缓冲
# (UART). 若日后启用 RTT, 需同时排除该 syscall 文件并移除 tim.h 对它的依赖.
set(CONFIG_SEGGER_RTT 0)

# The application supplies its own DMA manager and uses the SDK SPI component.
set(CONFIG_DMA_MGR 0)
set(CONFIG_HPM_SPI 1)
set(CONFIG_FREERTOS 1)
set(CONFIG_CHERRYUSB 1)
set(CONFIG_USB_DEVICE 1)
set(CONFIG_USB_DEVICE_CDC_ACM 1)

# the following lines before "### END ###" are added during project localization
### START ###
set(ENV{HPM_SDK_BASE} "${CMAKE_CURRENT_SOURCE_DIR}/hpm_sdk_localized_for_hpm5e00evk")
set(LOCALIZED_BOARD "hpm5e00evk")
if(BOARD)
  if(NOT ${BOARD} MATCHES ${LOCALIZED_BOARD})
    message(FATAL_ERROR "ABORT:\n hpm sdk has been localized for ${LOCALIZED_BOARD} already.")
  endif()
endif()
set(BOARD ${LOCALIZED_BOARD})
### END ###

# The full application exceeds ILM in the SDK's default RAM layout.
# Preserve explicit HPM targets and the SDK's legacy CMAKE_BUILD_TYPE aliases.
string(TOLOWER "${CMAKE_BUILD_TYPE}" foc_build_type)
if(NOT HPM_BUILD_TYPE AND foc_build_type MATCHES "^(debug|release)?$")
  set(HPM_BUILD_TYPE flash_xip)
endif()

find_package(hpm-sdk REQUIRED HINTS $ENV{HPM_SDK_BASE})

project(foc)

# 关闭 SDK 的 hpm_debug_console.c：否则它的 _write 与 log.c 的 _write 重定义冲突。
# 副作用：board.h 不再提供 BOARD_CONSOLE_UART_* 宏，sys.c 里对应的初始化已移除。
sdk_compile_definitions(-DCONFIG_NDEBUG_CONSOLE=1)

# SPI 组件的非阻塞(DMA)收发接口被 #if USE_DMA_MGR 包着，不开这个宏就没有声明
sdk_compile_definitions(-DUSE_DMA_MGR=1)

# Match the SES debug configuration's optimization for real-time control.
if(CMAKE_BUILD_TYPE STREQUAL "debug")
  sdk_compile_options(-O1)
endif()

sdk_inc(core/inner/inc)
sdk_inc(core/outer/inc)
sdk_inc(hpm_sdk_localized_for_hpm5e00evk/components/dma_mgr)

sdk_app_src(core/inner/src/main.c)
sdk_app_src(core/inner/src/log.c)
sdk_app_src(core/inner/src/sys.c)
sdk_app_src(core/inner/src/adc.c)
sdk_app_src(core/inner/src/tim.c)
# CMake 的 HPM SDK 已编译 components/spi/hpm_spi.c。项目中的同名本地副本
# 仍由 SES 工程引用，但不能再加入 GCC/CMake 目标，否则会产生重复定义。
sdk_app_src(core/inner/src/dma.c)
sdk_app_src(core/inner/src/cdc_acm.c)
sdk_app_src(core/outer/src/foc.c)
sdk_app_src(core/outer/src/nfo.c)
sdk_app_src(core/outer/src/sensorless.c)
sdk_app_src(core/outer/src/foc_task.c)
sdk_app_src(core/outer/src/foc_cal.c)
sdk_app_src(core/outer/src/anticog.c)
sdk_app_src(core/outer/src/foc_ctrl.c)
sdk_app_src(core/outer/src/position_profile.c)
sdk_app_src(core/outer/src/encoder.c)
sdk_app_src(core/outer/src/config.c)
sdk_app_src(core/outer/src/flash.c)
sdk_app_src(core/outer/src/util.c)
sdk_app_src(core/outer/src/vofa.c)
sdk_app_src(core/outer/src/usb_driver.c)
sdk_app_src(core/outer/src/usb_protocol.c)

# 只用 SES, 不生成 IAR 工程
set(EXCLUDED_IDE_IAR 1)

# GCC/newlib-nano 构建需要显式链接 libm (sqrtf/cosf/sinf/fabsf 等)。
# SES 会自动链接其自带运行库, 故 emProject 无需此项; 这里只影响 CMake 构建。
sdk_link_libraries(m)

generate_ide_projects()
