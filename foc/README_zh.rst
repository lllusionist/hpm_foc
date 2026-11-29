FOC 电机控制工程
=================

工程面向 HPM5E31，使用 FreeRTOS 控制永磁同步电机，支持编码器和非线性磁链观测器（NFO）两种角度来源。上位机通过 USB CDC 下发给定和参数，并采集波形。

目录
----

* ``core/inner`` 管理时钟、PWM、ADC、SPI、DMA 和 USB CDC。
* ``core/outer`` 包含电流环、速度环、位置环、标定、保护、NFO 和配置存储。
* ``tests`` 包含宿主机测试，可以离线验证观测器、启动状态机和 USB 协议。
* ``../tools/foc_scope`` 是 Python / PySide6 上位机，``../tools`` 还包含诊断和录波工具。
* ``hpm_sdk_localized_for_hpm5e00evk`` 是工程使用的本地化 HPM SDK。

构建
----

在仓库根目录运行以下命令。先将 ``GNURISCV_TOOLCHAIN_PATH`` 设为 HPM SDK 所用的 RISC-V GCC 工具链目录，并将 CMake、Ninja 和 Python 加入 PATH。

.. code-block:: console

   cmake -S foc -B foc/build_local -G Ninja
   cmake --build foc/build_local --parallel

默认目标为 Flash XIP，产物为 ``foc/build_local/output/foc.elf``。可以通过 ``-DHPM_BUILD_TYPE`` 显式选择 SDK 链接布局。

离线验证
--------

固件宿主测试需要 GCC 或 Clang。上位机测试依赖见 ``../tools/foc_scope/requirements.txt``。在仓库根目录的 PowerShell 中运行：

.. code-block:: powershell

   python -m unittest discover -s foc/tests -q
   $env:PYTHONPATH = "$PWD/tools/foc_scope"
   $env:QT_QPA_PLATFORM = "offscreen"
   python -m unittest discover -s tools/foc_scope/tests -q
   python -m unittest discover -s tools/tests -q
