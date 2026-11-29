FOC Motor Control
=================

This project runs field-oriented control for permanent-magnet synchronous motors on the HPM5E31 with FreeRTOS. It supports an encoder and a nonlinear flux observer (NFO) as angle sources. FOC Scope sends targets and configuration and receives waveform data over USB CDC.

Layout
------

* ``core/inner`` contains clock, PWM, ADC, SPI, DMA, and USB CDC code.
* ``core/outer`` contains the control loops, calibration, protection, NFO, and configuration storage.
* ``tests`` contains host tests for the observer, startup state machine, and command protocol.
* ``../tools/foc_scope`` is the Python and PySide6 desktop application. ``../tools`` also contains diagnostics and waveform utilities.
* ``hpm_sdk_localized_for_hpm5e00evk`` contains the SDK used by this project.

Build
-----

Run these commands from the repository root. Set ``GNURISCV_TOOLCHAIN_PATH`` to the RISC-V GCC toolchain directory used by the HPM SDK, and put CMake, Ninja, and Python on PATH.

.. code-block:: console

   cmake -S foc -B foc/build_local -G Ninja
   cmake --build foc/build_local --parallel

The default target is Flash XIP. The ELF is written to ``foc/build_local/output/foc.elf``. Use ``-DHPM_BUILD_TYPE`` to select another SDK linker layout explicitly.

Offline verification
--------------------

The firmware host tests require GCC or Clang. Desktop test dependencies are listed in ``../tools/foc_scope/requirements.txt``. Run the following from PowerShell at the repository root.

.. code-block:: powershell

   python -m unittest discover -s foc/tests -q
   $env:PYTHONPATH = "$PWD/tools/foc_scope"
   $env:QT_QPA_PLATFORM = "offscreen"
   python -m unittest discover -s tools/foc_scope/tests -q
   python -m unittest discover -s tools/tests -q
