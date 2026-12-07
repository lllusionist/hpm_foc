@echo off
rem SDS800XHD oscilloscope host launcher
rem Double-click to run. Use --demo for hardware-free demo.
cd /d "%~dp0"
python sds_scope.py %*
if errorlevel 1 pause
