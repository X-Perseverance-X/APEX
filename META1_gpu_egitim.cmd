@echo off
cd /d "%~dp0"
powershell.exe -NoProfile -File "%~dp0robot_learning\tools\launch_gpu_training.ps1"
if errorlevel 1 pause
