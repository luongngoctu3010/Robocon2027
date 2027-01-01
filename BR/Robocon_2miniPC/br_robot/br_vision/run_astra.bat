@echo off
cd /d "%~dp0"
REM CAM = so thu tu camera mau cua Astra Pro (thu 0 / 1 / 2 neu ra nham webcam laptop)
set CAM=2
python run_demo.py --astra --source %CAM% --width 640 --height 480
pause
