@echo off
cd /d "%~dp0"
REM CAM = so thu tu camera mau cua Astra Pro (giong trong run_astra.bat)
set CAM=2
python tune_hsv.py --source %CAM% --width 640 --height 480
pause
