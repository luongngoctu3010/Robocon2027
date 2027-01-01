@echo off
cd /d "%~dp0"
REM CAM = so thu tu camera mau cua Astra Pro (chay run_check.bat de biet so dung: 0 / 1 / 2)
set CAM=2

REM --- Che do 1: Test tai cho (chua noi UDP STM32) ---
python run_demo.py --astra --source %CAM% --width 640 --height 480

REM --- Che do 2: Chay that gui JSON qua UDP xuong STM32F767 (bo REM de bat) ---
REM python run_demo.py --astra --source %CAM% --width 640 --height 480 --udp 192.168.1.100:5005 --udp-listen 5006

REM --- Che do 3: Chay that gui CSV gon cho STM32 sscanf (bo REM de bat) ---
REM python run_demo.py --astra --source %CAM% --width 640 --height 480 --udp 192.168.1.100:5005 --udp-format csv --udp-listen 5006
pause
