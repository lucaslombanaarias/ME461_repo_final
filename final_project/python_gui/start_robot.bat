@echo off
rem Robot Wi-Fi + GUI setup (Lab 6 Ex 6): ping the robot, telnet in and start tcpLVCOM, open minigolf_gui.py.
rem Double-click to run. Different robot? Change ROBOT_IP below.
set ROBOT_IP=192.168.1.60
cd /d "%~dp0"

:ping
echo Pinging %ROBOT_IP% ...
ping -n 2 -w 1000 %ROBOT_IP% | find "TTL=" >nul
if errorlevel 1 (
    echo.
    echo No answer from %ROBOT_IP%.
    echo  - Is the robot on? NuttX takes 10-15 s to boot after power on.
    echo  - Still nothing? Press EN on the ESP32 and wait 15 s.
    echo  - Is this PC on the same network as the robot?
    echo.
    pause
    goto ping
)
echo Robot answered.

py robot_connect.py %ROBOT_IP%
if errorlevel 9009 python robot_connect.py %ROBOT_IP%
rem GUI closed normally: close this window. Something failed: keep it open to read the error.
if errorlevel 1 pause
exit
