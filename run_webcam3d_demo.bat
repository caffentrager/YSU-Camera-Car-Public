@echo off
cd /d %~dp0
rem No webcam needed: synthetic tags over a table (http://localhost:9100)
python webcam3d\app.py --demo
pause
