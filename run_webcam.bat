@echo off
cd /d %~dp0
rem USB webcam looking down at the table; cars = printed tags 10/11/12 (cars/tags). Usage: run_webcam.bat [webcam number] [height cm] [tag cm]
set CAM=%1
if "%CAM%"=="" set CAM=0
set H=%2
if "%H%"=="" set H=50
set T=%3
if "%T%"=="" set T=6
start "overhead" python cars\overhead.py --webcam %CAM% --height %H% --tag-cm %T% --port 8095
start "showcase" python showcase\server.py --cars showcase\cars.webcam.json --port 9000
timeout /t 4 >nul
start http://localhost:9000/webcam
