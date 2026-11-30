@echo off
cd /d %~dp0
rem USB webcam -> AprilTags -> 3D (http://localhost:9100). Options: run_webcam3d.bat --webcam 1 --tag-cm 6 --fov 70
python webcam3d\app.py %*
pause
