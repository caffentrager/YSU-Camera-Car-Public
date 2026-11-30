@echo off
cd /d %~dp0
rem simulated cars (no camera needed): http://localhost:9000
start "overhead" python cars\overhead.py --demo --port 8095
start "showcase" python showcase\server.py --cars showcase\cars.demo.json --port 9000
timeout /t 4 >nul
start http://localhost:9000
