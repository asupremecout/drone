@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo 启动 SafetyV2 飞行录制与回放控制台 (http://127.0.0.1:8767) ...
python flight_studio.py
pause
