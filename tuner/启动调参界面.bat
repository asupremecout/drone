@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo 正在清理旧的调参服务进程...
powershell -NoProfile -Command "Get-CimInstance Win32_Process | Where-Object { $_.Name -eq 'python.exe' -and $_.CommandLine -like '*tuner_server.py*' } | ForEach-Object { Stop-Process -Id $_.ProcessId -Force -ErrorAction SilentlyContinue }"
timeout /t 1 /nobreak >nul
echo 正在启动 SafetyV2 飞控调试架调参台...
echo 请确保 ST-Link 已连接遥控器，浏览器将自动打开 http://127.0.0.1:8765
python tuner_server.py
pause
