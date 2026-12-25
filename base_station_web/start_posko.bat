@echo off
cd /d "%~dp0"
echo Menjalankan Posko Komando Base Station (Kelompok 53)...
start "" "http://localhost:8080"
python server.py
pause
