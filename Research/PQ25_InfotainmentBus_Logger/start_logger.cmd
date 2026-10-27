@echo off
cd /d "%~dp0"
set /p PORT=COM port (bijv COM18): 
if "%PORT%"=="" set PORT=COM18
py -3 -m pip show pyserial >nul 2>&1
if errorlevel 1 py -3 -m pip install pyserial
py -3 windows_serial_logger.py --port %PORT%
pause
