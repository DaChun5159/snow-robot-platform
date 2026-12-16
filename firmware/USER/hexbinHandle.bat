@echo off
setlocal
cd /d "%~dp0\.."
del /q *.hex >nul 2>nul
del /q *.bin >nul 2>nul
exit /b 0
