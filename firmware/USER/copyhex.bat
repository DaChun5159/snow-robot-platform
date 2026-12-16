@echo off
setlocal
cd /d "%~dp0\.."
for %%f in ("OBJ\*.hex") do (
    if exist "%%~f" copy /Y "%%~f" "." >nul
)
exit /b 0
