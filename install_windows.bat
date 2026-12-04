@echo off

powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0install_windows.ps1" %*
if errorlevel 1 (
    echo.
    echo The installer stopped with an error, see the messages above.
    pause
    exit /b 1
)
pause
