@echo off
setlocal
set "RADAR_DIR=%~dp0XT-Toffuture-V2.11.6\XT-Toffuture"

if not exist "%RADAR_DIR%\Toffuture.exe" (
    echo Cannot find Toffuture.exe in "%RADAR_DIR%".
    pause
    exit /b 1
)

tasklist /FI "IMAGENAME eq Toffuture.exe" /NH 2>nul | find /I "Toffuture.exe" >nul
if not errorlevel 1 (
    echo Toffuture is already running. Use its existing window.
    echo Close the existing instance before restarting with this launcher.
    pause
    exit /b 0
)

pushd "%RADAR_DIR%" || exit /b 1
start "" /D "%RADAR_DIR%" "%RADAR_DIR%\Toffuture.exe" console
set "RADAR_EXIT=%ERRORLEVEL%"
popd
exit /b %RADAR_EXIT%
