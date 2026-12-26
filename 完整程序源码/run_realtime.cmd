@echo off
setlocal
python -u "%~dp0tools\live\run_realtime.py" %*
exit /b %errorlevel%
