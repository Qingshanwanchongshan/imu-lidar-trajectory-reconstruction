@echo off
setlocal
py -3.12 -c "import sys, numpy; sys.exit(sys.maxsize <= 2**32)" >nul 2>&1
if not errorlevel 1 goto launcher
python -c "import sys, numpy; sys.exit(sys.version_info[:2] != (3, 12) or sys.maxsize <= 2**32)" >nul 2>&1
if errorlevel 1 (
    echo XT-M60 requires 64-bit Python 3.12 with NumPy on PATH or via py -3.12. 1>&2
    exit /b 2
)
python -u "%~dp0tools\capture_sync.py" %*
exit /b %errorlevel%
:launcher
py -3.12 -u "%~dp0tools\capture_sync.py" %*
exit /b %errorlevel%
