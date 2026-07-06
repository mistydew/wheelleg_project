@echo off
setlocal

set "SCRIPT_DIR=%~dp0"
set "PORT=5173"
set "URL=http://127.0.0.1:%PORT%/"

where python >nul 2>nul
if errorlevel 1 (
    echo [ERROR] Python was not found. Please install Python or add it to PATH.
    pause
    exit /b 1
)

powershell -NoProfile -Command "try { $r = Invoke-WebRequest -UseBasicParsing '%URL%api/status' -TimeoutSec 1; if ($r.StatusCode -eq 200) { exit 0 } } catch { exit 1 }" >nul 2>nul
if not errorlevel 1 (
    echo Existing server detected. Opening browser only.
    start "" "%URL%"
    exit /b 0
)

powershell -NoProfile -Command "if (Get-NetTCPConnection -LocalPort %PORT% -ErrorAction SilentlyContinue) { exit 0 } else { exit 1 }" >nul 2>nul
if not errorlevel 1 (
    set "PORT=5174"
    set "URL=http://127.0.0.1:5174/"
)

echo Starting Control Menu UI...
echo URL: %URL%
echo Root: %SCRIPT_DIR%
echo.
echo Click the web button to generate control\control_menu_user_config.c/.h.
echo Close this window to stop the local UI server.

start "" "%URL%"
python "%SCRIPT_DIR%server.py" --port %PORT%

endlocal
