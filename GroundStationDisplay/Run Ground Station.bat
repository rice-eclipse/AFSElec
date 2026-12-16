@echo off
setlocal EnableDelayedExpansion
rem Double-click to open the ground station display.
rem Finds a working Python (skipping the Microsoft Store "python" stub), installs the
rem packages the first time if they're missing, then starts the window without a console.
cd /d "%~dp0"

rem Pick the first interpreter that actually runs code.
set "PY="
for %%P in (py python python3) do (
    if not defined PY (
        %%P -c "import sys" >nul 2>&1 && set "PY=%%P"
    )
)
if not defined PY (
    echo Could not find Python. Install it from https://www.python.org/downloads/
    echo and tick "Add python.exe to PATH" during setup.
    pause
    exit /b 1
)

rem Resolve the real python.exe so pip and pythonw use the same install.
for /f "usebackq delims=" %%E in (`%PY% -c "import sys;print(sys.executable)"`) do set "PYEXE=%%E"

"%PYEXE%" -c "import dearpygui, serial" >nul 2>&1
if errorlevel 1 (
    echo Installing required Python packages...
    "%PYEXE%" -m pip install -r requirements.txt
    if errorlevel 1 (
        echo.
        echo Package install failed.
        pause
        exit /b 1
    )
)

rem Prefer pythonw.exe (no console window); fall back to python.exe if it's missing.
for %%D in ("%PYEXE%") do set "PYW=%%~dpDpythonw.exe"
if not exist "%PYW%" set "PYW=%PYEXE%"

start "" "%PYW%" main.py
