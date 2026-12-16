@echo off
rem Double-click to open the flight viewer, or drag CSV files onto this file to open them.
rem Installs the Python packages the first time if they're missing, then starts the window without a console.
setlocal
cd /d "%~dp0"

rem Find a Python that really runs: "python" can be the Microsoft Store placeholder, so try the py launcher first.
set "PY="
for %%P in (py python python3) do if not defined PY (
    %%P -c "import sys; sys.exit(sys.version_info < (3, 9))" >nul 2>&1 && set "PY=%%P"
)
if not defined PY (
    echo Python 3 was not found. Install it from https://www.python.org/downloads/ and try again.
    pause
    exit /b 1
)

rem Check the packages are installed without importing them (importing pandas / scipy / Qt takes seconds).
%PY% -c "import importlib.util as u, sys; sys.exit(any(u.find_spec(m) is None for m in ('PySide6', 'pyqtgraph', 'pandas', 'numpy', 'scipy')))" || (
    echo Installing required Python packages...
    %PY% -m pip install -r requirements.txt || (pause & exit /b 1)
)

rem pythonw.exe of that same Python, so no console window stays open
set "PYW="
for /f "usebackq delims=" %%E in (`%PY% -c "import os, sys; w = os.path.join(os.path.dirname(sys.executable), 'pythonw.exe'); print(w if os.path.exists(w) else sys.executable)"`) do set "PYW=%%E"
if not defined PYW (
    echo Could not locate the Python executable.
    pause
    exit /b 1
)

start "" "%PYW%" "%~dp0flight_viewer.py" %*
