@echo off
rem Build (and optionally flash) Pip - Cartoon Explorer with ESP-IDF 5.5.x
rem   build.bat                 -> build only
rem   build.bat flash COM3      -> build, flash and open the monitor
rem   build.bat <idf.py args>   -> anything else, e.g. build.bat size / build.bat fullclean
rem Paths below are the defaults of the ESP-IDF installer for Windows;
rem override by setting IDF_PATH / IDF_TOOLS_PATH / IDF_PYTHON_ENV_PATH first.
setlocal
rem export.bat refuses to run when it sees Git-Bash's MSYSTEM variable
set MSYSTEM=
if "%IDF_TOOLS_PATH%"=="" set IDF_TOOLS_PATH=C:\Espressif
if "%IDF_PATH%"=="" set IDF_PATH=%USERPROFILE%\esp\v5.5.1\esp-idf
rem The IDF virtualenv was created with Python 3.11; make sure it is the one
rem that gets used even if a newer system Python comes first in PATH.
if "%IDF_PYTHON_ENV_PATH%"=="" set IDF_PYTHON_ENV_PATH=%IDF_TOOLS_PATH%\python_env\idf5.5_py3.11_env
set PATH=%IDF_PYTHON_ENV_PATH%\Scripts;%PATH%
call "%IDF_PATH%\export.bat"
where idf.py >nul 2>&1
if errorlevel 1 (
    echo ESP-IDF environment could not be activated.
    exit /b 1
)
cd /d "%~dp0"
if "%1"=="" (
    idf.py build
) else if "%1"=="flash" (
    idf.py -p %2 build flash monitor
) else (
    idf.py %*
)
exit /b %errorlevel%
