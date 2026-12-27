@echo off
rem Run any command inside the ESP-IDF environment:  tools\idf_env.bat <command...>
rem Example: tools\idf_env.bat xtensa-esp32s3-elf-addr2line -pfiaC -e build\cartoon_explorer.elf 0x42001234
setlocal
set MSYSTEM=
if "%IDF_TOOLS_PATH%"=="" set IDF_TOOLS_PATH=C:\Espressif
if "%IDF_PATH%"=="" set IDF_PATH=%USERPROFILE%\esp\v5.5.1\esp-idf
if "%IDF_PYTHON_ENV_PATH%"=="" set IDF_PYTHON_ENV_PATH=%IDF_TOOLS_PATH%\python_env\idf5.5_py3.11_env
set PATH=%IDF_PYTHON_ENV_PATH%\Scripts;%PATH%
call "%IDF_PATH%\export.bat" >nul 2>&1
cd /d "%~dp0.."
%*
