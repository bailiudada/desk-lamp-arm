@echo off
setlocal
chcp 65001 >nul
pushd "%~dp0host" || exit /b 1
set "LAMP_PY=D:\Dsoft\python\python.exe"
if not exist "%LAMP_PY%" set "LAMP_PY=python"
if exist ".venv\Scripts\python.exe" set "LAMP_PY=.venv\Scripts\python.exe"
if "%~1"=="" (
    "%LAMP_PY%" -X utf8 -m lamp_host.launcher menu
) else (
    "%LAMP_PY%" -X utf8 -m lamp_host.launcher %*
)
set "LAMP_RC=%errorlevel%"
popd
if "%~1"=="" pause
exit /b %LAMP_RC%