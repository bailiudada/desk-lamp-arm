@echo off
setlocal
title S03 Joint Control Panel
pushd "%~dp0host" || goto failed
set "panel_python=python"
if exist "..\..\S03_VoiceControl\.venv\Scripts\python.exe" set "panel_python=..\..\S03_VoiceControl\.venv\Scripts\python.exe"
if exist ".venv\Scripts\python.exe" set "panel_python=.venv\Scripts\python.exe"
"%panel_python%" -E -s -X utf8 -B -m lamp_host.panel %*
set "panel_exit=%errorlevel%"
popd
exit /b %panel_exit%

:failed
echo Cannot locate the S03 joint control panel.
exit /b 1
