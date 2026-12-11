@echo off
setlocal
chcp 65001 >nul
pushd "%~dp0host" || exit /b 1
set "demo_python=python"
if exist ".venv\Scripts\python.exe" set "demo_python=.venv\Scripts\python.exe"
echo 1. Speaker test
echo 2. Wired lamp test with typed input
echo 3. Voice and depth query, no arm motion
echo 4. Record 20 trials with arm motion enabled
choice /C 1234 /N /M "Select 1-4: "
set "mode=%errorlevel%"
if "%mode%"=="1" "%demo_python%" -X utf8 -m lamp_host.voice_demo --speaker-test
if "%mode%"=="2" "%demo_python%" -X utf8 -m lamp_host.voice_demo --choose-arm-port --offline --count 1
if "%mode%"=="3" "%demo_python%" -X utf8 -m lamp_host.voice_demo --choose-arm-port --count 2
if "%mode%"=="4" goto motion
goto done

:motion
choice /C YN /N /M "Confirm the arm area is clear and calibration is verified [Y/N]: "
if "%errorlevel%"=="1" "%demo_python%" -X utf8 -m lamp_host.voice_demo --choose-arm-port --enable-motion --count 20

:done
popd
pause
