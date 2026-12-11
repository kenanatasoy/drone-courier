@echo off
cd /d "%~dp0"
if not exist logs mkdir logs
echo Building simulator, output goes to logs\build.log ...
echo START %date% %time% > logs\build.log
docker compose build >> logs\build.log 2>&1
echo BUILD_EXIT=%errorlevel% >> logs\build.log
docker compose up -d >> logs\build.log 2>&1
echo UP_EXIT=%errorlevel% >> logs\build.log
echo DONE >> logs\build.log
