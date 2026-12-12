@echo off
cd /d "%~dp0"
if not exist logs mkdir logs
echo Running failsafe tests, output goes to logs\failsafe.log ...
echo START %date% %time% > logs\failsafe.log
docker compose up -d --build sitl >> logs\failsafe.log 2>&1
docker compose restart sitl >> logs\failsafe.log 2>&1
docker compose run --rm --build mission python failsafe_test.py %* >> logs\failsafe.log 2>&1
echo EXIT=%errorlevel% >> logs\failsafe.log
echo DONE >> logs\failsafe.log
