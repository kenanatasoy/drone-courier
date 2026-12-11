@echo off
cd /d "%~dp0"
if not exist logs mkdir logs
echo Running delivery mission, output goes to logs\mission.log ...
echo START %date% %time% > logs\mission.log
docker compose up -d sitl >> logs\mission.log 2>&1
docker compose run --rm --build mission >> logs\mission.log 2>&1
echo EXIT=%errorlevel% >> logs\mission.log
echo DONE >> logs\mission.log
