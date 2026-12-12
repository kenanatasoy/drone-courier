@echo off
cd /d "%~dp0"
if not exist logs mkdir logs
echo Running 5 km range test, output goes to logs\range.log ...
echo START %date% %time% > logs\range.log
docker compose up -d --build sitl >> logs\range.log 2>&1
docker compose restart sitl >> logs\range.log 2>&1
docker compose run --rm --build -e DROP_NORTH_M=5000 -e SIM_SPEEDUP=5 mission >> logs\range.log 2>&1
echo EXIT=%errorlevel% >> logs\range.log
echo DONE >> logs\range.log
