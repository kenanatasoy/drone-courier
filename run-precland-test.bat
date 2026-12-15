@echo off
cd /d "%~dp0"
if not exist logs mkdir logs
echo Running precision landing test (off, then on), output goes to logs\precland.log ...
echo START %date% %time% > logs\precland.log
docker compose up -d --build sitl >> logs\precland.log 2>&1
docker compose restart sitl >> logs\precland.log 2>&1
docker compose run --rm --build -e DROP_NORTH_M=300 -e SIM_SPEEDUP=5 -e PRECISION_LANDING=0 mission >> logs\precland.log 2>&1
echo EXIT_OFF=%errorlevel% >> logs\precland.log
docker compose run --rm -e DROP_NORTH_M=300 -e SIM_SPEEDUP=5 -e PRECISION_LANDING=1 mission >> logs\precland.log 2>&1
echo EXIT_ON=%errorlevel% >> logs\precland.log
echo DONE >> logs\precland.log
