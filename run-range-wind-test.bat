@echo off
cd /d "%~dp0"
if not exist logs mkdir logs
echo Running 5 km range test with 8 m/s headwind, output goes to logs\range-wind.log ...
echo START %date% %time% > logs\range-wind.log
docker compose up -d --build sitl >> logs\range-wind.log 2>&1
docker compose restart sitl >> logs\range-wind.log 2>&1
docker compose run --rm --build -e DROP_NORTH_M=5000 -e SIM_SPEEDUP=5 -e WIND_MS=8 -e WIND_DIR_DEG=0 mission >> logs\range-wind.log 2>&1
echo EXIT=%errorlevel% >> logs\range-wind.log
echo DONE >> logs\range-wind.log
