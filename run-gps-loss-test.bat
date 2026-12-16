@echo off
cd /d "%~dp0"
if not exist logs mkdir logs
echo Running GPS loss test with optical flow (no wind, then 8 m/s wind), output goes to logs\gps-loss.log ...
echo START %date% %time% > logs\gps-loss.log
docker compose up -d --build sitl >> logs\gps-loss.log 2>&1
docker compose restart sitl >> logs\gps-loss.log 2>&1
docker compose run --rm --build mission python gps_loss_test.py >> logs\gps-loss.log 2>&1
echo EXIT_CALM=%errorlevel% >> logs\gps-loss.log
docker compose restart sitl >> logs\gps-loss.log 2>&1
docker compose run --rm -e WIND_MS=8 mission python gps_loss_test.py >> logs\gps-loss.log 2>&1
echo EXIT_WIND=%errorlevel% >> logs\gps-loss.log
echo DONE >> logs\gps-loss.log
