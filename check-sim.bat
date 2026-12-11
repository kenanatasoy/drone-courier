@echo off
cd /d "%~dp0"
if not exist logs mkdir logs
docker compose ps -a > logs\status.log 2>&1
docker compose logs --tail 40 >> logs\status.log 2>&1
echo DONE >> logs\status.log
