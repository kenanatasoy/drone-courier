# drone-courier - project context

Owner: Kenan. Goal: build a delivery drone. Simulation first, hardware later.
Reply to him in Turkish, short and direct, one step at a time.

## Decisions so far
- Phase 1 target: 0.5-1 kg payload, 3-5 km one-way range, quadcopter under 4 kg total.
- Phase 2: 2-3 kg, ~10 km, hexacopter. Phase 3: intercity, VTOL fixed-wing.
- Stack: ArduPilot (SITL for simulation), Docker, MAVLink mission scripts, QGroundControl as ground station.
- He switches between this Windows machine and a Mac: everything must live in this
  repo and run via Docker so `git clone` + `docker compose up` reproduces it anywhere.
- Repo goes to his personal GitHub account (github.com/kenanatasoy), name `drone-courier`.

## State (2026-12-11)
- Simulator works: `docker compose up --build` builds ArduCopter SITL (stable branch) and it listens on tcp 5760. First build takes ~40 min.
- `start-sim.bat` builds + starts detached, output in `logs/build.log`. `check-sim.bat` writes container status to `logs/status.log`.
- Repo: github.com/kenanatasoy/drone-courier (private). The Windows folder C:\Users\USER\projects\drone-courier holds the same files but is not yet a git clone.
- First mission works in SITL: `missions/delivery.py` (pymavlink) takes off to 30 m, flies 500 m, descends to 5 m, releases payload (servo 9), climbs, RTL, lands at home. ~4 min. Run with `docker compose run --rm --build mission` (`run-mission.bat` on Windows, output in `logs/mission.log`). Tunable via env vars at the top of the script.
- QGroundControl 5.1.5 is installed on the Windows ThinkPad with a saved TCP link "SITL" (127.0.0.1:5762, auto-connect). SITL exposes 5760 (mission scripts) and 5762 (QGC) and starts without waiting for a client. Flights show live on the QGC map.
- Failsafes configured in `sim/courier.parm` (loaded as SITL defaults) and verified by `missions/failsafe_test.py` (2026-12-12, all PASS): geofence (5.5 km radius, 120 m ceiling; targets outside are refused, a breach -> RTL), ground-station link loss (RTL after 5 s), low battery (RTL; critical -> land). Run: `docker compose run --rm --build mission python failsafe_test.py [fence link battery]` (`run-failsafe-test.bat` on Windows, output in `logs/failsafe.log`, ~7 min). The link test is skipped while QGroundControl is connected (its heartbeats keep the link alive).
- Mission scripts share `missions/drone.py` (state via `poll()`, heartbeat thread). Scripts must keep sending heartbeats or the GCS failsafe triggers.
- The battery test ends by rebooting the simulated flight controller; not yet checked that SITL comes back cleanly inside the container after that. If the next run cannot connect, restart the `sitl` container.
- Airframe model (estimates, no hardware yet): `sim/courier-quad.json` = 3.7 kg with payload, 650 mm, 15" props, 6S 10 Ah (~220 Wh), ~430 W hover; loaded with `--model quad:courier-quad.json` (must sit in the SITL working dir; an absolute path or a comment-free file failed to load). `sim/courier.parm` holds 6S battery failsafes (low 21.0 V or 20 % -> RTL, critical 19.8 V or 10 % -> land) and 12 m/s cruise.
- Range test (2026-12-12, no wind, payload carried both ways): 5 km out + 5 km back = 10 km in 18.5 min, 5.9 Ah used, 40 % left. `run-range-test.bat` / `docker compose run --rm --build -e DROP_NORTH_M=5000 -e SIM_SPEEDUP=5 mission`, output in `logs/range.log`. `delivery.py` also takes WIND_MS / WIND_DIR_DEG.
- Not re-run since the 6S change: `failsafe_test.py` (its battery scenario now uses 20.4 V).

## Next steps
1. Range test with wind (e.g. WIND_MS=8 headwind outbound) and re-run the failsafe tests on the 6S model.
2. Hardware shortlist for Phase 1 matching the model (frame, motors, ESC, 6S battery, flight controller), then replace the estimates in `sim/courier-quad.json` with real figures.
3. Turkish regulation check before buying (SHGM registration class for a sub-4 kg drone).
