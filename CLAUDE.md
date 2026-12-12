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
- Range test with wind (2026-12-12): 8 m/s headwind outbound, same 10 km: 21.0 min, 7.0 Ah used, 30 % left (low-battery RTL triggers at 20 %). `run-range-wind-test.bat`, output in `logs/range-wind.log`.
- Failsafe tests re-run on the 6S model (2026-12-12): all PASS. In the battery scenario the drone flew home on the low stage, then the critical stage (LAND) took over about 3 m above the home point; that counts as a pass as long as it lands within 5 m of home. All `run-*.bat` test scripts restart the `sitl` container first so the battery starts full.
- Regulation (searched 2026-12-12, news reports only, official text not read yet): a new SHT-IHA took effect on 30 July 2026. Pilot licences are now P0 (amateur) / P1 (commercial) / P2 (advanced); flights in green zones need no permit; registration and permits go through the IHATTYS system; geofencing, remote identification and software certification are reported as mandatory; UAV corridors are planned for long-range/autonomous flights. Existing licences are valid through a transition until 31 July 2027. What this means for a self-built drone has to be checked in the official text before buying hardware.

## Next steps
1. Read the official SHT-IHA (2026) for self-built drones: registration, remote ID, licence level needed.
2. Hardware shortlist for Phase 1 matching the model (frame, motors, ESC, 6S battery, flight controller, remote ID module), then replace the estimates in `sim/courier-quad.json` with real figures.
3. Make the Windows folder a git clone of the repo (currently synced by hand from the chat session).
