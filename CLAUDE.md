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
- Observation: the default SITL battery was at 36% after about four short flights; the simulated pack is far too small for the 3-5 km target.

## Next steps
1. Payload weight and battery/range model for the Phase 1 airframe (SIM_BATT_CAP_AH, frame mass), then battery voltages in `sim/courier.parm` for the real pack.
2. Longer mission: 3-5 km leg (Phase 1 range target), with wind in the simulation.
3. Hardware shortlist for Phase 1 (frame, motors, ESC, battery, flight controller).
