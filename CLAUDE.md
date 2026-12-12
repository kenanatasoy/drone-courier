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

## Next steps
1. Failsafes: geofence, low-battery RTL, link-loss behaviour, wind in the simulation.
2. Payload weight and battery/range model for the Phase 1 airframe.
3. Longer mission: 3-5 km leg (Phase 1 range target).
