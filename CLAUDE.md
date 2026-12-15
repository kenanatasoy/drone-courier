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
- Repo: github.com/kenanatasoy/drone-courier (public since 2026-12-15). The Windows project folder is a git clone tracking origin/main; bring it up to date with `git pull`.
- First mission works in SITL: `missions/delivery.py` (pymavlink) takes off to 30 m, flies 500 m, lands at the drop point (LAND mode, precision landing), releases payload (servo 9), takes off again, RTL, lands at home. Before 2026-12-15 it released from a 5 m hover instead of landing; the range/wind figures below are from that version. ~4 min. Run with `docker compose run --rm --build mission` (`run-mission.bat` on Windows, output in `logs/mission.log`). Tunable via env vars at the top of the script.
- QGroundControl 5.1.5 is installed on the Windows ThinkPad with a saved TCP link "SITL" (127.0.0.1:5762, auto-connect). SITL exposes 5760 (mission scripts) and 5762 (QGC) and starts without waiting for a client. Flights show live on the QGC map.
- Failsafes configured in `sim/courier.parm` (loaded as SITL defaults) and verified by `missions/failsafe_test.py` (2026-12-12, all PASS): geofence (5.5 km radius, 120 m ceiling; targets outside are refused, a breach -> RTL), ground-station link loss (RTL after 5 s), low battery (RTL; critical -> land). Run: `docker compose run --rm --build mission python failsafe_test.py [fence link battery]` (`run-failsafe-test.bat` on Windows, output in `logs/failsafe.log`, ~7 min). The link test is skipped while QGroundControl is connected (its heartbeats keep the link alive).
- Mission scripts share `missions/drone.py` (state via `poll()`, heartbeat thread). Scripts must keep sending heartbeats or the GCS failsafe triggers.
- The battery test ends by rebooting the simulated flight controller; not yet checked that SITL comes back cleanly inside the container after that. If the next run cannot connect, restart the `sitl` container.
- Airframe model (estimates, no hardware yet): `sim/courier-quad.json` = 3.7 kg with payload, 650 mm, 15" props, 6S 10 Ah (~220 Wh), ~430 W hover; loaded with `--model quad:courier-quad.json` (must sit in the SITL working dir; an absolute path or a comment-free file failed to load). `sim/courier.parm` holds 6S battery failsafes (low 21.0 V or 20 % -> RTL, critical 19.8 V or 10 % -> land) and 12 m/s cruise.
- Range test (2026-12-12, no wind, payload carried both ways): 5 km out + 5 km back = 10 km in 18.5 min, 5.9 Ah used, 40 % left. `run-range-test.bat` / `docker compose run --rm --build -e DROP_NORTH_M=5000 -e SIM_SPEEDUP=5 mission`, output in `logs/range.log`. `delivery.py` also takes WIND_MS / WIND_DIR_DEG.
- Range test with wind (2026-12-12): 8 m/s headwind outbound, same 10 km: 21.0 min, 7.0 Ah used, 30 % left (low-battery RTL triggers at 20 %). `run-range-wind-test.bat`, output in `logs/range-wind.log`.
- Failsafe tests re-run on the 6S model (2026-12-12): all PASS. In the battery scenario the drone flew home on the low stage, then the critical stage (LAND) took over about 3 m above the home point; that counts as a pass as long as it lands within 5 m of home. All `run-*.bat` test scripts restart the `sitl` container first so the battery starts full.
- Regulation: official SHT-IHA of 30 July 2026 read on 2026-12-12 via a machine summary of https://web.shgm.gov.tr/documents/sivilhavacilik/files/SHT-IHA2026.pdf (article numbers below are from that summary; re-check the PDF before relying on them). Not legal advice.
  - Classes by mass: M0 500 g-4 kg, M1 4-25 kg (Art. 8). Everything except toy-type "Basit IHA" must be registered in IHATTYS and carry remote ID (Art. 11, 23(7)).
  - Licences (Art. 15, 17): P0 amateur = VLOS, daytime, non-commercial, max 120 m high / 3 km away. P1 commercial = VLOS, same limits. P2 = BVLOS, autonomous, cargo, over people; needs training + exam + class 3 medical, age 18.
  - Autonomous = pre-programmed flight without real-time pilot intervention; needs P2 plus an operational authorization from SHGM (Art. 4(1)(u), 7(3)). Long-range/BVLOS autonomous flights only in designated IHA corridors (Art. 7(6), 14). R&D/test flights in controlled areas are "reserved" (Art. 7(5)) but who qualifies is not defined.
  - Software certification from SHGM is required for flight-control and ground-station software of every non-toy UAV, imported or domestic; uncertified UAVs may not fly (Art. 23(4)). An embedded compliance module must execute IHATTYS commands (Art. 23(3)). The text has no amateur-build pathway and does not mention open-source autopilots; whether a self-built ArduPilot drone can be certified is an open question for SHGM.
  - Imports of complete UAVs need an SHGM conformity letter (Art. 24); components are not addressed.
  - Transition: UAVs already in use have until 31 July 2027 (Gecici Madde 2); until IHATTYS is commissioned the repealed rules govern IHATTYS-based processes (Gecici Madde 1).
  - Consequence: the simulation work is unaffected. Flying the real Phase 1 drone the way the missions are written (autonomous, cargo, 5 km) needs P2 + authorization + certified software. Do not buy hardware before the certification question is answered.
- Precision landing (2026-12-15): `sim/courier.parm` enables a downward SITL rangefinder (RNGFND1_TYPE 100, max 40 m) and precision landing (PLND_TYPE 4 = SITL). `delivery.py` places a simulated ground marker (SIM_PLD_*, cone visible from 40 m) MARKER_OFFSET_N/E_M (default 2 m / 4 m) away from the GPS drop point, as if the address or GPS fix were off. Result over a 300 m leg: precision landing off -> landed 4.56 m from the marker; on -> 0.16 m (marker acquired while still at cruise altitude). `run-precland-test.bat` flies both, output in `logs/precland.log`. In that first run both flights stopped at the second takeoff (fixed in `drone.py`: the 2 s pause after arming exceeded the ground disarm delay at 5x sim speed); the full test has not been re-run since the fix.

## Next steps
1. Wait for SHGM's answer: Kenan filed a CIMER information request (Bilgi Edinme, 2026-12-12, addressed to the Ministry of Transport for SHGM) asking about software certification for a self-built ArduPilot drone, the compliance module, R&D test flights, remote ID and whether supervised pre-programmed flight counts as autonomous. The reply comes by email and shows under "Basvurularim" on cimer.gov.tr.
2. Hardware: `hardware/phase1-plan.md` has the make-or-buy split, propulsion and battery choice (T-Motor MN4010 KV370 + 15x5 on 6S, 6S2P Molicel P50B), a mass budget (2.58 kg empty, 3.58 kg with 1 kg payload) and the DIY frame geometry. Planning assumes a 3D printer and soldering station are available (Kenan said to plan as if he has them). Still open: prices/availability in Turkiye, then re-run the range tests with the real figures. Buy nothing until step 1 is answered.
