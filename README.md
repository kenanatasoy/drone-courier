# drone-courier

Delivery drone project. Simulation first, hardware later.

## Targets

| Phase | Payload | Range (one way) | Vehicle |
|---|---|---|---|
| 1 | 0.5-1 kg | 3-5 km | Quadcopter, under 4 kg total |
| 2 | 2-3 kg | ~10 km | Hexacopter |
| 3 | 1-2 kg | 50+ km | VTOL fixed-wing |

## Run the simulator

Requires Docker only.

    docker compose up --build

The first build takes a while (it compiles ArduPilot). The simulated drone
then listens for MAVLink on `tcp://localhost:5760`.

## Run the delivery mission

    docker compose run --rm --build mission

Takes off, flies 500 m to the drop point, lands on the marker, releases the payload,
returns home and lands. On Windows, `run-mission.bat` does the same and
writes the output to `logs/mission.log`.

## Precision landing test

On Windows: `run-precland-test.bat` (output in `logs/precland.log`). Flies a
300 m delivery twice, with precision landing off and on, and prints how far
from the landing marker the drone touched down.

## Range test

    docker compose run --rm --build -e DROP_NORTH_M=5000 -e SIM_SPEEDUP=5 mission

Flies 5 km out and back on the estimated Phase 1 airframe
(`sim/courier-quad.json`) and prints time and battery use. Add
`-e WIND_MS=8 -e WIND_DIR_DEG=0` for a headwind on the way out.
On Windows: `run-range-test.bat` (output in `logs/range.log`) and
`run-range-wind-test.bat` (8 m/s headwind, output in `logs/range-wind.log`).

## Test the failsafes

    docker compose run --rm --build mission python failsafe_test.py

Flies three short scenarios and checks that the drone reacts on its own:
geofence breach, ground-station link loss, low battery. Close QGroundControl
first, otherwise the link-loss test is skipped. On Windows:
`run-failsafe-test.bat` (output in `logs/failsafe.log`). The safety settings
themselves live in `sim/courier.parm`.

## Layout

- `sim/` - ArduPilot SITL container
- `missions/` - mission scripts
