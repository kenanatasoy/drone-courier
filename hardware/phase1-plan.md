# Phase 1 hardware plan (nothing bought yet)

Planning assumption: a 3D printer and a soldering station are available.
Do not order anything until the SHGM software-certification question is answered.

Figures marked (est.) are estimates; the rest come from manufacturer data
checked on 2026-12-12.

## Make or buy

| Part | Make / buy | How |
|---|---|---|
| Frame: arms, centre section, motor mounts | Make | 16 mm carbon tubes (bought, cut to length) + 3D-printed clamps and motor mounts + two 2 mm carbon or G10 centre plates |
| Landing gear | Make | Printed legs or carbon-tube skids, at least 150 mm ground clearance for the box |
| Payload box and release | Make | Printed box under the centre of gravity, servo-driven latch |
| Wiring harness, power distribution | Make | Soldered, XT60/XT90 connectors |
| Battery pack | Make later, buy first | 6S2P from 21700 cells needs a spot welder; start with a ready-made 6S pack |
| Remote ID module | Make (if accepted) | ESP32 board with open-source remote-ID firmware; acceptance by SHGM unknown |
| Mission and safety software | Done | This repo |
| Flight controller, GPS, power module | Buy | Pixhawk-class board running ArduPilot (needs a CAN port and an SD card for Lua scripts) |
| Optical flow + LiDAR (GPS-loss fallback, precision landing height) | Buy | ARK Flow MR: PAA3905 flow + Broadcom AFBR-S50 LiDAR (typ. up to 50 m) on one DroneCAN board; printed downward-facing mount |
| Motors, ESCs, propellers | Buy | Not practical or safe to make |
| RC link, telemetry radio, charger | Buy | |

Printed structural parts: PETG, ASA or carbon-filled nylon. Not PLA (softens in the sun).

## Propulsion (checked against manufacturer data)

- Motor: T-Motor MN4010 KV370, 112 g (137 g with cables), max 20 A / 450 W.
- Propeller: 15x5 carbon, on 6S.
- Manufacturer test at 22.2 V with the 15x5 prop:

| Throttle | Thrust per motor | Power per motor | Efficiency |
|---|---|---|---|
| 50 % | 940 g | 93 W | 10.1 g/W |
| 65 % | 1300 g | 155 W | 8.4 g/W |
| 100 % | 2240 g | 324 W | 6.9 g/W |

- Four motors: 8.96 kg max thrust. At 3.6 kg take-off weight that is a thrust-to-weight
  ratio of 2.5, and hover sits at about 50 % throttle.
- Hover power at 3.6 kg: about 4 x 90 W = 360 W, plus roughly 10 W of avionics (est.).
  The simulator model assumes 430 W, so the simulated range is on the cautious side.

## Battery

- Cell: Molicel INR21700-P50B, 5.0 Ah typical, 3.6 V nominal, 17.5 Wh, 70 g, 60 A continuous.
- Pack: 6S2P = 12 cells = 10 Ah, 21.6 V nominal, 210 Wh, 840 g of cells,
  about 950 g finished (est.: nickel strip, balance lead, wrap, connector).
- Hover current about 16 A, so 8 A per cell: far inside the cell rating.

## Mass budget

| Item | Mass (g) | Basis |
|---|---|---|
| Motors, 4 x 137 | 548 | manufacturer, with cables |
| Propellers, 4 x 15x5 | 105 | est. |
| ESCs, 4 x 40 A | 105 | est. |
| Battery pack 6S2P | 950 | cells from datasheet, rest est. |
| Flight controller, GPS, power module | 130 | est. |
| RC receiver, telemetry radio, remote ID | 50 | est. |
| Optical flow + LiDAR module, mount, CAN cable | 20 | est. (mass not published) |
| Frame: tubes, plates, printed parts, landing gear, screws | 470 | est. |
| Payload box and release | 120 | est. |
| Wiring and connectors | 100 | est. |
| **Empty weight** | **2600** | |
| Payload | 1000 | Phase 1 target |
| **Take-off weight** | **3600** | under the 4 kg class limit, 400 g of margin |

## GPS-loss sensors

Tested in SITL on 2026-12-16: with optical flow fused alongside GPS and the onboard
script `sim/scripts/gps-loss.lua`, a GPS cut 200 m out ends with the drone flying home
and landing about 3 m from home (without it: uncontrolled landing 115-173 m away).

- ARK Flow MR (DroneCAN). ArduPilot: CAN_P1_DRIVER 1, CAN_D1_PROTOCOL 1, FLOW_TYPE 6,
  RNGFND1_TYPE 24, RNGFND1_MAX 50. Replaces the SITL values FLOW_TYPE 10 / RNGFND1_TYPE 100.
- Cruise altitude must stay inside the LiDAR range (30 m cruise vs. typical 50 m).
  Flow quality drops over water, uniform surfaces and at night; it is a fallback to
  get home, not a replacement for GPS.
- Copy `sim/scripts/gps-loss.lua` to APM/scripts on the flight controller's SD card, SCR_ENABLE 1.
- Mount: centre of the bottom plate, lens clear of the payload box and landing gear,
  set FLOW_POS_X/Y/Z to its offset from the centre of gravity.

## Frame geometry

- X quad, 650 mm motor-to-motor diagonal. Neighbouring motors are 460 mm apart;
  a 15 inch prop is 381 mm across, leaving about 80 mm between prop tips.
- Arms: 16 mm carbon tube, about 270 mm long each, clamped between the centre plates.
- Battery on top of the centre section, payload box underneath, both on the centre of gravity.

## Tools beyond the printer and soldering station

Hex drivers, thread-locker, a prop balancer, a 6S-capable balance charger, a LiPo-safe
charging bag. A spot welder only if the battery pack is built in-house.

## Open points

1. SHGM answer on software certification, remote ID and R&D test flights.
2. Prices and availability in Turkiye (not checked yet).
3. Re-run the range tests with the measured figures (3.6 kg, about 370 W hover) once parts are chosen.
4. ARK Flow MR price and import route to Turkiye.
