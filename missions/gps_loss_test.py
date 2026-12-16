"""GPS loss test (SITL only).

Takes off, flies north, and cuts the GPS 200 m from home, as if the drone had
entered a jammer's range or a street canyon. It then watches what the autopilot
does on its own until it lands, and reports how far the drone really drifted.
The simulator's true position (SIMSTATE) is used as ground truth, because the
autopilot's own estimate is exactly what goes wrong without GPS.

Options (environment variables):
    WIND_MS       wind speed in m/s (default 0)
    WIND_DIR_DEG  direction the wind blows FROM, degrees (default 90 = from the east)
    ON_GPS_LOSS   "none" (default): the script does nothing; the onboard Lua script
                  (sim/scripts/gps-loss.lua) must switch to optical flow and RTL.
                  "rtl": the test itself switches the EKF source set and RTLs
                  (companion-computer style, kept for comparison).
"""
import os
import sys
import time

from drone import Drone, MissionError, distance_m, log, offset

CONNECTION = os.environ.get("MAV_CONNECTION", "tcp:sitl:5760")
ALT = 30.0
LOSS_DISTANCE = 200.0
WIND_MS = float(os.environ.get("WIND_MS", "0"))
WIND_DIR = float(os.environ.get("WIND_DIR_DEG", "90"))
ON_GPS_LOSS = os.environ.get("ON_GPS_LOSS", "none").lower()
MAV_CMD_SET_EKF_SOURCE_SET = 42007


def main():
    d = Drone(CONNECTION)
    d.recover_if_flying()
    try:
        run(d)
    finally:
        d.sim_restore()


def run(d):
    d.wait_gps()
    d.wait(lambda: d.true_lat is not None, 30, "simulator ground truth (SIMSTATE)")
    home = (d.true_lat, d.true_lon)
    if WIND_MS > 0:
        d.sim_set("SIM_WIND_DIR", WIND_DIR, 0)
        d.sim_set("SIM_WIND_SPD", WIND_MS, 0)
        log(f"wind {WIND_MS:g} m/s from {WIND_DIR:g} deg")
    else:
        log("no wind")

    d.set_mode("GUIDED")
    d.arm()
    d.takeoff(ALT)
    target = offset(home[0], home[1], 500, 0)
    d.goto(target[0], target[1], ALT)
    d.wait(lambda: distance_m(d.true_lat, d.true_lon, *home) >= LOSS_DISTANCE, 120,
           f"{LOSS_DISTANCE:.0f} m from home")

    lost_at = (d.true_lat, d.true_lon)
    log(f"GPS cut {distance_m(*lost_at, *home):.0f} m from home, mode {d.mode_name()}")
    d.sim_set("SIM_GPS1_ENABLE", 0, 1)
    t0 = d.boot_ms
    modes = [(0.0, d.mode_name())]
    last = 0
    reacted = ON_GPS_LOSS == "none"

    while d.armed:
        d.poll()
        t = (d.boot_ms - t0) / 1000.0
        if not reacted and d.gps_fix < 3:
            reacted = True
            log(f"  {t:5.1f} s: GPS fix lost -> EKF source set 2 (optical flow), RTL")
            if not d.command_ok(MAV_CMD_SET_EKF_SOURCE_SET, 2, what="EKF source set 2"):
                log("  WARNING: source switch refused")
            d.set_mode("RTL")
        if d.mode_name() != modes[-1][1]:
            modes.append((t, d.mode_name()))
            log(f"  {t:5.1f} s: autopilot switched to {d.mode_name()}")
        if d.boot_ms - last > 5000:
            est_err = distance_m(d.lat, d.lon, d.true_lat, d.true_lon)
            log(f"  {t:5.1f} s: {d.mode_name():9s} alt {d.alt:5.1f} m, "
                f"{distance_m(d.true_lat, d.true_lon, *lost_at):6.1f} m from where GPS was cut, "
                f"{distance_m(d.true_lat, d.true_lon, *home):6.1f} m from home, "
                f"its own position estimate is {est_err:5.1f} m off")
            last = d.boot_ms
        if t > 600:
            raise MissionError("still flying 10 min after the GPS was cut")

    t = (d.boot_ms - t0) / 1000.0
    from_cut = distance_m(d.true_lat, d.true_lon, *lost_at)
    from_home = distance_m(d.true_lat, d.true_lon, *home)
    est_err = distance_m(d.lat, d.lon, d.true_lat, d.true_lon)
    log("--- result ---")
    log(f"wind              : {WIND_MS:g} m/s" + (f" from {WIND_DIR:g} deg" if WIND_MS else ""))
    log(f"on GPS loss       : {ON_GPS_LOSS}")
    log(f"mode sequence     : " + " -> ".join(f"{m} ({tt:.0f} s)" for tt, m in modes))
    log(f"landed after      : {t:.0f} s without GPS")
    log(f"landing point     : {from_cut:.1f} m from where GPS was cut, {from_home:.1f} m from home")
    log(f"estimate at touchdown was {est_err:.1f} m off the real position")


if __name__ == "__main__":
    try:
        main()
    except MissionError as e:
        log(f"TEST FAILED: {e}")
        sys.exit(1)
