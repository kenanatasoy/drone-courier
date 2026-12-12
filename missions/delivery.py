"""Autonomous delivery mission.

Takeoff -> fly to the drop point -> descend -> release payload -> climb -> return home and land.
Prints a range/energy summary at the end.

Simulation-only options (environment variables):
    SIM_SPEEDUP   run the simulation N times faster once airborne (default 1)
    WIND_MS       wind speed in m/s (default 0)
    WIND_DIR_DEG  direction the wind blows FROM, degrees (default 0 = from the north)
"""
import os
import sys

from pymavlink import mavutil

from drone import Drone, MissionError, distance_m, log, offset

CONNECTION = os.environ.get("MAV_CONNECTION", "tcp:sitl:5760")
CRUISE_ALT = float(os.environ.get("CRUISE_ALT_M", "30"))      # metres above home
DROP_ALT = float(os.environ.get("DROP_ALT_M", "5"))           # metres above home
DROP_NORTH = float(os.environ.get("DROP_NORTH_M", "500"))     # drop point offset from home
DROP_EAST = float(os.environ.get("DROP_EAST_M", "0"))
RELEASE_SERVO = int(os.environ.get("RELEASE_SERVO", "9"))
RELEASE_PWM = int(os.environ.get("RELEASE_PWM", "1900"))
SIM_SPEEDUP = float(os.environ.get("SIM_SPEEDUP", "1"))
WIND_MS = float(os.environ.get("WIND_MS", "0"))
WIND_DIR = float(os.environ.get("WIND_DIR_DEG", "0"))


def fly(d):
    d.wait_gps()
    home_lat, home_lon = d.lat, d.lon
    drop_lat, drop_lon = offset(home_lat, home_lon, DROP_NORTH, DROP_EAST)
    leg = distance_m(home_lat, home_lon, drop_lat, drop_lon)
    log(f"home {home_lat:.6f},{home_lon:.6f}  drop point {drop_lat:.6f},{drop_lon:.6f} "
        f"({leg:.0f} m away)")

    if WIND_MS > 0:
        d.sim_set("SIM_WIND_DIR", WIND_DIR, 0)
        d.sim_set("SIM_WIND_SPD", WIND_MS, 0)

    d.set_mode("GUIDED")
    d.arm()
    start_ms, start_mah = d.boot_ms, d.mah
    log(f"battery at takeoff: {d.battery()}")
    d.takeoff(CRUISE_ALT)
    if SIM_SPEEDUP != 1:
        d.sim_set("SIM_SPEEDUP", SIM_SPEEDUP, 1)

    log("flying to drop point")
    d.fly_to(drop_lat, drop_lon, CRUISE_ALT, timeout=1800)

    log(f"descending to {DROP_ALT:.0f} m")
    d.fly_to(drop_lat, drop_lon, DROP_ALT, timeout=300)

    released = d.command_ok(mavutil.mavlink.MAV_CMD_DO_SET_SERVO, RELEASE_SERVO, RELEASE_PWM,
                            what="payload release")
    log(f"payload release: servo {RELEASE_SERVO} -> {RELEASE_PWM} "
        f"({'accepted' if released else 'NOT accepted'})")
    out_mah, out_ms = d.mah, d.boot_ms
    log(f"battery at drop point: {d.battery()}")
    d.sleep(2)

    log(f"climbing back to {CRUISE_ALT:.0f} m")
    d.fly_to(drop_lat, drop_lon, CRUISE_ALT, timeout=300)

    d.set_mode("RTL")
    log("returning home")
    d.wait_landed(home_lat, home_lon, timeout=1800)
    log(f"battery after landing: {d.battery()}")

    minutes = (d.boot_ms - start_ms) / 60000.0
    used = d.mah - start_mah
    log("--- summary ---")
    log(f"distance flown : {2 * leg / 1000:.1f} km ({leg / 1000:.1f} km each way)")
    log(f"flight time    : {minutes:.1f} min ({(out_ms - start_ms) / 60000.0:.1f} min outbound)")
    log(f"energy used    : {used} mAh ({out_mah - start_mah} mAh outbound), "
        f"{d.batt_pct}% of the pack left")
    if WIND_MS > 0:
        log(f"wind           : {WIND_MS:g} m/s from {WIND_DIR:g} deg")
    log("MISSION COMPLETE" if released
        else "MISSION COMPLETE (flight ok, payload release not confirmed)")


def main():
    d = Drone(CONNECTION)
    d.recover_if_flying()
    try:
        fly(d)
    finally:
        d.sim_restore()


if __name__ == "__main__":
    try:
        main()
    except MissionError as e:
        log(f"MISSION FAILED: {e}")
        sys.exit(1)
