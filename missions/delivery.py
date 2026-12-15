"""Autonomous delivery mission.

Takeoff -> fly to the drop point on GPS -> land (on the marker if precision landing is on)
-> release payload -> take off again -> return home and land.
Prints a range/energy summary and how far from the marker the drone landed.

Simulation-only options (environment variables):
    SIM_SPEEDUP        run the simulation N times faster once airborne (default 1)
    WIND_MS            wind speed in m/s (default 0)
    WIND_DIR_DEG       direction the wind blows FROM, degrees (default 0 = from the north)
    MARKER_OFFSET_N_M  where the landing marker sits relative to the GPS drop point,
    MARKER_OFFSET_E_M  as if the address or the GPS fix were a few metres off (default 2 / 4)
"""
import os
import struct
import sys

from pymavlink import mavutil

from drone import Drone, MissionError, distance_m, log, offset

CONNECTION = os.environ.get("MAV_CONNECTION", "tcp:sitl:5760")
CRUISE_ALT = float(os.environ.get("CRUISE_ALT_M", "30"))      # metres above home
DROP_NORTH = float(os.environ.get("DROP_NORTH_M", "500"))     # drop point offset from home
DROP_EAST = float(os.environ.get("DROP_EAST_M", "0"))
PRECISION_LANDING = os.environ.get("PRECISION_LANDING", "1") == "1"
MARKER_N = float(os.environ.get("MARKER_OFFSET_N_M", "2"))
MARKER_E = float(os.environ.get("MARKER_OFFSET_E_M", "4"))
RELEASE_SERVO = int(os.environ.get("RELEASE_SERVO", "9"))
RELEASE_PWM = int(os.environ.get("RELEASE_PWM", "1900"))
SIM_SPEEDUP = float(os.environ.get("SIM_SPEEDUP", "1"))
WIND_MS = float(os.environ.get("WIND_MS", "0"))
WIND_DIR = float(os.environ.get("WIND_DIR_DEG", "0"))


def as_float32(x):
    """Parameters travel as 32-bit floats; return the value the autopilot will really hold."""
    return struct.unpack("f", struct.pack("f", x))[0]


def place_sim_marker(d, lat, lon):
    """Put the simulated landing marker on the ground (SITL only)."""
    lat, lon = as_float32(lat), as_float32(lon)
    d.sim_set("SIM_PLD_TYPE", 1, 0)          # cone: what a downward camera sees
    d.sim_set("SIM_PLD_ALT_LMT", 40, 15)     # visible from up to 40 m
    d.sim_set("SIM_PLD_DIST_LMT", 20, 10)    # cone half-width 20 m at 40 m
    d.sim_set("SIM_PLD_HEIGHT", 0, 0)
    d.sim_set("SIM_PLD_LAT", lat, 0)
    d.sim_set("SIM_PLD_LON", lon, 0)
    d.sim_set("SIM_PLD_ENABLE", 1, 0)
    return lat, lon


def fly(d):
    d.wait_gps()
    home_lat, home_lon, home_amsl = d.lat, d.lon, d.alt_amsl
    drop_lat, drop_lon = offset(home_lat, home_lon, DROP_NORTH, DROP_EAST)
    leg = distance_m(home_lat, home_lon, drop_lat, drop_lon)
    log(f"home {home_lat:.6f},{home_lon:.6f}  drop point {drop_lat:.6f},{drop_lon:.6f} "
        f"({leg:.0f} m away)")

    mk_lat, mk_lon = place_sim_marker(d, *offset(drop_lat, drop_lon, MARKER_N, MARKER_E))
    log(f"landing marker {distance_m(drop_lat, drop_lon, mk_lat, mk_lon):.1f} m from the "
        f"GPS drop point; precision landing {'ON' if PRECISION_LANDING else 'OFF'}")
    d.sim_set("PLND_ENABLED", 1 if PRECISION_LANDING else 0, 1)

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
    out_ms = d.boot_ms

    log("landing at the drop point")
    d.set_mode("LAND")
    last = 0
    while d.armed:
        d.poll()
        if d.boot_ms - last > 5000:
            log(f"  alt {d.alt:5.1f} m, {d.distance_to(mk_lat, mk_lon):4.1f} m from the marker")
            last = d.boot_ms
        if d.boot_ms - out_ms > 300000:
            raise MissionError("did not land at the drop point")
    miss = d.distance_to(mk_lat, mk_lon)
    log(f"landed {miss:.2f} m from the marker")
    out_mah = d.mah
    log(f"battery at drop point: {d.battery()}")

    released = d.command_ok(mavutil.mavlink.MAV_CMD_DO_SET_SERVO, RELEASE_SERVO, RELEASE_PWM,
                            what="payload release")
    log(f"payload release: servo {RELEASE_SERVO} -> {RELEASE_PWM} "
        f"({'accepted' if released else 'NOT accepted'})")
    d.sleep(2)

    d.set_mode("GUIDED")
    d.arm()
    d.takeoff(CRUISE_ALT)
    d.set_home(home_lat, home_lon, home_amsl)   # re-arming moved home to the drop point
    d.set_mode("RTL")
    log("returning home")
    off = d.wait_landed(home_lat, home_lon, timeout=1800)
    if off > 5:
        raise MissionError(f"landed {off:.1f} m from home instead of at home")
    log(f"battery after landing: {d.battery()}")

    minutes = (d.boot_ms - start_ms) / 60000.0
    used = d.mah - start_mah
    log("--- summary ---")
    log(f"distance flown : {2 * leg / 1000:.1f} km ({leg / 1000:.1f} km each way)")
    log(f"flight time    : {minutes:.1f} min ({(out_ms - start_ms) / 60000.0:.1f} min outbound)")
    log(f"energy used    : {used} mAh ({out_mah - start_mah} mAh outbound), "
        f"{d.batt_pct}% of the pack left")
    log(f"landing        : {miss:.2f} m from the marker "
        f"(precision landing {'on' if PRECISION_LANDING else 'off'})")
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
