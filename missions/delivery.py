"""Autonomous delivery mission.

Takeoff -> fly to the drop point -> descend -> release payload -> climb -> return home and land.
"""
import os
import sys
import time

from pymavlink import mavutil

from drone import Drone, MissionError, distance_m, log, offset

CONNECTION = os.environ.get("MAV_CONNECTION", "tcp:sitl:5760")
CRUISE_ALT = float(os.environ.get("CRUISE_ALT_M", "30"))      # metres above home
DROP_ALT = float(os.environ.get("DROP_ALT_M", "5"))           # metres above home
DROP_NORTH = float(os.environ.get("DROP_NORTH_M", "500"))     # drop point offset from home
DROP_EAST = float(os.environ.get("DROP_EAST_M", "0"))
RELEASE_SERVO = int(os.environ.get("RELEASE_SERVO", "9"))
RELEASE_PWM = int(os.environ.get("RELEASE_PWM", "1900"))


def main():
    d = Drone(CONNECTION)
    d.recover_if_flying()
    d.wait_gps()
    home_lat, home_lon = d.lat, d.lon
    drop_lat, drop_lon = offset(home_lat, home_lon, DROP_NORTH, DROP_EAST)
    log(f"home {home_lat:.6f},{home_lon:.6f}  drop point {drop_lat:.6f},{drop_lon:.6f} "
        f"({distance_m(home_lat, home_lon, drop_lat, drop_lon):.0f} m away)")

    d.set_mode("GUIDED")
    d.arm()
    d.takeoff(CRUISE_ALT)

    log("flying to drop point")
    d.fly_to(drop_lat, drop_lon, CRUISE_ALT, timeout=1200)

    log(f"descending to {DROP_ALT:.0f} m")
    d.fly_to(drop_lat, drop_lon, DROP_ALT, timeout=120)

    released = d.command_ok(mavutil.mavlink.MAV_CMD_DO_SET_SERVO, RELEASE_SERVO, RELEASE_PWM,
                            what="payload release")
    log(f"payload release: servo {RELEASE_SERVO} -> {RELEASE_PWM} "
        f"({'accepted' if released else 'NOT accepted'})")
    d.sleep(2)

    log(f"climbing back to {CRUISE_ALT:.0f} m")
    d.fly_to(drop_lat, drop_lon, CRUISE_ALT, timeout=120)

    d.set_mode("RTL")
    log("returning home")
    d.wait_landed(home_lat, home_lon, timeout=1800)
    log("MISSION COMPLETE" if released
        else "MISSION COMPLETE (flight ok, payload release not confirmed)")


if __name__ == "__main__":
    try:
        main()
    except MissionError as e:
        log(f"MISSION FAILED: {e}")
        sys.exit(1)
