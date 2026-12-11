"""First autonomous delivery mission.

Takeoff -> fly to the drop point -> descend -> release payload -> climb -> return home and land.
Talks MAVLink to ArduCopter (SITL or a real flight controller).
"""
import math
import os
import sys
import time

from pymavlink import mavutil

CONNECTION = os.environ.get("MAV_CONNECTION", "tcp:sitl:5760")
CRUISE_ALT = float(os.environ.get("CRUISE_ALT_M", "30"))      # metres above home
DROP_ALT = float(os.environ.get("DROP_ALT_M", "5"))           # metres above home
DROP_NORTH = float(os.environ.get("DROP_NORTH_M", "500"))     # drop point offset from home
DROP_EAST = float(os.environ.get("DROP_EAST_M", "0"))
RELEASE_SERVO = int(os.environ.get("RELEASE_SERVO", "9"))
RELEASE_PWM = int(os.environ.get("RELEASE_PWM", "1900"))

EARTH_R = 6378137.0
T0 = time.time()


def log(msg):
    print(f"[{time.time() - T0:6.1f}s] {msg}", flush=True)


def fail(msg):
    log(f"MISSION FAILED: {msg}")
    sys.exit(1)


def distance_m(lat1, lon1, lat2, lon2):
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dlat, dlon = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dlat / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dlon / 2) ** 2
    return 2 * EARTH_R * math.asin(math.sqrt(a))


def offset(lat, lon, north_m, east_m):
    return (lat + math.degrees(north_m / EARTH_R),
            lon + math.degrees(east_m / (EARTH_R * math.cos(math.radians(lat)))))


class Drone:
    def __init__(self, url):
        log(f"connecting to {url}")
        self.m = mavutil.mavlink_connection(url, source_system=255)
        if self.m.wait_heartbeat(timeout=60) is None:
            fail("no heartbeat")
        log(f"heartbeat from system {self.m.target_system}")
        self.m.mav.request_data_stream_send(
            self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)

    def position(self, timeout=10):
        msg = self.m.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=timeout)
        if msg is None:
            fail("no position telemetry")
        return msg.lat / 1e7, msg.lon / 1e7, msg.relative_alt / 1000.0

    def command(self, cmd, *params, timeout=5):
        """Send a COMMAND_LONG and return the MAV_RESULT of its ack (None if no ack)."""
        p = list(params) + [0] * (7 - len(params))
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component, cmd, 0, *p)
        end = time.time() + timeout
        while time.time() < end:
            ack = self.m.recv_match(type="COMMAND_ACK", blocking=True, timeout=1)
            if ack is not None and ack.command == cmd:
                return ack.result
        return None

    def command_ok(self, cmd, *params, attempts=1, what="command"):
        for i in range(attempts):
            result = self.command(cmd, *params)
            if result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                return True
            log(f"  {what} not accepted (result={result}), attempt {i + 1}/{attempts}")
            time.sleep(2)
        return False

    def wait_gps(self, timeout=120):
        log("waiting for GPS fix")
        end = time.time() + timeout
        while time.time() < end:
            gps = self.m.recv_match(type="GPS_RAW_INT", blocking=True, timeout=5)
            if gps is not None and gps.fix_type >= 3:
                lat, lon, _ = self.position()
                if abs(lat) > 1e-6 or abs(lon) > 1e-6:
                    log(f"GPS fix, {gps.satellites_visible} satellites")
                    return
        fail("no GPS fix")

    def set_mode(self, name):
        mode_id = self.m.mode_mapping()[name]
        end = time.time() + 15
        while time.time() < end:
            self.m.set_mode(mode_id)
            hb = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
            if hb is not None and hb.custom_mode == mode_id:
                log(f"mode {name}")
                return
        fail(f"could not switch to {name}")

    def armed(self):
        hb = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=5)
        if hb is None:
            fail("heartbeat lost")
        return bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def arm(self, timeout=180):
        log("arming (waiting for GPS/EKF pre-arm checks)")
        end = time.time() + timeout
        while time.time() < end:
            if self.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1) == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                log("armed")
                time.sleep(2)  # let the motors spool up before takeoff
                return
            time.sleep(3)
        fail("pre-arm checks never passed")

    def takeoff(self, alt):
        if not self.command_ok(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt,
                               attempts=3, what="takeoff"):
            fail("takeoff rejected")
        log(f"taking off to {alt:.0f} m")
        self.wait_alt(alt)

    def goto(self, lat, lon, alt):
        self.m.mav.set_position_target_global_int_send(
            0, self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            0x0DF8,  # position only
            int(lat * 1e7), int(lon * 1e7), alt,
            0, 0, 0, 0, 0, 0, 0, 0)

    def wait_alt(self, alt, tol=1.0, timeout=120):
        end = time.time() + timeout
        while time.time() < end:
            _, _, cur = self.position()
            if abs(cur - alt) <= tol:
                log(f"altitude {cur:.1f} m")
                return
        fail(f"did not reach {alt} m")

    def fly_to(self, lat, lon, alt, tol=2.0, timeout=300):
        self.goto(lat, lon, alt)
        end, last = time.time() + timeout, 0
        while time.time() < end:
            clat, clon, calt = self.position()
            d = distance_m(clat, clon, lat, lon)
            if time.time() - last > 10:
                log(f"  {d:6.1f} m to target, alt {calt:.1f} m")
                last = time.time()
            if d <= tol and abs(calt - alt) <= 1.0:
                log(f"reached target ({d:.1f} m off)")
                return
        fail("did not reach target")


def main():
    d = Drone(CONNECTION)
    d.wait_gps()
    home_lat, home_lon, _ = d.position(timeout=60)
    drop_lat, drop_lon = offset(home_lat, home_lon, DROP_NORTH, DROP_EAST)
    log(f"home {home_lat:.6f},{home_lon:.6f}  drop point {drop_lat:.6f},{drop_lon:.6f} "
        f"({distance_m(home_lat, home_lon, drop_lat, drop_lon):.0f} m away)")

    d.set_mode("GUIDED")
    d.arm()
    d.takeoff(CRUISE_ALT)

    log("flying to drop point")
    d.fly_to(drop_lat, drop_lon, CRUISE_ALT)

    log(f"descending to {DROP_ALT:.0f} m")
    d.fly_to(drop_lat, drop_lon, DROP_ALT, timeout=120)

    ok = d.command_ok(mavutil.mavlink.MAV_CMD_DO_SET_SERVO, RELEASE_SERVO, RELEASE_PWM,
                      what="payload release")
    log(f"payload release: servo {RELEASE_SERVO} -> {RELEASE_PWM} ({'accepted' if ok else 'NOT accepted'})")
    time.sleep(2)

    log(f"climbing back to {CRUISE_ALT:.0f} m")
    d.fly_to(drop_lat, drop_lon, CRUISE_ALT, timeout=120)

    d.set_mode("RTL")
    log("returning home")
    end, last = time.time() + 600, 0
    while time.time() < end:
        lat, lon, alt = d.position()
        if time.time() - last > 10:
            log(f"  {distance_m(lat, lon, home_lat, home_lon):6.1f} m from home, alt {alt:.1f} m")
            last = time.time()
        if not d.armed():
            lat, lon, alt = d.position()
            log(f"landed and disarmed, {distance_m(lat, lon, home_lat, home_lon):.1f} m from home")
            log("MISSION COMPLETE" if ok else "MISSION COMPLETE (flight ok, payload release not confirmed)")
            return
    fail("did not land in time")


if __name__ == "__main__":
    main()
