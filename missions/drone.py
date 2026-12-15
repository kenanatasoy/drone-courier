"""Shared MAVLink helper for the mission scripts (ArduCopter, SITL or real)."""
import math
import threading
import time

from pymavlink import mavutil

EARTH_R = 6378137.0
T0 = time.time()

_WATCHED = ["HEARTBEAT", "GLOBAL_POSITION_INT", "GPS_RAW_INT", "COMMAND_ACK",
            "PARAM_VALUE", "STATUSTEXT", "SYS_STATUS", "BATTERY_STATUS", "SIMSTATE"]


class MissionError(Exception):
    pass


def log(msg):
    print(f"[{time.time() - T0:6.1f}s] {msg}", flush=True)


def fail(msg):
    raise MissionError(msg)


def distance_m(lat1, lon1, lat2, lon2):
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dlat, dlon = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dlat / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dlon / 2) ** 2
    return 2 * EARTH_R * math.asin(math.sqrt(a))


def offset(lat, lon, north_m, east_m):
    return (lat + math.degrees(north_m / EARTH_R),
            lon + math.degrees(east_m / (EARTH_R * math.cos(math.radians(lat)))))


class Drone:
    """One vehicle. All state (mode, armed, position) is updated by poll()."""

    def __init__(self, url):
        log(f"connecting to {url}")
        self.m = None
        end = time.time() + 90
        while self.m is None:
            try:
                self.m = mavutil.mavlink_connection(url, source_system=255)
            except OSError as e:
                if time.time() > end:
                    fail(f"cannot connect: {e}")
                time.sleep(3)
        self.sysid = None
        self.mode = None
        self.armed = False
        self.lat = self.lon = self.alt = self.alt_amsl = None
        self.true_lat = self.true_lon = None   # SITL only: real position, not the estimate
        self.gps_fix = 0
        self.volts = None            # battery voltage
        self.batt_pct = None         # battery remaining, percent
        self.mah = None              # battery consumed, mAh
        self.amps = None             # battery current, A
        self.boot_ms = 0             # vehicle clock (simulated time in SITL)
        self._sim_restore = {}
        self.sats = 0
        self.other_gcs = False       # another ground station (e.g. QGroundControl) is connected
        self.send_heartbeats = True  # the vehicle's GCS failsafe watches these
        self._pos_stamp = 0.0

        end = time.time() + 60
        while self.sysid is None and time.time() < end:
            hb = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
            if hb is not None and self._is_vehicle(hb):
                self.sysid = hb.get_srcSystem()
                self.m.target_system = self.sysid
                self.m.target_component = hb.get_srcComponent()
        if self.sysid is None:
            fail("no heartbeat from a vehicle")
        log(f"heartbeat from vehicle {self.sysid}")
        self.mode_ids = self.m.mode_mapping()
        self.mode_names = {v: k for k, v in self.mode_ids.items()}

        threading.Thread(target=self._heartbeat_loop, daemon=True).start()
        self.m.mav.request_data_stream_send(
            self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)

    # --- plumbing -------------------------------------------------------

    @staticmethod
    def _is_vehicle(hb):
        return (hb.type != mavutil.mavlink.MAV_TYPE_GCS
                and hb.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID)

    def _heartbeat_loop(self):
        while True:
            if self.send_heartbeats:
                self.m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                                          mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            time.sleep(0.2)  # 5 Hz, so the link also survives a sped-up simulation

    def poll(self, timeout=1.0):
        """Read one message and fold it into the vehicle state."""
        msg = self.m.recv_match(type=_WATCHED, blocking=True, timeout=timeout)
        if msg is None:
            return None
        kind = msg.get_type()
        if kind == "HEARTBEAT":
            if not self._is_vehicle(msg):
                self.other_gcs = True
            elif msg.get_srcSystem() == self.sysid:
                self.mode = msg.custom_mode
                self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        elif kind == "GLOBAL_POSITION_INT":
            self.lat, self.lon = msg.lat / 1e7, msg.lon / 1e7
            self.alt = msg.relative_alt / 1000.0
            self.alt_amsl = msg.alt / 1000.0
            self.boot_ms = msg.time_boot_ms
            self._pos_stamp = time.time()
        elif kind == "GPS_RAW_INT":
            self.gps_fix, self.sats = msg.fix_type, msg.satellites_visible
        elif kind == "SIMSTATE":
            self.true_lat, self.true_lon = msg.lat / 1e7, msg.lng / 1e7
        elif kind == "SYS_STATUS":
            self.volts = msg.voltage_battery / 1000.0
            self.batt_pct = msg.battery_remaining
        elif kind == "BATTERY_STATUS":
            self.mah = msg.current_consumed
            self.amps = msg.current_battery / 100.0
        elif kind == "STATUSTEXT":
            if not msg.text.startswith("Arm: "):  # repeated on every arming attempt
                log(f"  vehicle: {msg.text}")
        return msg

    def wait(self, condition, timeout, what):
        end = time.time() + timeout
        while time.time() < end:
            self.poll()
            if condition():
                return
        fail(f"timed out waiting for {what}")

    def sleep(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            self.poll(timeout=0.5)

    def mode_name(self):
        return self.mode_names.get(self.mode, str(self.mode))

    def distance_to(self, lat, lon):
        return distance_m(self.lat, self.lon, lat, lon)

    def battery(self):
        return f"{self.volts:.1f} V, {self.batt_pct}% left, {self.mah} mAh used"

    # --- simulation settings (SITL only) --------------------------------

    def sim_set(self, name, value, normal):
        """Change a SIM_* parameter and remember what to restore it to."""
        self._sim_restore.setdefault(name, normal)
        self.set_param(name, value)

    def sim_restore(self):
        for name, normal in self._sim_restore.items():
            try:
                self.set_param(name, normal)
            except MissionError:
                log(f"could not restore {name}")
        self._sim_restore = {}

    # --- commands -------------------------------------------------------

    def command(self, cmd, *params, timeout=5):
        """Send a COMMAND_LONG and return the MAV_RESULT of its ack (None if no ack)."""
        p = list(params) + [0] * (7 - len(params))
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component, cmd, 0, *p)
        end = time.time() + timeout
        while time.time() < end:
            msg = self.poll()
            if msg is not None and msg.get_type() == "COMMAND_ACK" and msg.command == cmd:
                return msg.result
        return None

    def command_ok(self, cmd, *params, attempts=1, what="command"):
        for i in range(attempts):
            result = self.command(cmd, *params)
            if result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                return True
            log(f"  {what} not accepted (result={result}), attempt {i + 1}/{attempts}")
            self.sleep(2)
        return False

    def set_param(self, name, value, timeout=10):
        end = time.time() + timeout
        while time.time() < end:
            self.m.mav.param_set_send(self.m.target_system, self.m.target_component,
                                      name.encode(), float(value),
                                      mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
            retry = time.time() + 2
            while time.time() < retry:
                msg = self.poll()
                if (msg is not None and msg.get_type() == "PARAM_VALUE"
                        and msg.param_id == name and abs(msg.param_value - value) < 1e-3):
                    log(f"param {name} = {value:g}")
                    return
        fail(f"could not set {name}")

    def set_home(self, lat, lon, alt_amsl):
        """Pin the home point. ArduCopter moves home to wherever it is armed, so a
        mission that lands and re-arms away from base must set it back before RTL."""
        if not self.command_ok(mavutil.mavlink.MAV_CMD_DO_SET_HOME, 0, 0, 0, 0,
                               lat, lon, alt_amsl, attempts=3, what="set home"):
            fail("could not set home")
        log(f"home set back to {lat:.6f},{lon:.6f}")

    def set_mode(self, name):
        mode_id = self.mode_ids[name]
        end = time.time() + 15
        while time.time() < end:
            self.m.set_mode(mode_id)
            retry = time.time() + 2
            while time.time() < retry:
                self.poll()
                if self.mode == mode_id:
                    log(f"mode {name}")
                    return
        fail(f"could not switch to {name}")

    # --- flight ---------------------------------------------------------

    def wait_gps(self, timeout=120):
        log("waiting for GPS fix")
        self.wait(lambda: self.gps_fix >= 3 and self.lat is not None
                  and (abs(self.lat) > 1e-6 or abs(self.lon) > 1e-6), timeout, "GPS fix")
        log(f"GPS fix, {self.sats} satellites")

    def arm(self, timeout=180):
        log("arming (waiting for GPS/EKF pre-arm checks)")
        end = time.time() + timeout
        while time.time() < end:
            if self.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1) \
                    == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                log("armed")
                # Take off promptly: the autopilot disarms after DISARM_DELAY (10 s of
                # simulated time) on the ground, and a sped-up simulation gets there fast.
                self.sleep(0.3)
                return
            self.sleep(3)
        fail("pre-arm checks never passed")

    def takeoff(self, alt):
        if not self.command_ok(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt,
                               attempts=3, what="takeoff"):
            fail("takeoff rejected")
        log(f"taking off to {alt:.0f} m")
        self.wait(lambda: abs(self.alt - alt) <= 1.0, 120, f"altitude {alt} m")
        log(f"altitude {self.alt:.1f} m")

    def goto(self, lat, lon, alt):
        self.m.mav.set_position_target_global_int_send(
            0, self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            0x0DF8,  # position only
            int(lat * 1e7), int(lon * 1e7), alt,
            0, 0, 0, 0, 0, 0, 0, 0)

    def fly_to(self, lat, lon, alt, tol=2.0, timeout=300):
        self.goto(lat, lon, alt)
        end, last = time.time() + timeout, 0
        while time.time() < end:
            self.poll()
            d = self.distance_to(lat, lon)
            if time.time() - last > 10:
                log(f"  {d:6.1f} m to target, alt {self.alt:.1f} m")
                last = time.time()
            if d <= tol and abs(self.alt - alt) <= 1.0:
                log(f"reached target ({d:.1f} m off)")
                return
        fail("did not reach target")

    def recover_if_flying(self):
        """If a previous run left the vehicle in the air, bring it home first."""
        self.sleep(3)
        if not self.armed:
            return
        self.wait(lambda: self.lat is not None, 30, "position")
        log(f"vehicle is still armed (mode {self.mode_name()}), sending it home first")
        if self.mode_name() not in ("RTL", "LAND"):
            self.set_mode("RTL")
        self.wait(lambda: not self.armed, 600, "landing")
        log("landed and disarmed")
        self.sleep(5)

    def wait_landed(self, home_lat, home_lon, timeout=600):
        """Wait until the vehicle has landed and disarmed; return distance from home."""
        end, last = time.time() + timeout, 0
        while time.time() < end:
            self.poll()
            if time.time() - last > 10:
                log(f"  {self.distance_to(home_lat, home_lon):6.1f} m from home, "
                    f"alt {self.alt:.1f} m, mode {self.mode_name()}")
                last = time.time()
            if not self.armed:
                d = self.distance_to(home_lat, home_lon)
                log(f"landed and disarmed, {d:.1f} m from home")
                return d
        fail("did not land in time")
