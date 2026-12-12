"""Failsafe tests in SITL: geofence breach, ground-station link loss, low battery.

Each scenario takes off, flies north, triggers one failure and checks that the
vehicle reacts on its own (RTL or LAND) and ends up on the ground, disarmed.

    python failsafe_test.py                # all scenarios
    python failsafe_test.py fence link     # only these
"""
import os
import sys
import time

from pymavlink import mavutil

from drone import Drone, MissionError, fail, log, offset

CONNECTION = os.environ.get("MAV_CONNECTION", "tcp:sitl:5760")
ALT = 30.0
TEST_FENCE_RADIUS = 200.0     # metres, only during the fence test
TRIGGER_DISTANCE = 150.0      # metres from home where link/battery failures are injected
LOW_BATTERY_VOLTS = 20.8      # simulated pack voltage; sags ~0.5 V under load, so it lands
                              # between BATT_LOW_VOLT (21.0) and BATT_CRT_VOLT (19.8)
FULL_BATTERY_VOLTS = 25.2
FAILSAFE_MODES = ("RTL", "LAND", "SMART_RTL")


def start_flight(d):
    """Take off and head north. Returns home position."""
    d.wait_gps()
    home = (d.lat, d.lon)
    d.set_mode("GUIDED")
    d.arm()
    d.takeoff(ALT)
    target = offset(home[0], home[1], 500, 0)
    d.goto(target[0], target[1], ALT)
    log("flying north")
    return home


def fly_until(d, home, distance):
    d.wait(lambda: d.distance_to(*home) >= distance, 120, f"{distance:.0f} m from home")
    log(f"{d.distance_to(*home):.0f} m from home")


def expect_failsafe(d, timeout, what):
    """Wait for the vehicle to leave GUIDED on its own. Returns (mode, seconds)."""
    start = time.time()
    d.wait(lambda: d.mode_name() in FAILSAFE_MODES, timeout, f"{what} failsafe")
    took = time.time() - start
    log(f"vehicle switched to {d.mode_name()} after {took:.1f} s")
    return d.mode_name(), took


def finish(d, home):
    """Wait for the landing. Returns (mode landed in, metres from home)."""
    off = d.wait_landed(*home)
    mode = d.mode_name()
    if mode == "RTL" and off > 5:
        fail(f"RTL ended {off:.1f} m from home")
    return mode, off


def test_fence(d):
    operational = float(os.environ.get("FENCE_RADIUS_M", "5500"))
    try:
        # 1) a target outside the fence must be refused: the vehicle stays put
        d.set_param("FENCE_RADIUS", TEST_FENCE_RADIUS)
        home = start_flight(d)          # commands a point 500 m north, outside the 200 m fence
        d.sleep(20)
        stayed = d.distance_to(*home)
        log(f"target outside the fence: vehicle is {stayed:.0f} m from home after 20 s")
        if stayed > 20:
            fail(f"vehicle moved {stayed:.0f} m toward a target outside the fence")

        # 2) a real breach: fly out legally, then shrink the fence behind the vehicle
        d.set_param("FENCE_RADIUS", operational)
        target = offset(home[0], home[1], 500, 0)
        d.goto(target[0], target[1], ALT)
        fly_until(d, home, TRIGGER_DISTANCE)
        log("fence shrinks to 100 m: vehicle is now outside it")
        d.set_param("FENCE_RADIUS", 100)
        mode, took = expect_failsafe(d, 30, "fence")
        finish(d, home)
        return f"outside target refused; breach -> {mode} after {took:.0f} s"
    finally:
        d.set_param("FENCE_RADIUS", operational)


def test_link(d):
    d.sleep(3)
    if d.other_gcs:
        return None  # another ground station keeps the link alive
    home = start_flight(d)
    fly_until(d, home, TRIGGER_DISTANCE)
    log("ground station goes silent (heartbeats stopped)")
    d.send_heartbeats = False
    try:
        mode, took = expect_failsafe(d, 30, "link loss")
    finally:
        d.send_heartbeats = True
    finish(d, home)
    return f"{mode} {took:.0f} s after the link went silent"


def test_battery(d):
    home = start_flight(d)
    fly_until(d, home, TRIGGER_DISTANCE)
    log(f"battery reads {d.volts:.2f} V, {d.batt_pct}% remaining")
    log(f"simulated battery drops to {LOW_BATTERY_VOLTS} V")
    d.set_param("SIM_BATT_VOLTAGE", LOW_BATTERY_VOLTS)
    try:
        d.sleep(3)
        log(f"battery reads {d.volts:.2f} V")
        mode, took = expect_failsafe(d, 60, "battery")
        landed_in, off = finish(d, home)
    finally:
        d.set_param("SIM_BATT_VOLTAGE", FULL_BATTERY_VOLTS)
    # the battery failsafe stays latched until reboot
    log("rebooting the simulated flight controller")
    d.command(mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1)
    # The simulated pack keeps draining, so the critical stage (LAND) may take over
    # during the final descent. What matters is that the vehicle made it home first.
    if off > 5:
        fail(f"{mode}, then {landed_in}: landed {off:.0f} m from home")
    detail = f"{mode} {took:.0f} s after the voltage dropped, landed {off:.1f} m from home"
    return detail if landed_in == mode else detail + f" (critical stage took over: {landed_in})"


SCENARIOS = {"fence": test_fence, "link": test_link, "battery": test_battery}  # battery last


def main():
    wanted = sys.argv[1:] or list(SCENARIOS)
    unknown = [w for w in wanted if w not in SCENARIOS]
    if unknown:
        print(f"unknown scenario(s): {unknown}; choose from {list(SCENARIOS)}")
        return 2
    d = Drone(CONNECTION)
    d.recover_if_flying()
    results = {}
    for name in [n for n in SCENARIOS if n in wanted]:
        log(f"=== {name} ===")
        try:
            detail = SCENARIOS[name](d)
            results[name] = ("SKIPPED", "another ground station is connected; close it and rerun") \
                if detail is None else ("PASS", detail)
        except MissionError as e:
            results[name] = ("FAIL", str(e))
            log(f"{name} FAILED: {e}")
            break  # vehicle state is unknown, do not start another flight
        d.sleep(5)
    log("=== results ===")
    for name, (status, detail) in results.items():
        log(f"{name:8s} {status:8s} {detail}")
    return 1 if any(s == "FAIL" for s, _ in results.values()) else 0


if __name__ == "__main__":
    sys.exit(main())
