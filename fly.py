"""Starts the simulator (simulator.sh), flies it with MAVSDK and stops it.

1. takeoff: arms and takes off (as `commander takeoff`), waits until the take-off ends.
2. fly_to: sends the navigation point OFFSET_NORTH_M, OFFSET_EAST_M from home, waits until the aircraft is there.
3. swing: Position mode, a virtual joystick with roll ROLL_AMPLITUDE * sin(2 pi ROLL_FREQUENCY_HZ t) and the other
   axes at PITCH, THROTTLE and YAW (normalized stick, -1..1, throttle 0..1) for DURATION_S, recorded by record.sh.
Then the simulator is stopped.

usage: .venv/bin/python3 fly.py [output_bag]   (default records/<YYYYmmdd_HHMMSS>)
"""
import asyncio
import logging
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

from mavsdk.asyncio import ComponentType, Configuration, Mavsdk
from mavsdk.asyncio.plugins.action import ActionAsync, ActionError
from mavsdk.asyncio.plugins.manual_control import ManualControlAsync
from mavsdk.asyncio.plugins.param import ParamAsync
from mavsdk.asyncio.plugins.telemetry import FlightMode, TelemetryAsync

OFFSET_NORTH_M = 0.0
OFFSET_EAST_M = 3000.0
ROLL_AMPLITUDE = 0.7
ROLL_FREQUENCY_HZ = 1.0 / 15.0
PITCH = 0.0
THROTTLE = 0.5
YAW = 0.0
DURATION_S = 600.0

ROOT = Path(__file__).resolve().parent
CONNECTION = "udpin://0.0.0.0:14540"
RATE_HZ = 20.0
ARRIVAL_M = 100.0
EARTH_RADIUS_M = 6371000.0

log = logging.getLogger("fly")


async def takeoff(action, telemetry):
    while True:
        try:
            await action.arm()
            await action.takeoff()
            break
        except ActionError as error:
            log.info("Take-off refused (%s), retrying", error)
            await asyncio.sleep(5.0)
    while await telemetry.flight_mode() != FlightMode.TAKEOFF:
        await asyncio.sleep(1.0)
    log.info("Take-off started")
    while await telemetry.flight_mode() == FlightMode.TAKEOFF:
        await asyncio.sleep(1.0)
    log.info("Take-off done")


async def fly_to(action, telemetry, north, east):
    home = await telemetry.home()
    latitude = home.latitude_deg + math.degrees(north / EARTH_RADIUS_M)
    longitude = home.longitude_deg + math.degrees(east / (EARTH_RADIUS_M * math.cos(math.radians(home.latitude_deg))))
    await action.goto_location(latitude, longitude, (await telemetry.position()).absolute_altitude_m, 0.0)
    log.info("Flying to %.0f m north, %.0f m east of home", north, east)
    while True:
        position = (await telemetry.position_velocity_ned()).position
        if math.hypot(north - position.north_m, east - position.east_m) < ARRIVAL_M:
            break
        await asyncio.sleep(1.0)
    log.info("Point reached")


def stop(process):
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=30.0)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)


async def swing(manual, output):
    for _ in range(int(RATE_HZ)):
        await manual.set_manual_control_input(PITCH, 0.0, THROTTLE, YAW)
        await asyncio.sleep(1.0 / RATE_HZ)
    await manual.start_position_control()
    recorder = subprocess.Popen([str(ROOT / "record.sh"), str(output)], start_new_session=True)
    log.info("Swinging for %.0f s, recording into %s", DURATION_S, output)
    try:
        start = time.monotonic()
        while (t := time.monotonic() - start) < DURATION_S:
            roll = ROLL_AMPLITUDE * math.sin(2.0 * math.pi * ROLL_FREQUENCY_HZ * t)
            await manual.set_manual_control_input(PITCH, roll, THROTTLE, YAW)
            await asyncio.sleep(1.0 / RATE_HZ)
    finally:
        stop(recorder)
    log.info("Swinging done")


async def fly(output):
    mavsdk = Mavsdk(Configuration.create_with_component_type(ComponentType.GROUND_STATION))
    await mavsdk.add_any_connection(CONNECTION)
    drone = await mavsdk.first_autopilot(-1.0)
    await ParamAsync(drone).set_param_int("COM_RC_IN_MODE", 1)
    action, telemetry = ActionAsync(drone), TelemetryAsync(drone)

    await takeoff(action, telemetry)
    await fly_to(action, telemetry, OFFSET_NORTH_M, OFFSET_EAST_M)
    await swing(ManualControlAsync(drone), output)


def main():
    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(message)s", datefmt="%Y-%m-%d %H:%M:%S")
    output = Path(sys.argv[1] if len(sys.argv) > 1 else ROOT / "records" / time.strftime("%Y%m%d_%H%M%S")).resolve()
    simulator = subprocess.Popen(["./simulator.sh"], cwd=ROOT, start_new_session=True)
    try:
        asyncio.run(fly(output))
    finally:
        log.info("Stopping the simulator")
        stop(simulator)


if __name__ == "__main__":
    main()
