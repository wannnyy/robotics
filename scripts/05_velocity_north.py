"""Exercise 7. Local PX4 SITL only. No arguments = offline checks, no connection."""
import argparse
import asyncio
import importlib
import math
import os
from pathlib import Path
import time

from arrival_timer import ArrivalTimer
from velocity_guidance import proportional_velocity

ZERO = (0.0, 0.0, 0.0)
GAP = 0.5  # SITL receive deadline at nominal 10 Hz, independent of mission timeout


# async def send(drone, velocity, packet):
#     if not all(map(math.isfinite, velocity)) or math.hypot(*velocity) > 2.000001:
#         raise ValueError("Invalid velocity command")
#     async with asyncio.timeout(GAP):
#         await drone.offboard.set_velocity_ned(packet(*velocity, 0.0))
async def send(drone, velocity, packet, *, max_speed=2.0):
    if not math.isfinite(max_speed) or max_speed <= 0:
        raise ValueError("Invalid speed limit")

    if (
        not all(map(math.isfinite, velocity))
        or math.hypot(*velocity) > max_speed + 1e-6
    ):
        raise ValueError(f"Invalid velocity command: {velocity}")

    async with asyncio.timeout(GAP):
        await drone.offboard.set_velocity_ned(
            packet(*velocity, 0.0)
        )


async def follow(drone, target, packet, *, gap=GAP, clock=time.monotonic):
    """One fresh position per iteration. Never reuse the last sample for dwell."""
    timer = ArrivalTimer(radius=0.5, dwell=1.0, max_gap=gap)
    stream = drone.telemetry.position_velocity_ned()
    start = clock()
    deadline = start + gap
    peak = overshoot = 0.0
    count = 0
    while True:
        # Covers silence before the first message and between later messages.
        try:
            # Another layer of protection. If the stream is slient this will raise the error. 
            # since the top timer was already run.
            # Current layer
            # Position telemetry -> 0.5 s
            # Flight mode and armed telemerry -> 4.0 s
            # Navigation -> 30.0s 
            
            async with asyncio.timeout(max(0, deadline - clock())):
                sample = await anext(stream)
        except StopAsyncIteration as exc:
            raise RuntimeError("Position stream ended") from exc
        except TimeoutError as exc:
            raise TimeoutError("Position stream silent") from exc
        now = clock()
        if now > deadline:
            raise TimeoutError("Position arrived late")
        deadline = now + gap
        p, v = sample.position, sample.velocity
        current = (p.north_m, p.east_m, p.down_m)
        measured = math.hypot(v.north_m_s, v.east_m_s)
        if not all(map(math.isfinite, (*current, measured, v.down_m_s))):
            raise ValueError("Non-finite NED telemetry")
        error = math.dist(current, target)
        peak = max(peak, measured)
        overshoot = max(overshoot, current[0] - target[0])
        count += 1

        # The two functions you tested in Exercises 4 and 6 meet here.
        if timer.update(now, error):
            await send(drone, ZERO, packet)
            print(f"Arrival verified in {now-start:.2f} s | 3D error {error:.3f} m | "
                  f"peak horizontal speed {peak:.2f} m/s | north overshoot {overshoot:.3f} m "
                  f"| {count} samples")
            return
        command = proportional_velocity(current, target, max_speed=2.0,
                                        kp=0.5, tolerance=0.1)
        await send(drone, command, packet)
        print(f"{now-start:5.2f} s | error {error:.3f} m | "
              f"requested N {command[0]:+.2f} | measured N {v.north_m_s:+.2f} m/s")


async def monitor(stream, ready, valid, name):
    while True:
        async with asyncio.timeout(4):
            state = await anext(stream)
        if not valid(state):
            raise RuntimeError(f"Lost {name}: {state}")
        ready.set()


async def fly_to_waypoint(drone, target, packet, *, gap=GAP, clock=time.monotonic,
                          leg_timeout=30):
    mode, armed = asyncio.Event(), asyncio.Event()
    async with asyncio.timeout(leg_timeout):
        async with asyncio.TaskGroup() as group:
            watchers = [
                group.create_task(monitor(drone.telemetry.flight_mode(), mode,
                                          lambda m: m.name == "OFFBOARD", "Offboard")),
                group.create_task(monitor(drone.telemetry.armed(), armed, bool, "arming")),
            ]
            await mode.wait()
            await armed.wait()
            await follow(drone, target, packet, gap=gap, clock=clock)
            for task in watchers:
                task.cancel()


async def mission(drone, base, packet, *, gap=GAP, clock=time.monotonic,
                  leg_timeout=30):
    """Requires an initially disarmed, grounded simulator."""
    async with asyncio.timeout(35):
        await base.wait_until_healthy(drone)
        if await anext(drone.telemetry.armed()) or await anext(drone.telemetry.in_air()):
            raise RuntimeError("Expected a disarmed simulator on the ground")
    attempted = False
    try:
        async with asyncio.timeout(100):
            await base.takeoff(drone)
            await base.verify_hover(drone)
            origin = await base.get_position(drone)
            if not all(map(math.isfinite, origin)):
                raise ValueError("Invalid hover origin")
            target = base.calculate_target(origin, (10.0, 0.0, 0.0))
            print("Measured hover", origin, "target", target)
            attempted = True
            await base.start_offboard(drone, origin)
            try:
                await fly_to_waypoint(drone, target, packet, gap=gap, clock=clock,
                                      leg_timeout=leg_timeout)
            except TimeoutError as exc:
                raise TimeoutError("Northbound leg timed out") from exc
    finally:
        # Leave the mission timeout before starting bounded recovery. The
        # original land() verifies touchdown and automatic disarming separately.
        try:
            if attempted:
                try:
                    await send(drone, ZERO, packet)
                finally:
                    async with asyncio.timeout(5):
                        await drone.offboard.stop()
        finally:
            async with asyncio.timeout(75):
                await base.land(drone)
    print("Single leg, touchdown and disarming confirmed.")


def local_sitl():
    for link in Path("/proc").glob("[0-9]*/exe"):
        try:
            path = link.readlink()
            if link.parent.stat().st_uid == os.getuid() and path.name == "px4" and "px4_sitl" in str(path):
                return True
        except OSError:
            continue
    return False


async def run_sitl(base, packet):
    # Local-process check is an extra guard, not proof of the UDP peer's identity.
    if not local_sitl():
        raise RuntimeError("No local PX4 SITL executable detected in WSL")
    if input("Only the simulated X500 connected? Type SITL to arm it: ") != "SITL":
        return
    from mavsdk import System
    drone = System()
    async with asyncio.timeout(20):
        await drone.connect(system_address="udpin://127.0.0.1:14540")
        async for state in drone.core.connection_state():
            if state.is_connected:
                break
        else:
            raise RuntimeError("Connection stream ended")
    await mission(drone, base, packet)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sitl", action="store_true", help="Arm and fly the local simulator")
    args = parser.parse_args()
    from mavsdk.offboard import VelocityNedYaw
    base = importlib.import_module("04_fly_north")
    for name in ("wait_until_healthy", "takeoff", "verify_hover", "get_position",
                 "calculate_target", "start_offboard", "land"):
        if not callable(getattr(base, name, None)):
            raise RuntimeError(f"Missing helper: {name}")
    if args.sitl:
        asyncio.run(run_sitl(base, VelocityNedYaw))
    else:
        from check_north import check
        asyncio.run(check(mission, VelocityNedYaw))
