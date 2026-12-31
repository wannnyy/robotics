"""Session 03 exercise 10. Default = offline. --sitl D1 arms the local simulator."""
import argparse
import asyncio
import csv
from datetime import datetime
from importlib import import_module
import math
from pathlib import Path
import time

from arrival_timer import ArrivalTimer
from velocity_guidance import hybrid_velocity
import square_lab

base = import_module("04_fly_north")
north = import_module("05_velocity_north")
ROOT = Path(__file__).resolve().parents[1]
GAP = 0.5
ALPHA = 0.5  # Fixed for all three trials.
MAX_SPEED = 3.0


class Leg:
    """One independent arrival clock per waypoint. Coordinates are absolute NED."""
    def __init__(self, target, strategy):
        self.target = target
        self.strategy = strategy
        self.timer = ArrivalTimer(radius=0.5, dwell=1.0, max_gap=GAP)

    def step(self, now, current):
        error = math.dist(current, self.target)
        if not math.isfinite(error):
            raise ValueError("Invalid position")
        arrived = self.timer.update(now, error)
        if arrived:
            return north.ZERO, True
        if self.strategy != "D":
            raise ValueError("Expected strategy D")
        cmd = hybrid_velocity(
            current,
            self.target,
            alpha=ALPHA,
            max_speed=MAX_SPEED
        )
        return cmd, False


def offline():
    """Exercise all four directions without a connection or simulator."""
    for d, expected in [
    (0, 0),
    (0.1, 0),
    (0.5, (0.25 + math.sqrt(0.4)) / 2),
    (3.2, min(MAX_SPEED, 1.6)),
    (10, (min(MAX_SPEED, 5.0)
          + min(MAX_SPEED, math.sqrt(8))) / 2)
    ]:
        v, done = Leg((d,0.,0.),"D").step(0.,(0.,0.,0.))
        if done or math.dist(v, (expected,0.,0.)) > 1e-7 or not all(map(math.isfinite,v)):
            raise ValueError(f"Unexpected blend at {d} m: {v}")
        
    origin = (1.5, -2., -5.)
    goals = base.generate_square_waypoints(origin, 10)
    if list(map(tuple, goals)) != [(11.5,-2.,-5.), (11.5,8.,-5.), (1.5,8.,-5.), origin]:
        raise ValueError("Unexpected square geometry")
    for strategy in ("D",):
        pos = origin
        elapsed = 0
        for goal in goals:
            leg = Leg(goal, strategy)
            for i in range(301):
                cmd, done = leg.step((elapsed+i)/10, pos)
                if not math.isfinite(math.hypot(*cmd)) or math.hypot(*cmd) > MAX_SPEED + 1e-6:
                    raise ValueError(f"Invalid command {cmd} at {pos} toward {goal}")
                if done:
                    if tuple(cmd)!=north.ZERO or math.dist(pos, goal)>.5 or i<10:
                        raise RuntimeError("Invalid arrival")
                    elapsed += i
                    break
                pos = tuple(p+v/10 for p,v in zip(pos, cmd, strict=True))
            else:
                raise TimeoutError("Ideal leg timed out")
        print(f"{strategy}: 4/4 verified | ideal 10 Hz model {elapsed/10:.1f} s")
    print("Offline checks passed. No connection made during checks.")


async def trial(key, log, trace):
    from mavsdk import System
    from mavsdk.offboard import VelocityNedYaw

    async def connect_drone():
        drone = System()
        async with asyncio.timeout(20):
            await drone.connect(system_address="udpin://127.0.0.1:14540")
            async for state in drone.core.connection_state():
                if state.is_connected:
                    return drone
        raise RuntimeError("Connection stream ended")

    async def healthy(drone):
        async with asyncio.timeout(35):
            await base.wait_until_healthy(drone)
            if await anext(drone.telemetry.in_air()) or await anext(drone.telemetry.armed()):
                raise RuntimeError("Expected a grounded, disarmed simulator")

    async def waypoint(drone, target):
        leg = Leg(target, key[0])
        stream = drone.telemetry.position_velocity_ned()
        mode, armed = asyncio.Event(), asyncio.Event()
        async def send(cmd):
            await north.send(
                drone,
                cmd,
                VelocityNedYaw,
                max_speed=MAX_SPEED
            )
        try:
            async with asyncio.timeout(30), asyncio.TaskGroup() as group:
                monitors = [
                    group.create_task(north.monitor(drone.telemetry.flight_mode(), mode,
                                      lambda m:m.name == "OFFBOARD", "Offboard")),
                    group.create_task(north.monitor(drone.telemetry.armed(), armed, bool, "arming")),
                ]
                await mode.wait()
                await armed.wait()
                deadline = time.monotonic()+GAP
                while True:
                    async with asyncio.timeout(max(0, deadline-time.monotonic())):
                        pv = await anext(stream)
                    now = time.monotonic()
                    if now > deadline:
                        raise TimeoutError("Position late")
                    deadline = now+GAP
                    p,v = pv.position,pv.velocity
                    pos = (p.north_m,p.east_m,p.down_m)
                    vel = (v.north_m_s,v.east_m_s,v.down_m_s)
                    if not all(map(math.isfinite, vel)):
                        raise ValueError("Invalid velocity")
                    cmd, done = leg.step(now,pos)
                    await send(cmd)
                    trace.writerow([now-log.start, log.k, *pos, *target, *cmd, *vel, done])
                    if done:
                        break
                for task in monitors:
                    task.cancel()
        finally:
            await send(north.ZERO)

    # Recorder handles sequencing, independent logging, mode checks and landing.
    helpers = dict(connect_drone=connect_drone, wait_until_healthy=healthy,
                   takeoff=base.takeoff, verify_hover=base.verify_hover,
                   start_offboard=base.start_offboard, land=base.land,
                   generate_square_waypoints=base.generate_square_waypoints,
                   fly_to_waypoint=waypoint)
    await square_lab.fly(log, helpers)


def run(key):
    if not north.local_sitl():
        raise RuntimeError("No local PX4 SITL process detected")
    if input(f"{key} | Only local Gazebo X500 connected? Type SITL to arm: ") != "SITL":
        return
    folder = ROOT/"experiments"
    folder.mkdir(exist_ok=True)
    stem = f"square_{key}_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    path = folder/(stem+".csv")
    print("Saving", path)
    with path.open("x",newline="",buffering=1) as f:
        log = square_lab.Log(f)
        try:
            with (folder/("commands_"+stem+".csv")).open("x",newline="",buffering=1) as c:
                writer = csv.writer(c)
                writer.writerow("elapsed_s leg n e d target_n target_e target_d cmd_n cmd_e cmd_d measured_n measured_e measured_d arrived".split())
                asyncio.run(trial(key,log,writer))
        finally:
            f.flush()
            square_lab.report(path)
    with path.open() as f:
        ts = [float(r["elapsed_s"]) for r in csv.DictReader(f) if r["phase"]=="navigation"]
    print(f"{key} navigation {ts[-1]-ts[0]:.2f} s | touchdown and disarming confirmed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sitl",choices=["D1","D2","D3"])
    args = parser.parse_args()
    print(f"Strategy D | alpha={ALPHA} | proportional + braking")
    offline()
    if args.sitl:
        run(args.sitl)
