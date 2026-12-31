"""Offline exercise 7 integration tests. No network, vehicle or PX4 process."""
import asyncio
import math
from contextlib import redirect_stdout
from io import StringIO
from types import SimpleNamespace as NS


class Fake:
    def __init__(self, case):
        self.case = case
        self.telemetry = self.offboard = self
        self.commands = []
        self.events = []
        self.moving = asyncio.Event()
        self.now = 0.0

    async def armed(self):
        yield "takeoff" in self.events
        await self.moving.wait()
        if self.case == "disarmed":
            yield False
        await asyncio.Future()

    async def in_air(self):
        yield False

    async def flight_mode(self):
        yield NS(name="OFFBOARD")
        await self.moving.wait()
        if self.case == "mode":
            yield NS(name="HOLD")
        await asyncio.Future()

    async def position_velocity_ned(self):
        north = 2.0
        speed = 0.0
        for i in range(160):
            if self.case == "silent" or (i and self.case in ("gap", "mode", "disarmed")):
                await asyncio.Future()
            if i and self.case == "ended":
                return
            await asyncio.sleep(0.01 if self.case == "stuck" else 0)
            self.now = i / 10
            yield NS(position=NS(north_m=north, east_m=3., down_m=-5.),
                     velocity=NS(north_m_s=speed, east_m_s=0., down_m_s=0.))
            speed = self.commands[-1][0]
            if self.case != "stuck":
                north += speed / 10

    async def set_velocity_ned(self, v):
        self.commands.append((v.north_m_s, v.east_m_s, v.down_m_s, v.yaw_deg))
        if v.north_m_s:
            self.moving.set()

    async def wait_until_healthy(self, drone):
        pass

    async def takeoff(self, drone):
        self.events.append("takeoff")

    async def verify_hover(self, drone):
        pass

    async def get_position(self, drone):
        return (2., 3., -5.)

    def calculate_target(self, origin, offset):
        return tuple(x+y for x,y in zip(origin, offset))

    async def start_offboard(self, drone, origin):
        self.events.append("start")

    async def stop(self):
        self.events.append("stop")
        if self.case == "stop_error":
            raise RuntimeError("stop rejected")

    async def land(self, drone):
        self.events.append("land")
        if self.case == "land_error":
            raise RuntimeError("landing unconfirmed")


def messages(exc):
    if isinstance(exc, BaseExceptionGroup):
        return " ".join(messages(child) for child in exc.exceptions)
    return str(exc)


async def check(mission, packet):
    cases = {"normal": None, "stuck": "Northbound leg timed out",
             "silent": "Position stream silent",
             "gap": "Position stream silent", "ended": "Position stream ended",
             "mode": "Lost Offboard", "disarmed": "Lost arming",
             "stop_error": "stop rejected", "land_error": "landing unconfirmed"}
    for case, expected in cases.items():
        fake, log = Fake(case), StringIO()
        with redirect_stdout(log):
            try:
                async with asyncio.timeout(3):
                    await mission(fake, fake, packet, gap=0.5, clock=lambda: fake.now,
                                  leg_timeout=0.15 if case == "stuck" else 30)
            except Exception as exc:
                if not expected or expected not in messages(exc):
                    raise
            else:
                if expected:
                    raise AssertionError(f"{case} should have aborted")
        assert fake.events == ["takeoff", "start", "stop", "land"], fake.events
        assert fake.commands[-1] == (0., 0., 0., 0.)
        assert ("Single leg," in log.getvalue()) == (case == "normal")
        assert all(0 <= n <= 2 and e == d == yaw == 0 for n,e,d,yaw in fake.commands)
        if case == "normal":
            assert fake.commands[0][0] == 2 and math.isclose(fake.now, 8.1)
            assert fake.commands[-2][0] == 0
        print("PASS", case)
    print(f"{len(cases)} offline checks passed. No simulator connection was made.")
