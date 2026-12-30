"""Read-only connectivity check for local PX4 SITL; never arm or command a vehicle."""
import asyncio
from mavsdk import System

async def wait_connected(drone):
    async for state in drone.core.connection_state():
        if state.is_connected:
            return

async def sample_position(drone):
    async for sample in drone.telemetry.position_velocity_ned():
        p = sample.position
        print(f"Local NED position (m): north={p.north_m:.2f}, east={p.east_m:.2f}, down={p.down_m:.2f}")
        return

async def main():
    drone = System()
    await asyncio.wait_for(drone.connect(system_address="udpin://127.0.0.1:14540"), timeout=15)
    await asyncio.wait_for(wait_connected(drone), timeout=30)
    print("Connected on local UDP; waiting for telemetry")
    await asyncio.wait_for(sample_position(drone), timeout=15)

if __name__ == "__main__":
    try:
        asyncio.run(main())
    except asyncio.TimeoutError:
        raise SystemExit("Timed out: confirm local PX4 SITL and UDP 14540")
