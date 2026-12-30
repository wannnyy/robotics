import asyncio
import time
from mavsdk import System

TARGET_ALTITUDE = 5.0
TOLERANCE = 0.5
HOVER_DURATION = 5.0
MISSION_TIMEOUT = 30.0

async def connect_drone():
    drone = System()

    await drone.connect(
        system_address="udpin://0.0.0.0:14540"
    )

    async with asyncio.timeout(15):
        async for state in drone.core.connection_state():
            if state.is_connected:
                print("Connected to drone!")
                return drone

    raise RuntimeError("Connection stream ended")

async def wait_until_healthy(drone):

    print("Waiting for navigation health...")

    async with asyncio.timeout(30):
        async for health in drone.telemetry.health():

            if (
                health.is_global_position_ok
                and health.is_local_position_ok
                and health.is_home_position_ok
            ):
                print("Navigation ready!")
                return

    raise RuntimeError("Health stream ended")

async def takeoff(drone):

    print("Setting takeoff altitude...")
    await drone.action.set_takeoff_altitude(TARGET_ALTITUDE)

    print("Arming...")
    await drone.action.arm()

    print("Taking off...")
    await drone.action.takeoff()

async def verify_hover(drone):

    stable_since = None
    previous_time = None

    async for position in drone.telemetry.position():

        altitude = position.relative_altitude_m
        now = time.monotonic()

        if previous_time is not None:
            if now - previous_time > 1.0:
                stable_since = None

        previous_time = now

        error = abs(altitude - TARGET_ALTITUDE)

        if error <= TOLERANCE:

            if stable_since is None:
                stable_since = now

            elapsed = now - stable_since

            print(
                f"Altitude: {altitude:.2f} m | "
                f"Stable: {elapsed:.2f} s"
            )

            if elapsed >= HOVER_DURATION:
                print("Stable hover achieved!")
                return

        else:
            stable_since = None
            print(f"Altitude: {altitude:.2f} m")

    raise RuntimeError("Position stream ended")

async def land(drone):

    print("Landing...")
    await drone.action.land()

    async with asyncio.timeout(45):
        async for in_air in drone.telemetry.in_air():
            if not in_air:
                print("Touchdown confirmed!")
                break
        else:
            raise RuntimeError("In-air stream ended")

    async with asyncio.timeout(20):
        async for armed in drone.telemetry.armed():
            if not armed:
                print("Disarming confirmed!")
                return

    raise RuntimeError("Armed stream ended")

async def main():

    drone = await connect_drone()
    await wait_until_healthy(drone)

    try:
        async with asyncio.timeout(MISSION_TIMEOUT):
            await takeoff(drone)
            await verify_hover(drone)

    except TimeoutError:
        print("Mission timeout. Attempting landing.")
        raise

    except Exception as error:
        print(f"Mission failed: {error}")
        raise

    finally:
        await land(drone)

    print("Mission completed successfully!")


if __name__ == "__main__":
    asyncio.run(main())
