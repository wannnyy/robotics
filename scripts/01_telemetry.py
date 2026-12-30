import asyncio
from mavsdk import System


async def main():
    target_altitude = 5.0
    tolerance = 0.5
    required_duration = 5.0
    stable_since = None

    drone = System()

    await drone.connect(
        system_address="udpin://0.0.0.0:14540"
    )

    print("Waiting for drone...")

    async with asyncio.timeout(15):
        async for state in drone.core.connection_state():
            if state.is_connected:
                print("Drone connected!")
                break

    async with asyncio.timeout(10):
        mode = await anext(drone.telemetry.flight_mode())
        armed = await anext(drone.telemetry.armed())

        print(f"Flight mode: {mode}")
        print(f"Armed: {armed}")

    print("Reading position...")

    async with asyncio.timeout(15):
        count = 0

        async for data in drone.telemetry.position_velocity_ned():
            position = data.position

            print(
                f"N: {position.north_m:.3f} | "
                f"E: {position.east_m:.3f} | "
                f"D: {position.down_m:.3f}"
            )

            count += 1

            if count >= 10:
                break
    import time

    # async for position in drone.telemetry.position():
    #     altitude = position.relative_altitude_m
    #     current_time = time.monotonic()
        
    #     start = time.monotonic()
    #     now = 0
    #     if abs(altitude - target_altitude) <= tolerance: 
    #         now = time.monotonic()
    #         if now - start >= 5:
    #             break
    #     else : 
    #         start = time.monotonic()
    #     print ("done elapsed time: ", now, "start_time: ",start)
    #     # Your logic herestable_since = None

    async for position in drone.telemetry.position():

        altitude = position.relative_altitude_m
        current_time = time.monotonic()

        error = abs(altitude - target_altitude)

        if error <= tolerance:

            if stable_since is None:
                stable_since = current_time

            elapsed = current_time - stable_since

            print(
                f"Altitude: {altitude:.2f} m | "
                f"Stable: {elapsed:.2f} s"
            )

            if elapsed >= required_duration:
                print("Stable hover achieved!")
                break

        else:
            stable_since = None



if __name__ == "__main__":
    asyncio.run(main())