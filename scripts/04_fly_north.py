import asyncio
import time
from mavsdk import System
import math

from mavsdk.offboard import (
    OffboardError,
    PositionNedYaw
)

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

async def get_position(drone):

    async with asyncio.timeout(5):

        data = await anext(
            drone.telemetry.position_velocity_ned()
        )

        position = data.position

        return (
            position.north_m,
            position.east_m,
            position.down_m
        )


def distance(current, target):
    # Your implementation
    return math.sqrt((target[0] - current[0]) ** 2 +
                     (target[1] - current[1]) ** 2 +
                     (target[2] - current[2]) ** 2)
    
def calculate_target(current, offset):

    # Your implementation
    return (current[0] + offset[0],
            current[1] + offset[1],
            current[2] + offset[2])
    
def displacement(current, target):
    # Your implementation
    return (target[0] - current[0],
            target[1] - current[1],
            target[2] - current[2])


def distance(current, target):
    # Your implementation
    return math.sqrt((target[0] - current[0]) ** 2 +
                     (target[1] - current[1]) ** 2 +
                     (target[2] - current[2]) ** 2)

def velocity_vector(current, target, speed):
    # Your implementation
    disp = displacement(current, target)
    dist = distance(current, target)
    if dist <= 0.1:
        return (0.0, 0.0,0.0)
    
    return (disp[0] / dist * speed,
            disp[1] / dist * speed,
            disp[2] / dist * speed)
    
def braking_velocity(
    current,
    target,
    max_speed=2.0,
    max_deceleration=0.4,
    tolerance=0.1
):
    dist = distance(current, target)

    if dist <= tolerance:
        return (0.0, 0.0, 0.0)

    desired_speed = min(
        max_speed,
        math.sqrt(2 * max_deceleration * dist)
    )

    return velocity_vector(current, target, desired_speed)

# async def wait_for_waypoint(
#     drone,
#     target,
#     tolerance=0.5,
#     required_duration=1.0,
#     timeout=30
# ):

#     stable_since = None
#     # way_point = calculate_target(await get_position(drone), target)
#     current = await get_position(drone)

#     await drone.offboard.set_position_ned(
#         PositionNedYaw(*current, 0.0)
#         # Equivalent to
#         # PositionNedYaw(current[0], current[1], current[2], 0.0)
# )
#     # Initial position
#     # await drone.offboard.set_position_ned(PositionNedYaw(0.0,0.0,-5.0,0.0))
#     await asyncio.sleep(1.5)
#     try: 
#         await drone.offboard.start()
#         await drone.offboard.set_position_ned(PositionNedYaw(target[0], target[1], target[2], 0.0))
    
#     # except OffboardError as error:
#     #     print(f"Starting offboard mode failed: {error._result.result}")
#     #     await drone.action.land() 
#     except OffboardError as error:
#         print(f"Offboard failed: {error}")
#         raise
#         # Might introduce a bug because the drone lands before reaching the waypoint.
    
#     async with asyncio.timeout(timeout):

#         async for data in drone.telemetry.position_velocity_ned():

#             current = (
#                 data.position.north_m,
#                 data.position.east_m,
#                 data.position.down_m
#             )

#             # 1. Calculate Euclidean distance
#             dist = distance(current, target)

#             # 2. Check tolerance
#             if dist <= tolerance:
                
#                 if stable_since is None:
#                     stable_since = time.monotonic()

#                 elapsed = time.monotonic() - stable_since

#                 print(
#                     f"Distance to waypoint: {dist:.2f} m | "
#                     f"Stable: {elapsed:.2f} s |"
#                     f" Waypoint: {target}"   
#                 )

#                 # 4. Return when arrival is confirmed
#                 if elapsed >= required_duration:
#                     print("Waypoint reached and stable!")
#                     return
#             # 3. Start or reset timer
#             else:
#                 stable_since = None
                
#                 print(f"Distance to waypoint: {dist:.2f} m")
            
#     raise RuntimeError("Position stream ended")

async def wait_for_waypoint(
    drone,
    target,
    tolerance=0.5,
    required_duration=1.0,
    timeout=30
):

    stable_since = None
    previous_time = None

    async with asyncio.timeout(timeout):

        async for data in drone.telemetry.position_velocity_ned():

            current = (
                data.position.north_m,
                data.position.east_m,
                data.position.down_m
            )

            now = time.monotonic()
            dist = distance(current, target)

            if previous_time is not None:
                if now - previous_time > 1.0:
                    stable_since = None

            previous_time = now

            if dist <= tolerance:

                if stable_since is None:
                    stable_since = now

                elapsed = now - stable_since

                print(
                    f"Distance: {dist:.2f} m | "
                    f"Stable: {elapsed:.2f} s"
                )

                if elapsed >= required_duration:
                    print("Waypoint reached and stable!")
                    return

            else:
                stable_since = None
                print(f"Distance: {dist:.2f} m")

    raise RuntimeError("Position stream ended")

async def start_offboard(drone, current):

    print("Initializing Offboard mode...")

    await drone.offboard.set_position_ned(
        PositionNedYaw(*current, 0.0)
    )

    await asyncio.sleep(1.5)

    await drone.offboard.start()

    print("Offboard started!")
    
async def fly_to_waypoint(drone, target):

    print(f"Flying to waypoint: {target}")

    await drone.offboard.set_position_ned(
        PositionNedYaw(*target, 0.0)
    )

    await wait_for_waypoint(
        drone,
        target,
        tolerance=0.5,
        required_duration=1.0,
        timeout=30
    )
    
def generate_square_waypoints(origin, side_length):

    # Your implementation
    p1 = (origin[0] + side_length, origin[1], origin[2])
    p2 = (origin[0] + side_length, origin[1] + side_length, origin[2])
    p3 = (origin[0], origin[1] + side_length, origin[2])
    p4 = (origin[0], origin[1], origin[2])
    
    return [p1, p2, p3, p4]



async def main():

    drone = await connect_drone()
    await wait_until_healthy(drone)

    offboard_active = False

    try:
        async with asyncio.timeout(150):

            await takeoff(drone)
            await verify_hover(drone)

            # current = await get_position(drone)
            # print(f"Current position: {current}")

            # offset = (10.0, 0.0, 0.0)
            # target = calculate_target(current, offset)

            # print(f"Target position: {target}")
            # print(f"Distance: {distance(current, target):.2f} m")

            # await start_offboard(drone, current)

            # await fly_to_waypoint(drone, target)

            # final_position = await get_position(drone)
            # print(f"Final position: {final_position}")
            
            
            # origin = await get_position(drone)

            # waypoints = generate_square_waypoints(origin, 10)

            # await start_offboard(drone, origin)
            # offboard_active = True

            # for index, target in enumerate(waypoints):

            #     print(f"Flying to waypoint {index + 1}: {target}")
            #     # Record starting time
            #     start_time = time.monotonic()

            #     # Fly to waypoint
            #     await fly_to_waypoint(drone, target)

            #     # Record arrival time
            #     arrival_time = time.monotonic()

            #     # Print elapsed time
            #     elapsed_time = arrival_time - start_time
            #     print(f"Time taken to reach waypoint {index + 1}: {elapsed_time:.2f} s")
            origin = await get_position(drone)

            print(f"Origin: {origin}")

            waypoints = generate_square_waypoints(origin, 10)

            await start_offboard(drone, origin)
            offboard_active = True

            mission_start = time.monotonic()

            results = []

            for index, target in enumerate(waypoints, start=1):

                print(f"\nFlying to waypoint {index}: {target}")

                start_time = time.monotonic()

                await fly_to_waypoint(drone, target)

                elapsed_time = time.monotonic() - start_time

                actual = await get_position(drone)
                error = distance(actual, target)

                results.append({
                    "waypoint": index,
                    "target": target,
                    "actual": actual,
                    "elapsed": elapsed_time,
                    "error": error
                })

                print(f"Elapsed time: {elapsed_time:.2f} s")
                print(f"Position error: {error:.3f} m")

            total_time = time.monotonic() - mission_start

            final_position = await get_position(drone)
            return_error = distance(final_position, origin)

            print("\n===== MISSION SUMMARY =====")

            for result in results:
                print(
                    f"WP {result['waypoint']} | "
                    f"Time: {result['elapsed']:.2f} s | "
                    f"Error: {result['error']:.3f} m"
                )

            print(f"Total navigation time: {total_time:.2f} s")
            print(f"Return position error: {return_error:.3f} m")

            print("Navigation completed!")
            print("Navigation completed!")

    except TimeoutError:
        print("Mission timeout!")
        raise

    except OffboardError as error:
        print(f"Offboard error: {error}")
        raise

    except Exception as error:
        print(f"Mission failed: {error}")
        raise

    finally:

        try:
            if offboard_active:
                async with asyncio.timeout(5):
                    await drone.offboard.stop()
                    print("Offboard stopped!")

        finally:
            await land(drone)

    print("Mission completed successfully!")


if __name__ == "__main__":
    asyncio.run(main())

