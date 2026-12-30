import math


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
    
def proportional_velocity(
    current,
    target,
    max_speed=2.0,
    kp=0.5,
    tolerance=0.1
):
    dist = distance(current, target)

    if dist <= tolerance:
        return (0.0, 0.0, 0.0)

    desired_speed = min(max_speed, kp * dist)

    return velocity_vector(current, target, desired_speed)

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


if __name__ == "__main__":

    current = (8, 6, -4)
    target = (10, 10, -5)
    speed = 2.0

    print("Displacement:", displacement(current, target))
    print("Distance:", distance(current, target))
    print("Velocity:", velocity_vector(current, target, speed))
