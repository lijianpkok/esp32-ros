"""Goal/path mathematics extracted from the real navigation harness."""
import math

def quaternion_yaw(orientation):
    return math.atan2(
        2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
        1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z))


def angle_delta(left, right):
    return math.atan2(math.sin(left - right), math.cos(left - right))


def angle_error(left, right):
    return abs(angle_delta(left, right))


def navigation_path_length(message):
    return sum(math.hypot(right.pose.position.x - left.pose.position.x,
                          right.pose.position.y - left.pose.position.y)
               for left, right in zip(message.poses, message.poses[1:]))


def plan_unsafe(message, grid):
    unsafe = []
    resolution = grid.info.resolution
    origin = grid.info.origin.position
    for pose in message.poses:
        x = int(math.floor((pose.pose.position.x - origin.x) / resolution))
        y = int(math.floor((pose.pose.position.y - origin.y) / resolution))
        if x < 0 or y < 0 or x >= grid.info.width or y >= grid.info.height:
            unsafe.append([x, y, "outside"])
            continue
        value = grid.data[y * grid.info.width + x]
        if value < 0 or value >= 99:
            unsafe.append([x, y, value])
    return unsafe

