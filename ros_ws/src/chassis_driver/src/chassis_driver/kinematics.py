#!/usr/bin/env python3
"""Calibrated differential-drive conversion and encoder odometry."""

import math
from .encoder_velocity import EncoderVelocity


RIGHT_METERS_PER_COUNT = 0.1350884841043611 / 1476.0
LEFT_METERS_PER_COUNT = 0.1350884841043611 / 1473.0
WHEEL_TRACK_M = 0.123
MAX_COUNTS_S = 2800.0


def clamp_pair(right, left, limit=MAX_COUNTS_S):
    peak = max(abs(right), abs(left))
    scale = 1.0 if peak <= limit else limit / peak
    return int(round(right * scale)), int(round(left * scale)), scale


def twist_to_counts(linear_x, angular_z, right_m_per_count=RIGHT_METERS_PER_COUNT,
                    left_m_per_count=LEFT_METERS_PER_COUNT, wheel_track=WHEEL_TRACK_M):
    right_m_s = linear_x + angular_z * wheel_track / 2.0
    left_m_s = linear_x - angular_z * wheel_track / 2.0
    return clamp_pair(right_m_s / right_m_per_count,
                      left_m_s / left_m_per_count)


def signed_delta(current, previous):
    value = (int(current) - int(previous)) & 0xFFFFFFFF
    return value - 0x100000000 if value & 0x80000000 else value


class Odometry:
    def __init__(self, velocity_window=0.30, right_m_per_count=RIGHT_METERS_PER_COUNT,
                 left_m_per_count=LEFT_METERS_PER_COUNT, wheel_track=WHEEL_TRACK_M):
        self.right_m_per_count = right_m_per_count
        self.left_m_per_count = left_m_per_count
        self.wheel_track = wheel_track
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.previous_right = None
        self.previous_left = None
        self.previous_time = None
        self.velocity = EncoderVelocity(velocity_window)

    def update(self, right_count, left_count, timestamp):
        if self.previous_right is None:
            self.previous_right = right_count
            self.previous_left = left_count
            self.previous_time = timestamp
            self.velocity.update(timestamp, 0.0, 0.0)
            return None
        dr = signed_delta(right_count, self.previous_right) * self.right_m_per_count
        dl = signed_delta(left_count, self.previous_left) * self.left_m_per_count
        dt = timestamp - self.previous_time
        self.previous_right = right_count
        self.previous_left = left_count
        self.previous_time = timestamp
        if dt <= 0.0:
            return None
        distance = (dr + dl) / 2.0
        delta_yaw = (dr - dl) / self.wheel_track
        middle_yaw = self.yaw + delta_yaw / 2.0
        self.x += distance * math.cos(middle_yaw)
        self.y += distance * math.sin(middle_yaw)
        self.yaw = math.atan2(math.sin(self.yaw + delta_yaw), math.cos(self.yaw + delta_yaw))
        linear, angular = self.velocity.update(timestamp, distance, delta_yaw)
        return {
            "x": self.x, "y": self.y, "yaw": self.yaw,
            "linear": linear, "angular": angular,
            "raw_linear": distance / dt, "raw_angular": delta_yaw / dt,
            "right_delta_m": dr, "left_delta_m": dl, "dt": dt,
        }
