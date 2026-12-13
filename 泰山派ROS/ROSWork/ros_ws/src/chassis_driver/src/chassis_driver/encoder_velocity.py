"""Unclipped, time-windowed encoder velocity. Does not integrate or alter pose."""
from collections import deque
import math


class EncoderVelocity:
    def __init__(self, window=0.30):
        if not math.isfinite(window) or window <= 0:
            raise ValueError("velocity window must be positive")
        self.window = window
        self.samples = deque()
        self.distance = self.angle = 0.0

    def update(self, stamp, distance_delta, angle_delta):
        self.distance += distance_delta
        self.angle += angle_delta
        self.samples.append((stamp, self.distance, self.angle))
        while len(self.samples) > 2 and self.samples[1][0] < stamp - self.window:
            self.samples.popleft()
        if len(self.samples) < 2:
            return 0.0, 0.0
        # Fit displacement against receipt time over several reports; a TCP
        # coalescing burst cannot turn a 100ms displacement into a 1ms speed.
        values = [(t - stamp, d, a) for t, d, a in self.samples]
        mean_t = sum(s[0] for s in values) / len(values)
        variance = sum((s[0] - mean_t) ** 2 for s in values)
        if variance < 1e-10:
            return 0.0, 0.0
        return tuple(sum((s[0] - mean_t) * s[i] for s in values) / variance for i in (1, 2))
