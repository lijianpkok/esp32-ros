#!/usr/bin/env python3
"""Incrementally validate LD14P UART frames. No synthetic fallback."""
import struct
from .lidar_packets import crc8


class Parser:
    def __init__(self):
        self.buffer = bytearray()
        self.frames = self.bad_crc = self.discarded = self.wraps = self.invalid_fields = 0
        self.nonzero_points = 0
        self.previous_angle = None
        self.minimum_mm = None
        self.maximum_mm = None
        self.speeds = []

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        while len(self.buffer) >= 2:
            offset = self.buffer.find(b'\x54\x2c')
            if offset < 0:
                keep = 1 if self.buffer[-1] == 0x54 else 0
                remove = len(self.buffer) - keep
                self.discarded += remove
                del self.buffer[:remove]
                break
            if offset:
                self.discarded += offset
                del self.buffer[:offset]
            if len(self.buffer) < 47:
                break
            frame = bytes(self.buffer[:47])
            if crc8(frame[:46]) != frame[46]:
                self.bad_crc += 1
                self.discarded += 1
                del self.buffer[0]
                continue
            del self.buffer[:47]
            speed, start = struct.unpack_from('<HH', frame, 2)
            end, stamp = struct.unpack_from('<HH', frame, 42)
            if start >= 36000 or end >= 36000 or speed == 0 or stamp >= 30000:
                self.invalid_fields += 1
                continue
            if self.previous_angle is not None and self.previous_angle - start > 18000:
                self.wraps += 1
            self.previous_angle = start
            self.frames += 1
            if len(self.speeds) < 10000:
                self.speeds.append(speed / 360.0)
            for i in range(12):
                distance = struct.unpack_from('<H', frame, 6 + 3 * i)[0]
                if distance:
                    self.nonzero_points += 1
                    self.minimum_mm = distance if self.minimum_mm is None else min(self.minimum_mm, distance)
                    self.maximum_mm = distance if self.maximum_mm is None else max(self.maximum_mm, distance)
            frames.append(frame)
        return frames

    def summary(self):
        return {'valid_frames': self.frames, 'bad_crc': self.bad_crc,
                'invalid_fields': self.invalid_fields, 'discarded_bytes': self.discarded,
                'observed_revolutions': self.wraps, 'nonzero_points': self.nonzero_points,
                'minimum_mm': self.minimum_mm, 'maximum_mm': self.maximum_mm,
                'reported_hz_mean': sum(self.speeds) / len(self.speeds) if self.speeds else None}

    def unhealthy(self):
        """Return true when corruption exceeds the accepted real-lidar budget."""
        return (self.invalid_fields != 0 or
                self.bad_crc > max(1, self.frames // 100))
