#!/usr/bin/env python3
"""LD14P packet fixtures based on vendor manual v0.1 and supplied CRC table.

These fixtures are synthetic and must not be described as recorded sensor data.
"""
import struct


def crc8(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ (0x4D if crc & 0x80 else 0)) & 0xFF
    return crc


def packet(start_deg, end_deg, distances=None, timestamp=0, speed=2160):
    distances = [2000] * 12 if distances is None else distances
    if len(distances) != 12:
        raise ValueError("LD14P frame must contain twelve points")
    data = struct.pack("<BBHH", 0x54, 0x2C, speed, round(start_deg * 100) % 36000)
    data += b"".join(struct.pack("<HB", distance, 200) for distance in distances)
    data += struct.pack("<HH", round(end_deg * 100) % 36000, timestamp % 30000)
    return data + bytes((crc8(data),))


def revolution(index=0):
    # 60 packets × 12 samples = 720 points/revolution; exactly wraps at 360deg.
    return [packet(start, start + 5.5, timestamp=(index * 167 + number * 3))
            for number, start in enumerate(range(0, 360, 6))]


def decode(data):
    if len(data) != 47 or data[:2] != b"\x54\x2c" or crc8(data[:-1]) != data[-1]:
        raise ValueError("Invalid LD14P packet")
    speed, start = struct.unpack_from("<HH", data, 2)
    end, stamp = struct.unpack_from("<HH", data, 42)
    return dict(speed=speed, start=start / 100, end=end / 100, timestamp=stamp,
                points=[struct.unpack_from("<HB", data, 6 + i * 3) for i in range(12)])
