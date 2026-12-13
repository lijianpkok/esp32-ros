#!/usr/bin/env python3
"""Pure parser and SI conversion helpers for the stage 5I-5 BMI270 stream."""

import struct
import zlib

MAGIC = b"IMU1"
FRAME_SIZE = 36
HEADER = b"STAGE5I5_BMI270_V1 frame=36 rate_hz=100 accel=4g gyro=2000dps\n"
FRAME = struct.Struct("<4sIQ6hB3xI")
GRAVITY = 9.80665
ACCEL_LSB_PER_G = 8192.0
GYRO_DPS_PER_LSB = 2000.0 / 32768.0


class Parser:
    def __init__(self):
        self.buffer = bytearray()
        self.bad_crc = 0
        self.discarded = 0

    def feed(self, data):
        self.buffer.extend(data)
        output = []
        while True:
            start = self.buffer.find(MAGIC)
            if start < 0:
                keep = min(len(self.buffer), len(MAGIC) - 1)
                self.discarded += len(self.buffer) - keep
                del self.buffer[:len(self.buffer) - keep]
                break
            if start:
                self.discarded += start
                del self.buffer[:start]
            if len(self.buffer) < FRAME_SIZE:
                break
            candidate = bytes(self.buffer[:FRAME_SIZE])
            values = FRAME.unpack(candidate)
            expected = zlib.crc32(candidate[:32]) & 0xffffffff
            if values[-1] != expected:
                self.bad_crc += 1
                self.discarded += 1
                del self.buffer[0]
                continue
            del self.buffer[:FRAME_SIZE]
            output.append({
                "sequence": values[1],
                "timestamp_us": values[2],
                "accel_raw": values[3:6],
                "gyro_raw": values[6:9],
                "status": values[9],
            })
        return output


def to_si(record):
    accel = tuple(value * GRAVITY / ACCEL_LSB_PER_G for value in record["accel_raw"])
    gyro = tuple(value * GYRO_DPS_PER_LSB * 3.141592653589793 / 180.0
                 for value in record["gyro_raw"])
    return accel, gyro


def read_header(connection):
    data = bytearray()
    while b"\n" not in data:
        chunk = connection.recv(256)
        if not chunk:
            raise EOFError("ESP32 closed before the BMI270 protocol header")
        data.extend(chunk)
        if len(data) > 512:
            raise ValueError("BMI270 protocol header is too long")
    line, remaining = bytes(data).split(b"\n", 1)
    if line + b"\n" != HEADER:
        raise ValueError("unexpected BMI270 protocol header: {!r}".format(line))
    return remaining
