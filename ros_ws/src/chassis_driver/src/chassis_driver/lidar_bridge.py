#!/usr/bin/env python3
"""Real ESP32 radar TCP -> native PTY -> vendor ROS driver -> /scan acceptance."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import pty
import select
import signal
import socket
import statistics
import subprocess
import threading
import time
import tty

import rospy
from sensor_msgs.msg import LaserScan

from .lidar_parser import Parser

HEADER = b'STAGE5L_LD14P_RX46_V1 230400 8N1\n'


def read_header(connection):
    data = bytearray()
    deadline = time.monotonic() + 5
    while len(data) <= 96:
        connection.settimeout(max(0.01, deadline - time.monotonic()))
        byte = connection.recv(1)
        if not byte:
            raise ConnectionError('ESP32 closed during protocol header')
        data.extend(byte)
        if byte == b'\n':
            if data != HEADER:
                raise ValueError('Wrong ESP32 firmware protocol header')
            return
    raise ValueError('Oversized ESP32 protocol header')


class NetworkPty:
    def __init__(self, host, evidence, port=8082):
        self.master, self.slave = pty.openpty()
        tty.setraw(self.slave)
        self.path = os.ttyname(self.slave)
        self.connection = socket.create_connection((host, port), timeout=5)
        self.local_ip = self.connection.getsockname()[0]
        read_header(self.connection)
        self.connection.setblocking(False)
        self.parser = Parser()
        self.bytes = 0
        self.last_receive = None
        self.last_valid_frame = None
        self.max_receive_gap_s = 0.0
        self.max_valid_frame_gap_s = 0.0
        self.max_receive_gap_offset = None
        self.max_processing_s = 0.0
        self.error = None
        # roslaunch/imports on the Taishan Pi can take more than two seconds.
        # Allow only this bounded startup grace; retain the normal 2s stall guard.
        self.consumer_startup_deadline = time.monotonic() + 15.0
        self.stop = threading.Event()
        self.raw_path = Path(evidence) / 'stage5l-ros-uart.bin'
        self.thread = threading.Thread(target=self.run, name='real-radar-network-pty', daemon=True)

    def start(self):
        self.thread.start()
        return self

    def write_all(self, data):
        view = memoryview(data)
        deadline = max(time.monotonic() + 2, self.consumer_startup_deadline)
        while view:
            if time.monotonic() >= deadline:
                raise TimeoutError('PTY consumer stopped reading')
            if not select.select([], [self.master], [], 0.1)[1]:
                continue
            try:
                count = os.write(self.master, view)
            except BlockingIOError:
                continue
            if count <= 0:
                raise EOFError('PTY closed')
            view = view[count:]

    def run(self):
        try:
            with self.raw_path.open('wb') as raw:
                while not self.stop.is_set():
                    if not select.select([self.connection], [], [], 0.2)[0]:
                        continue
                    data = self.connection.recv(4096)
                    if not data:
                        raise ConnectionError('ESP32 radar stream disconnected')
                    now = time.monotonic()
                    if self.last_receive is not None:
                        gap = now - self.last_receive
                        if gap > self.max_receive_gap_s:
                            self.max_receive_gap_s = gap
                            self.max_receive_gap_offset = self.bytes
                    self.last_receive = now
                    raw.write(data)
                    self.bytes += len(data)
                    frames = self.parser.feed(data)
                    if frames:
                        if self.last_valid_frame is not None:
                            self.max_valid_frame_gap_s = max(self.max_valid_frame_gap_s, now - self.last_valid_frame)
                        self.last_valid_frame = now
                    self.write_all(data)
                    self.max_processing_s = max(self.max_processing_s, time.monotonic() - now)
        except BaseException as error:
            self.error = error
            self.stop.set()

    def close(self):
        self.stop.set()
        if self.thread.is_alive():
            self.thread.join(timeout=3)
        self.connection.close()
        os.close(self.master)
        os.close(self.slave)
        if self.thread.is_alive():
            raise RuntimeError('Network/PTy worker did not stop')

