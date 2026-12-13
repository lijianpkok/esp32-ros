"""Device-clock odometry for v9; reject resets and stale capture timestamps."""
import json
import math


class FirmwareOdometry:
    def __init__(self):
        self.last_seq = self.last_us = self.offset = None
        self.last_receive = None
        self.last_stamp = None

    def parse(self, line, ros_now, received_monotonic):
        if not line.startswith(b'ODOM '):
            return None
        message = json.loads(line[5:])
        if message.get('v') != 1:
            raise ValueError('unsupported timed odometry schema')
        seq, tick, pos = message['seq'], message['t_us'], message['pos']
        if any(type(x) is not int or x <= 0 for x in (seq, tick)) or \
           not isinstance(pos, list) or len(pos) != 2 or any(type(x) is not int for x in pos):
            raise ValueError('invalid device odometry sample')
        if not all(math.isfinite(x) for x in (ros_now, received_monotonic)):
            raise ValueError('invalid host time')
        if self.last_seq is not None:
            if seq == self.last_seq and tick == self.last_us:
                return None  # two network reports can see the same control tick
            if seq <= self.last_seq or tick <= self.last_us:
                raise ValueError('device odometry clock/sequence reset')
            if tick-self.last_us > 800000:
                raise ValueError('device odometry sample gap')
            if received_monotonic-self.last_receive > .8:
                raise ValueError('device odometry receive gap')
        seconds=tick/1e6
        candidate=ros_now-seconds
        if self.offset is None or candidate < self.offset:
            self.offset=candidate
        # The least delayed observation removes initial Wi-Fi latency. Device
        # intervals still own velocity; this offset only maps ROS/TF stamps.
        stamp=self.offset+seconds
        if ros_now-stamp > .8:
            raise ValueError('device/ROS clock mapping became invalid')
        if self.last_stamp is not None and stamp <= self.last_stamp:
            stamp=self.last_stamp+1e-6
        self.last_stamp=stamp
        self.last_seq,self.last_us,self.last_receive=seq,tick,received_monotonic
        return pos[0],pos[1],seconds,stamp

    def expect(self, now):
        if self.last_receive is None:
            self.last_receive=now

    def check_stale(self, now):
        if self.last_receive is not None and now-self.last_receive > .8:
            raise ValueError('timed odometry stopped while TCP remained connected')
