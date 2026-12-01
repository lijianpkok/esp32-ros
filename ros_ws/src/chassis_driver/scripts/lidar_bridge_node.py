#!/usr/bin/env python3
"""Run the real stage-tested TCP/PTY bridge with the pinned LD14P driver."""
import os
from pathlib import Path
import signal
import subprocess
import time
import rospy
from chassis_driver.lidar_bridge import NetworkPty


def main():
    rospy.init_node('lidar_bridge')
    host = rospy.get_param('~host', '192.168.50.1')
    port = int(rospy.get_param('~port', rospy.get_param('~lidar_port', 8082)))
    output = Path(rospy.get_param('~data_directory', '/tmp/roswork/lidar'))
    output.mkdir(parents=True, exist_ok=True)
    while not rospy.is_shutdown():
        bridge = driver = None
        try:
            bridge = NetworkPty(host, output, port).start()
            driver = subprocess.Popen([
                'roslaunch', 'ldlidar', 'ld14p.launch', 'port_name:=' + bridge.path,
                'frame_id:=' + rospy.get_param('~frame_id', 'laser_link'),
                'topic_name:=' + rospy.get_param('~topic', 'scan')], start_new_session=True)
            while not rospy.is_shutdown():
                if bridge.error:
                    raise RuntimeError(str(bridge.error))
                if driver.poll() is not None:
                    raise RuntimeError('LD14P driver exited')
                if bridge.parser.unhealthy():
                    raise RuntimeError('LD14P stream parser unhealthy')
                time.sleep(0.05)
        except (OSError, RuntimeError, ValueError) as error:
            rospy.logwarn('Lidar connection: %s', error)
        finally:
            if driver is not None and driver.poll() is None:
                try:
                    os.killpg(driver.pid, signal.SIGINT)
                    driver.wait(timeout=5)
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    driver.kill()
                    driver.wait()
            if bridge is not None:
                bridge.close()
        if not rospy.is_shutdown():
            time.sleep(1)


if __name__ == '__main__':
    main()
