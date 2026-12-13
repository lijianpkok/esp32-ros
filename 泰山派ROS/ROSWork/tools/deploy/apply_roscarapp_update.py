#!/usr/bin/env python3
"""Install this bounded source overlay with backups; never starts ROS nodes."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
from datetime import datetime


def main():
    if sys.platform != 'linux':
        raise SystemExit('Run on the Taishan Pi as robot, not on Windows.')
    if not Path('/opt/ros/noetic/setup.bash').is_file():
        raise SystemExit('ROS Noetic is required.')
    source = Path(__file__).resolve().parent
    payload = source/'payload'
    target = Path('/userdata/ROSWork').resolve(strict=True)
    manifest = json.loads((source/'payload-sha256.json').read_text())
    for name, expected in manifest.items():
        if Path(name).is_absolute() or '..' in Path(name).parts:
            raise SystemExit('Unsafe payload path')
        path = payload/name
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise SystemExit('Payload checksum failed: '+name)
    # Only query the graph. Never open ESP32 sockets or launch a node here.
    result = subprocess.run(['/bin/bash', '-c', 'source /opt/ros/noetic/setup.bash && timeout 5s rosnode list'],
                            capture_output=True, text=True)
    forbidden = {'/esp32_drive', '/lidar_bridge', '/navigation_safety', '/navigation_supervisor',
                 '/slam_gmapping', '/map_server', '/amcl', '/move_base', '/manager_node'}
    active = forbidden.intersection(result.stdout.splitlines())
    if active:
        raise SystemExit('Stop these nodes before applying: '+', '.join(sorted(active)))
    if result.returncode not in (0, 1):
        raise SystemExit('ROS graph query could not complete; check the master before updating.\n'+result.stderr)
    maps = target/'maps'
    if maps.is_symlink() or target not in maps.resolve().parents:
        raise SystemExit('Refusing symlink/escaped maps directory')
    backup = target/'outputs/backups'/('roscarapp-'+datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
    backup.mkdir(parents=True)
    changed, created = [], []
    # Back up every destination before the first source mutation.
    for name in manifest:
        dst = target/name
        if dst.is_symlink() or target not in dst.resolve().parents:
            raise SystemExit('Refusing destination symlink/escape: '+name)
        if dst.exists():
            if not dst.is_file(): raise SystemExit('Destination is not a file: '+name)
            old = backup/name; old.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(dst, old); changed.append(name)
        else:
            created.append(name)
    (backup/'manifest.json').write_text(json.dumps(dict(replaced=changed, created=created),indent=2)+'\n')
    for name in manifest:
        dst = target/name; dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(payload/name, dst)
        if dst.suffix == '.sh' or '/scripts/' in '/'+name: dst.chmod(dst.stat().st_mode | 0o111)
    maps.mkdir(exist_ok=True)
    map_names = ['stage6-real-driven-map.yaml','stage6-real-driven-map.pgm']
    if not any((maps/name).exists() for name in map_names):
        for name in map_names:
            shutil.copy2(target/'ros_ws/src/robot_navigation/maps/accepted_real_site'/name, maps/name)
        created += ['maps/'+name for name in map_names]
    else:
        print('Existing map files preserved; check that the yaml/pgm pair is complete.')
    (backup/'manifest.json').write_text(json.dumps(dict(replaced=changed, created=created),indent=2)+'\n')
    for name, expected in manifest.items():
        assert hashlib.sha256((target/name).read_bytes()).hexdigest() == expected, name
    print('PASS source overlay checksum; backup:', backup)
    print('No ROS nodes started and no firmware written.')
    print('Next: sudo apt install ros-noetic-rosbridge-server')
    print('Then: bash /userdata/ROSWork/tools/deploy/verify_roscarapp_on_tspi.sh')


if __name__ == '__main__': main()
