#!/usr/bin/env python3
"""Install verified geometry/measurement overlay while ROS control is stopped."""
from datetime import datetime
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

ALLOWED = {
    'ros_ws/src/chassis_bringup/config/robots/my_car_v1.yaml',
    'docs/hardware/calibration.json', 'docs/WHEEL_DIAMETER_443.md',
    'tools/calibration/straight_distance_capture.py',
    'tests/test_straight_distance_capture.py', 'tests/ros/test_wheel_track_config.py',
}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def apply(source, target):
    source = source.resolve(strict=True)
    target = target.resolve(strict=True)
    manifest = json.loads((source/'payload-sha256.json').read_text(encoding='utf-8'))
    if set(manifest) != ALLOWED:
        raise RuntimeError('Unexpected overlay contents')
    replacements = []
    for name, entry in manifest.items():
        src, dst = source/'payload'/name, target/name
        if src.is_symlink() or source not in src.resolve().parents or digest(src) != entry['after']:
            raise RuntimeError('Bad payload: '+name)
        if dst.is_symlink() or target not in dst.resolve().parents:
            raise RuntimeError('Unsafe destination: '+name)
        if dst.exists():
            actual = digest(dst)
            if actual == entry['after']:
                continue
            normalized = hashlib.sha256(dst.read_text(encoding='utf-8').encode('utf-8')).hexdigest()
            if actual not in entry['before'] and normalized not in entry['before_normalized']:
                raise RuntimeError('Deployed file differs; review before overwrite: '+name)
        elif entry.get('required_existing'):
            raise RuntimeError('Required baseline file missing: '+name)
        replacements.append((name, src, dst))
    if not replacements:
        print('Already applied. Confirm running parameters after restart separately.')
        return
    result = subprocess.run(
        ['/bin/bash', '-c', 'source /opt/ros/noetic/setup.bash && timeout 5s rosnode list'],
        capture_output=True, text=True)
    if result.returncode not in (0, 1):
        raise RuntimeError('Cannot inspect ROS graph: '+result.stderr)
    if result.returncode == 1 and 'Unable to communicate with master!' not in result.stderr:
        raise RuntimeError('Unexpected ROS graph inspection failure: '+result.stderr)
    forbidden = {'/esp32_drive', '/navigation_safety', '/navigation_supervisor', '/slam_gmapping',
                 '/move_base', '/amcl', '/map_server', '/manager_node', '/ld14p', '/lidar_bridge',
                 '/robot_state_publisher', '/joint_state_publisher'}
    active = forbidden.intersection(result.stdout.splitlines())
    if active:
        raise RuntimeError('Stop app_base and map/nav nodes first: '+str(sorted(active)))
    backup = target/'outputs/backups'/('wheel-diameter-443-'+datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
    backup.mkdir(parents=True)
    saved = dict(replaced=[], created=[])
    for name, _, dst in replacements:
        if dst.exists():
            old = backup/name
            old.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(dst, old)
            saved['replaced'].append(name)
        else:
            saved['created'].append(name)
    (backup/'manifest.json').write_text(json.dumps(saved, indent=2)+'\n', encoding='utf-8')
    for name, src, dst in replacements:
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        if digest(dst) != manifest[name]['after']:
            raise RuntimeError('Post-copy verification failed: '+name)
    print('PASS source wheel_diameter=0.0443m; wheel_track=0.103m, CPR=1476/1473. Backup:', backup)
    print('Runtime restart/check and ground validation still pending. No control commands sent.')
    print('Next: bash /userdata/ROSWork/tools/deploy/verify_roscarapp_on_tspi.sh')
    print('Capture-tool tests: python3 -B -m unittest discover -s /userdata/ROSWork/tests -p test_straight_distance_capture.py')


if __name__ == '__main__':
    if sys.platform != 'linux':
        raise SystemExit('Run on Taishan Pi as robot.')
    apply(Path(__file__).resolve().parent, Path('/userdata/ROSWork'))
