#!/usr/bin/env python3
"""Verified, backed-up measured-track overlay. Never starts ROS or sends motion."""
from datetime import datetime
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys


def main():
    if sys.platform!='linux':raise SystemExit('Run on Taishan Pi as robot.')
    source=Path(__file__).resolve().parent
    target=Path('/userdata/ROSWork').resolve(strict=True)
    manifest=json.loads((source/'payload-sha256.json').read_text())
    allowed={'ros_ws/src/chassis_bringup/config/robots/my_car_v1.yaml',
             'docs/hardware/calibration.json','tests/ros/test_wheel_track_config.py','docs/WHEEL_TRACK_103.md'}
    if set(manifest)!=allowed:raise SystemExit('Unexpected overlay contents')
    replacements=[]
    for name,entry in manifest.items():
        path=source/'payload'/name;dst=target/name
        if hashlib.sha256(path.read_bytes()).hexdigest()!=entry['after']:raise SystemExit('Bad payload: '+name)
        if dst.is_symlink() or target not in dst.resolve().parents:raise SystemExit('Unsafe destination')
        if dst.exists():
            digest=hashlib.sha256(dst.read_bytes()).hexdigest()
            if digest==entry['after']:continue
            if entry.get('before'):
                normalized=hashlib.sha256(dst.read_text(encoding='utf-8').encode('utf-8')).hexdigest()
                if digest!=entry['before'] and normalized!=entry['before_normalized']:
                    raise SystemExit('Deployed file differs; review before overwrite: '+name)
        replacements.append((name,path,dst))
    if not replacements:print('Already applied; restart required only if running params remain old.');return
    result=subprocess.run(['/bin/bash','-c','source /opt/ros/noetic/setup.bash && timeout 5s rosnode list'],capture_output=True,text=True)
    if result.returncode not in (0,1):raise SystemExit('Cannot inspect ROS graph: '+result.stderr)
    forbidden={'/esp32_drive','/navigation_safety','/navigation_supervisor','/slam_gmapping','/move_base','/amcl','/map_server','/manager_node'}
    active=forbidden.intersection(result.stdout.splitlines())
    if active:raise SystemExit('Stop app_base/map/nav first: '+str(sorted(active)))
    backup=target/'outputs/backups'/('wheel-track-103-'+datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
    backup.mkdir(parents=True)
    created=[]
    for name,_,dst in replacements:
        if dst.exists():
            old=backup/name;old.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(dst,old)
        else:created.append(name)
    (backup/'manifest.json').write_text(json.dumps(dict(replaced=[n for n,_,_ in replacements if n not in created],created=created),indent=2)+'\n')
    for name,path,dst in replacements:
        dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(path,dst)
        assert hashlib.sha256(dst.read_bytes()).hexdigest()==manifest[name]['after']
    print('PASS measured wheel_track source update to 0.103 m; backup:',backup)
    print('No firmware, wheel diameter, CPR, safety limits, maps, EKF or AMCL noise parameters changed.')
    print('No hardware nodes started. Ground calibration/independent loop validation still pending.')
    print('Next: bash /userdata/ROSWork/tools/deploy/verify_roscarapp_on_tspi.sh')


if __name__=='__main__':main()
