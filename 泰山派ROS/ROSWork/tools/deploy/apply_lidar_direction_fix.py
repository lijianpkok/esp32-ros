#!/usr/bin/env python3
"""Apply paired safety/TF correction after backup; no ROS node or motor start."""
from datetime import datetime
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys


def main():
    if sys.platform!='linux': raise SystemExit('Run on the Taishan Pi as robot.')
    source=Path(__file__).resolve().parent
    target=Path('/userdata/ROSWork').resolve(strict=True)
    manifest=json.loads((source/'payload-sha256.json').read_text())
    changes=[]
    for name, expected in manifest.items():
        relative=Path(name)
        if relative.is_absolute() or '..' in relative.parts: raise SystemExit('Invalid path')
        p=source/'payload'/relative
        if hashlib.sha256(p.read_bytes()).hexdigest()!=expected['after']:
            raise SystemExit('Bad payload: '+name)
        dst=target/relative
        if dst.is_symlink() or target not in dst.resolve().parents: raise SystemExit('Unsafe destination: '+name)
        if dst.exists():
            actual=hashlib.sha256(dst.read_bytes()).hexdigest()
            if actual==expected['after']: continue
            if expected.get('before') and actual!=expected['before']:
                normalized=hashlib.sha256(dst.read_text(encoding='utf-8').encode('utf-8')).hexdigest()
                if normalized!=expected.get('before_normalized'):
                    raise SystemExit('Unexpected deployed file; review before overwriting: '+name)
        changes.append((name,p,dst))
    if not changes:
        print('Already applied; no source files changed.'); return
    result=subprocess.run(['/bin/bash','-c','source /opt/ros/noetic/setup.bash && timeout 5s rosnode list'],capture_output=True,text=True)
    if result.returncode not in (0,1): raise SystemExit('Cannot verify ROS graph: '+result.stderr)
    active=set(result.stdout.splitlines()) & {'/esp32_drive','/navigation_safety','/robot_state_publisher',
        '/lidar_bridge','/ld14p','/slam_gmapping','/amcl','/map_server','/move_base','/navigation_supervisor'}
    if active: raise SystemExit('Stop app_base and map/nav nodes first: '+str(sorted(active)))
    backup=target/'outputs/backups'/('lidar-direction-fix1-'+datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
    backup.mkdir(parents=True)
    created=[]
    for name,_,dst in changes:
        if dst.exists():
            old=backup/name;old.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(dst,old)
        else: created.append(name)
    (backup/'manifest.json').write_text(json.dumps(dict(changed=[x[0] for x in changes],created=created),indent=2)+'\n')
    for name,p,dst in changes:
        dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dst)
        assert hashlib.sha256(dst.read_bytes()).hexdigest()==manifest[name]['after']
    print('PASS paired lidar safety/TF source update; backup:',backup)
    print('No firmware, maps, speed limits or stop distances changed. No hardware nodes started.')
    print('Next: bash /userdata/ROSWork/tools/deploy/verify_roscarapp_on_tspi.sh')
    print('Then restart app_base with joystick disabled; static TF yaw must be zero.')
    print('Preserve old maps; do not load them for navigation under the changed scan transform.')


if __name__=='__main__': main()
