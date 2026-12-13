"""Validate real roslaunch --dump-params output; does not start ROS nodes."""
from pathlib import Path
import sys
import yaml

out = Path(sys.argv[1])
base = yaml.safe_load((out/'app-base-params.yaml').read_text())
mapping = yaml.safe_load((out/'mapping-core-params.yaml').read_text())
nav = yaml.safe_load((out/'nav-core-params.yaml').read_text())
assert base['/esp32_drive/manual_only'] is False
assert base['/manager_node/map_directory'] == '/userdata/ROSWork/maps'
for key, value in [('teleop_max_forward', .20), ('teleop_max_reverse', .05), ('teleop_max_angular', 1.0),
                   ('max_forward', .20), ('max_reverse', .05), ('max_angular', 1.0)]:
    assert base['/navigation_safety/'+key] == value
assert mapping['/slam_gmapping/map_update_interval'] == 2.0
assert not any(key.startswith('/esp32_drive/') or key.startswith('/navigation_safety/') for key in mapping)
assert not any(key.startswith('/esp32_drive/') or key.startswith('/navigation_safety/') for key in nav)
assert nav['/move_base/base_local_planner'] == 'dwa_local_planner/DWAPlannerROS'
for key, value in {'max_vel_x': .20, 'max_vel_trans': .20, 'max_vel_theta': 1.0,
                   'min_vel_x': 0.0, 'min_vel_theta': .13, 'acc_lim_x': .2,
                   'acc_lim_theta': 1.5, 'vth_samples': 20,
                   'oscillation_reset_dist': .05, 'oscillation_reset_angle': .05}.items():
    assert nav['/move_base/DWAPlannerROS/'+key] == value
for unused in ('vtheta_samples', 'penalize_negative_x'):
    assert '/move_base/DWAPlannerROS/'+unused not in nav
assert nav['/amcl/base_frame_id'] == 'base_footprint'
print('PASS app split, teleop limits, map path, planner selection and reviewed A+B parameters')
