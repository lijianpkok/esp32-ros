"""Check resolved launch parameters; this never starts hardware nodes."""
from pathlib import Path
import sys
import yaml

root = Path(sys.argv[1])
navigation = yaml.safe_load((root/'navigation-params.yaml').read_text())
mapping = yaml.safe_load((root/'mapping-params.yaml').read_text())
ekf = yaml.safe_load((root/'ekf-params.yaml').read_text())
assert navigation['/move_base/base_local_planner'] == 'dwa_local_planner/DWAPlannerROS'
# Effective A+B values must match the reviewed Nov30 trial, including launch
# overrides. Keep the safety/geometry/TF checks below independent of tuning.
for name, expected in {
    'max_vel_x': .20, 'max_vel_trans': .20, 'min_vel_x': 0.0,
    'max_vel_theta': 1.0, 'min_vel_theta': .13,
    'acc_lim_x': .2, 'acc_lim_theta': 1.5, 'twirling_scale': 1.0,
    'vth_samples': 20, 'oscillation_reset_dist': .05, 'oscillation_reset_angle': .05,
    'xy_goal_tolerance': .15, 'yaw_goal_tolerance': .35,
    'latch_xy_goal_tolerance': True,
}.items():
    key = '/move_base/DWAPlannerROS/' + name
    assert navigation[key] == expected, (key, navigation[key], expected)
for costmap in ('global_costmap', 'local_costmap'):
    key = '/move_base/' + costmap + '/inflation_layer/inflation_radius'
    assert navigation[key] == .15, (key, navigation[key])
assert navigation['/esp32_drive/command_timeout'] == .25
assert navigation['/esp32_drive/right_counts_per_revolution'] == 1476
assert mapping['/esp32_drive/manual_only'] is True
assert ekf['/esp32_drive/odom_topic'] == '/wheel/odom'
assert ekf['/esp32_drive/publish_odom_tf'] is False
assert navigation['/esp32_drive/odom_topic'] == '/odom'
assert navigation['/esp32_drive/publish_odom_tf'] is True
print('PASS launch parameters, real limits and TF ownership')

connection = yaml.safe_load((root/'connection-params.yaml').read_text())
for node in ('esp32_drive', 'lidar_bridge', 'bmi270_tcp'):
    assert connection['/'+node+'/host'] == '192.0.2.20'
assert connection['/esp32_drive/control_port'] == 18086
assert connection['/lidar_bridge/lidar_port'] == 18082
assert connection['/bmi270_tcp/imu_port'] == 18084
print('PASS connection config propagation and host override')
