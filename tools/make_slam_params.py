#!/usr/bin/env python3
"""Robot basina slam_toolbox parametre dosyasi uretir (bocek olcegi: 3 m LiDAR, 0.1 m adim).
Kullanim: make_slam_params.py biyobot_1 /tmp/biyobot   -> /tmp/biyobot/biyobot_1_slam.yaml
Harita: /{ns}/map, frame {ns}/map
"""
import os
import sys

ns, out = sys.argv[1], sys.argv[2]
params = f"""/**/slam_toolbox:
  ros__parameters:
    use_sim_time: true
    solver_plugin: solver_plugins::CeresSolver
    ceres_linear_solver: SPARSE_NORMAL_CHOLESKY
    ceres_preconditioner: SCHUR_JACOBI
    ceres_trust_strategy: LEVENBERG_MARQUARDT
    ceres_dogleg_type: TRADITIONAL_DOGLEG
    ceres_loss_function: None
    odom_frame: {ns}/odom
    map_frame: {ns}/map
    base_frame: {ns}/base_link
    scan_topic: /{ns}/scan
    use_map_saver: false
    mode: mapping
    debug_logging: false
    throttle_scans: 1
    transform_publish_period: 0.05
    map_update_interval: 2.0
    resolution: 0.05
    min_laser_range: 0.02
    max_laser_range: 3.0
    minimum_time_interval: 0.3
    transform_timeout: 0.5
    tf_buffer_duration: 30.
    stack_size_to_use: 40000000
    enable_interactive_mode: false
    use_scan_matching: true
    use_scan_barycenter: true
    minimum_travel_distance: 0.1
    minimum_travel_heading: 0.2
    scan_buffer_size: 15
    scan_buffer_maximum_scan_distance: 3.0
    link_match_minimum_response_fine: 0.1
    link_scan_maximum_distance: 1.0
    loop_search_maximum_distance: 2.0
    do_loop_closing: true
    loop_match_minimum_chain_size: 6
    loop_match_maximum_variance_coarse: 3.0
    loop_match_minimum_response_coarse: 0.35
    loop_match_minimum_response_fine: 0.45
    correlation_search_space_dimension: 0.3
    correlation_search_space_resolution: 0.01
    correlation_search_space_smear_deviation: 0.05
    loop_search_space_dimension: 4.0
    loop_search_space_resolution: 0.05
    loop_search_space_smear_deviation: 0.03
    distance_variance_penalty: 0.5
    angle_variance_penalty: 1.0
    fine_search_angle_offset: 0.00349
    coarse_search_angle_offset: 0.349
    coarse_angle_resolution: 0.0349
    minimum_angle_penalty: 0.9
    minimum_distance_penalty: 0.5
    use_response_expansion: true
    min_pass_through: 2
    occupancy_threshold: 0.1
"""
# SLAM_PROFILE=v2: kalibre odometriye daha cok guven, dar aci aramasi, siki dongu kapama
# (tekrar eden labirent koridorlarinda yanlis eslesme / 90 derecelik yon sicramasi onlemi)
V2 = {
    'coarse_search_angle_offset': '0.175',
    'angle_variance_penalty': '2.0',
    'distance_variance_penalty': '1.0',
    'loop_match_minimum_chain_size': '10',
    'loop_match_minimum_response_coarse': '0.5',
    'loop_match_minimum_response_fine': '0.6',
    'loop_search_maximum_distance': '1.5',
}
if os.environ.get('SLAM_PROFILE', 'v2') == 'v2':
    lines = []
    for line in params.splitlines():
        key = line.strip().split(':')[0]
        if key in V2:
            line = f'    {key}: {V2[key]}'
        lines.append(line)
    params = '\n'.join(lines) + '\n'
os.makedirs(out, exist_ok=True)
p = os.path.join(out, f'{ns}_slam.yaml')
open(p, 'w').write(params)
print(p)
