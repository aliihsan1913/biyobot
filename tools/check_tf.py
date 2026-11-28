#!/usr/bin/env python3
"""Her bocek icin TF zincirini dogrular: {ns}/odom -> {ns}/base_link (diff_drive) ve
{ns}/base_link -> {ns}/lidar_link (robot_state_publisher, statik). SLAM bunlar olmadan tarama isleyemez.
Kullanim: check_tf.py N [zaman_asimi_sn=40]
Eksikler: 'TF_EKSIK_RSP: biyobot_3 ...' (statik kisim) ve 'TF_EKSIK_ODOM: ...' (diff_drive) satirlari.
"""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
import os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'nodes'))
from tf_multi import MultiTF  # noqa: E402


def main():
    n = int(sys.argv[1])
    limit = float(sys.argv[2]) if len(sys.argv) > 2 else 40.0
    rclpy.init()
    node = Node('check_tf', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
    robots = [f'biyobot_{i}' for i in range(1, n + 1)]
    mtf = MultiTF(node, robots)          # bocek basina /biyobot_N/tf
    buf = mtf.buffer
    ok_rsp, ok_odom = set(), set()
    t0 = time.time()
    while time.time() - t0 < limit and (len(ok_rsp) < n or len(ok_odom) < n):
        rclpy.spin_once(node, timeout_sec=0.2)
        for ns in robots:
            if ns not in ok_rsp and buf.can_transform(f'{ns}/base_link', f'{ns}/lidar_link', Time()):
                ok_rsp.add(ns)
            if ns not in ok_odom and buf.can_transform(f'{ns}/odom', f'{ns}/base_link', Time()):
                ok_odom.add(ns)
    miss_rsp = [r for r in robots if r not in ok_rsp]
    miss_odom = [r for r in robots if r not in ok_odom]
    if miss_rsp:
        print('TF_EKSIK_RSP: ' + ' '.join(miss_rsp))
    if miss_odom:
        print('TF_EKSIK_ODOM: ' + ' '.join(miss_odom))
    if not miss_rsp and not miss_odom:
        print(f'  [OK] {n} bocegin TF zinciri tam ({time.time() - t0:.1f} sn)')
    rclpy.try_shutdown()
    sys.exit(1 if (miss_rsp or miss_odom) else 0)


if __name__ == '__main__':
    main()
