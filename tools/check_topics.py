#!/usr/bin/env python3
"""Tum boceklerin /scan ve /odom (istenirse /map) akisini tek node ile dogrular.
Kullanim: check_topics.py N [zaman_asimi_sn=40] [map]
Cikis kodu 0 = hepsi akiyor. Eksik /map olan robotlarin adlari stdout'ta 'MAP_EKSIK: biyobot_3 ...' satirinda.
"""
import sys
import time

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def main():
    n = int(sys.argv[1])
    limit = float(sys.argv[2]) if len(sys.argv) > 2 else 40.0
    want_map = len(sys.argv) > 3 and sys.argv[3] == 'map'
    rclpy.init()
    node = Node('check_topics')
    seen = set()
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    kinds = ['scan', 'odom'] + (['map'] if want_map else [])
    for i in range(1, n + 1):
        ns = f'biyobot_{i}'
        node.create_subscription(LaserScan, f'/{ns}/scan', lambda m, k=f'{ns}/scan': seen.add(k),
                                 qos_profile_sensor_data)
        node.create_subscription(Odometry, f'/{ns}/odom', lambda m, k=f'{ns}/odom': seen.add(k), 10)
        if want_map:
            node.create_subscription(OccupancyGrid, f'/{ns}/map', lambda m, k=f'{ns}/map': seen.add(k), latched)
    need = {f'biyobot_{i}/{t}' for i in range(1, n + 1) for t in kinds}
    t0 = time.time()
    while time.time() - t0 < limit and not need <= seen:
        rclpy.spin_once(node, timeout_sec=0.2)
    missing = sorted(need - seen)
    if missing:
        print('  [X] gelmeyen: ' + ' '.join(missing))
        maps = [m.split('/')[0] for m in missing if m.endswith('/map')]
        if maps:
            print('MAP_EKSIK: ' + ' '.join(maps))
    else:
        print(f'  [OK] {n} bocegin {"+".join(kinds)} akisi geliyor ({time.time() - t0:.1f} sn)')
    rclpy.try_shutdown()
    sys.exit(1 if missing else 0)


if __name__ == '__main__':
    main()
