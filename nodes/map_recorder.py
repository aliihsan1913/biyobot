"""/{ns}/map mesajlarini zaman damgasiyla diske yazar (offline render + kapsama-zaman grafigi icin).
Kullanim: python3 map_recorder.py cikti_klasoru biyobot_1 [biyobot_2 ...]
Her mesaj: <klasor>/<ns>_<simzaman>.npz  (data int8 HxW, resolution, origin x/y/yaw)
"""
import math
import os
import sys

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class MapRecorder(Node):
    def __init__(self, out, robots):
        super().__init__('map_recorder')
        self.out = out
        os.makedirs(out, exist_ok=True)
        qos = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        for ns in robots:
            self.create_subscription(OccupancyGrid, f'/{ns}/map', lambda m, ns=ns: self.on_map(ns, m), qos)

    def on_map(self, ns, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        o = m.info.origin
        yaw = math.atan2(2 * (o.orientation.w * o.orientation.z), 1 - 2 * o.orientation.z ** 2)
        data = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
        np.savez_compressed(os.path.join(self.out, f'{ns}_{t:09.2f}.npz'), data=data,
                            resolution=m.info.resolution, ox=o.position.x, oy=o.position.y, oyaw=yaw,
                            t=t, frame=m.header.frame_id)


def main():
    rclpy.init()
    node = MapRecorder(sys.argv[1], sys.argv[2:] or ['biyobot_1'])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
