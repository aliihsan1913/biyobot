"""MESH HABERLESME SIMULASYONU (radyo agi). Gercek konumlari OKUR, bocek-bocek radyo baglantilarini ve her bocegin
girisdeki gecide (merkez) cok-sicramali yolunu hesaplar (tools/mesh.py). 2 Hz'de yayinlar:
  /mesh/state  (std_msgs/String, JSON: {ns: {bagli, hop, p, gecikme}})
Merkez bu bilgiyi YALNIZCA ag emulatoru olarak kullanir: bagli olmayan bocegin verisi bocekte bekler
(sakla-ilet), baglaninca p olasilikla teslim edilir. Merkezin tahmincisi gercek konumu buradan gormez.
Kullanim: python3 mesh_sim_node.py biyobot_1 [...]   (UWB_WORLD=bigcave ile duvar haritasi)
"""
import json
import os
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tools'))
import mesh  # noqa: E402


class MeshSimNode(Node):
    def __init__(self, robots):
        super().__init__('mesh_sim', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.sim = mesh.MeshSim(arena=os.environ.get('UWB_WORLD', 'arena'))
        self.gt = {}
        for ns in robots:
            self.create_subscription(Odometry, f'/{ns}/ground_truth',
                                     lambda m, ns=ns: self.gt.__setitem__(ns, (m.pose.pose.position.x,
                                                                               m.pose.pose.position.y)), 10)
        self.pub = self.create_publisher(String, '/mesh/state', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.5, self.tick)
        self.get_logger().info(f'mesh sim: {len(robots)} bocek, bocek basina ~{self.sim.rate:.0f} B/sn')

    def tick(self):
        if not self.gt:
            return
        st = self.sim.state(dict(self.gt))
        self.pub.publish(String(data=json.dumps({k: {kk: v[kk] for kk in ('bagli', 'hop', 'p', 'gecikme', 'sikisiklik',
                                                                         'aktarim_yuku_Bps') if kk in v}
                                                 for k, v in st.items()})))


def main():
    rclpy.init()
    node = MeshSimNode(sys.argv[1:] or ['biyobot_1'])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
