"""UWB SENSOR SIMULASYONU (Gazebo'da UWB eklentisi yok; bu node onun yerine gecer).

Gercek konumu (/biyobot_N/ground_truth) OKUR ve her bocek icin gurultulu capa mesafeleri yayinlar:
  /biyobot_N/uwb  (std_msgs/Float32MultiArray: [capa_no, mesafe, capa_no, mesafe, ...]), 5 Hz
Gurultu modeli tools/uwb.py UwbSim (LOS σ 5 cm, duvar basina pozitif sapma, >4 duvarda sinyal yok, %2 aykiri).
Bu node SIMULASYONUN parcasidir: merkez tahminci gercek konumu buradan ALMAZ, sadece mesafeleri gorur.

Kullanim: python3 uwb_sim_node.py <yerlesim=ring8> biyobot_1 [biyobot_2 ...]
"""
import math
import os
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tools'))
import uwb  # noqa: E402

RATE = 5.0


class UwbSimNode(Node):
    def __init__(self, layout, robots):
        super().__init__('uwb_sim', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.sim = uwb.UwbSim(uwb.LAYOUTS[layout], seed=int(os.environ.get('UWB_SEED', 1)), arena=os.environ.get('UWB_WORLD', 'arena'))   # UWB_WORLD=bigcave: buyuk magara
        self.gt, self.pub, self.ppub = {}, {}, {}
        self.peer = os.environ.get('UWB_PEER', '0') == '1'   # bocek-bocek olcumu (kurbaga sicramasi icin)
        for ns in robots:
            self.pub[ns] = self.create_publisher(Float32MultiArray, f'/{ns}/uwb', 10)
            if self.peer:
                # /biyobot_N/uwb_peer: [komsu_no, mesafe, ...] (en yakin 8 komsu, <= 3 m, ayni gurultu modeli)
                self.ppub[ns] = self.create_publisher(Float32MultiArray, f'/{ns}/uwb_peer', 10)
            self.create_subscription(Odometry, f'/{ns}/ground_truth',
                                     lambda m, ns=ns: self.gt.__setitem__(ns, m.pose.pose.position), 10)
        self.create_timer(1.0 / RATE, self.tick)
        self.get_logger().info(f'UWB sim: {len(robots)} bocek, {layout} ({len(self.sim.A)} capa)')

    def tick(self):
        for ns, p in self.gt.items():
            meas, _ = self.sim.measure(p.x, p.y)
            m = Float32MultiArray()
            m.data = [float(v) for a, r in meas for v in (a, r)]
            self.pub[ns].publish(m)
        if self.peer:
            P = {int(ns.split('_')[1]): (p.x, p.y) for ns, p in self.gt.items()}
            for ns in self.gt:
                i = int(ns.split('_')[1])
                m = Float32MultiArray()
                m.data = [float(v) for j, r in self.sim.measure_peers(i, P) for v in (j, r)]
                self.ppub[ns].publish(m)


def main():
    rclpy.init()
    layout = sys.argv[1] if len(sys.argv) > 1 else 'ring8'
    node = UwbSimNode(layout, sys.argv[2:] or ['biyobot_1'])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
