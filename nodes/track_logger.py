"""Gercek konum (ground truth) + SLAM pozu + odometri pozu + aktif mod kaydedici. SADECE degerlendirme icin.
Kullanim: python3 track_logger.py cikti.csv biyobot_1 [biyobot_2 ...]
CSV: t (sim sn), ns, x, y, yaw (gercek), mode, sx, sy, syaw ({ns}/map->base_link), ox, oy, oyaw ({ns}/odom->base_link)
SLAM/odom pozu henuz yoksa bos birakilir.
"""
import math
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from rclpy.time import Time
from std_msgs.msg import Int32, String
from tf_multi import MultiTF


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class TrackLogger(Node):
    def __init__(self, path, robots):
        super().__init__('track_logger', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.f = open(path, 'w', buffering=1)
        # gyaw: IMU jiroskobunun z acisal hizinin integrali (bocegin ham verisi, merkezde toplanir; 0'dan baslar)
        self.f.write('t,ns,x,y,yaw,mode,sx,sy,syaw,ox,oy,oyaw,gyaw\n')
        self.gyaw, self.gt_prev = {}, {}
        self.last_t = {}
        self.mode = {}
        self.mtf = MultiTF(self, robots)     # bocek basina /biyobot_N/tf
        self.tf = self.mtf.buffer
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.gt = {}
        self.fb = open(path.replace('track.csv', 'bumps.csv'), 'w', buffering=1)
        self.fb.write('t,ns,x,y,yaw,sx,sy,syaw\n')
        for ns in robots:
            self.create_subscription(Int32, f'/{ns}/bump', lambda m, ns=ns: self.on_bump(ns), 10)
            self.mode[ns] = '?'
            self.create_subscription(Odometry, f'/{ns}/ground_truth',
                                     lambda m, ns=ns: self.on_odom(ns, m), 10)
            self.create_subscription(String, f'/{ns}/mode_state',
                                     lambda m, ns=ns: self.mode.__setitem__(ns, m.data), latched)
            self.create_subscription(Imu, f'/{ns}/imu', lambda m, ns=ns: self.on_imu(ns, m), qos_profile_sensor_data)

    def on_imu(self, ns, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if ns in self.gt_prev:
            dt = t - self.gt_prev[ns]
            if 0 < dt < 0.5:
                self.gyaw[ns] = self.gyaw.get(ns, 0.0) + m.angular_velocity.z * dt
        else:
            self.gyaw[ns] = 0.0
        self.gt_prev[ns] = t

    def lookup(self, parent, child):
        try:
            tr = self.tf.lookup_transform(parent, child, Time())
            p = tr.transform.translation
            return f'{p.x:.4f},{p.y:.4f},{yaw_of(tr.transform.rotation):.4f}'
        except Exception:
            return ',,'

    def on_bump(self, ns):
        if ns not in self.gt:
            return
        t, x, y, yaw = self.gt[ns]
        slam = self.lookup(f'{ns}/map', f'{ns}/base_link')
        self.fb.write(f'{t:.2f},{ns},{x:.4f},{y:.4f},{yaw:.4f},{slam}\n')

    def on_odom(self, ns, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        pp = m.pose.pose
        self.gt[ns] = (t, pp.position.x, pp.position.y, yaw_of(pp.orientation))
        if t - self.last_t.get(ns, -1.0) < 0.2:   # 5 Hz
            return
        self.last_t[ns] = t
        p, q = m.pose.pose.position, m.pose.pose.orientation
        slam = self.lookup(f'{ns}/map', f'{ns}/base_link')
        odom = self.lookup(f'{ns}/odom', f'{ns}/base_link')
        g = f'{self.gyaw[ns]:.5f}' if ns in self.gyaw else ''
        self.f.write(f'{t:.2f},{ns},{p.x:.4f},{p.y:.4f},{yaw_of(q):.4f},{self.mode[ns]},{slam},{odom},{g}\n')


def main():
    rclpy.init()
    node = TrackLogger(sys.argv[1], sys.argv[2:] or ['biyobot_1'])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.f.close()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
