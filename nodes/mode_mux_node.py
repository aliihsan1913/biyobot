"""Siborg KUMANDA katmani (implante cip): REMOTE <-> AUTONOMOUS mod anahtari.

Bocegin biyolojik kaosu (bio_chaos_node) ve kacis refleksi (combiner_node) bu
node'dan BAGIMSIZ olarak her zaman calisir. Bu node sadece /{ns}/control_cmd uretir.

  AUTONOMOUS: bocegin 'kendi beyni' -> LiDAR'a tepki veren basit reaktif kasif
              (engelden kacinma, aciklia yonelme). Plan/harita/hedef YOK.
  REMOTE:     /{ns}/remote_cmd (Twist) aynen iletilir; 0.5 sn komut gelmezse durur
              (bocek yine de biyolojik olarak titrer).

Mod degistirme:  ros2 topic pub --once /{ns}/mode std_msgs/String "data: REMOTE"
Aktif mod:       /{ns}/mode_state (std_msgs/String, latched)
"""
import math
import random
import sys
import sim_clock

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

MODES = ('AUTONOMOUS', 'REMOTE')

CRUISE = 0.15        # m/s
FRONT_STOP = 0.22    # m: onunde bu kadar yakinda engel -> yerinde don
SIDE_STOP = 0.13     # m: on-capraz bu kadar yakin -> don
TURN_RATE = 1.5      # rad/s
STEER_GAIN = 0.9


class ModeMux(Node):
    def __init__(self, ns, mode):
        super().__init__(f'mode_mux_{ns}', parameter_overrides=sim_clock.overrides())
        self.ns = ns
        self.mode = mode
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Twist, f'/{ns}/control_cmd', 10)
        self.state_pub = self.create_publisher(String, f'/{ns}/mode_state', latched)
        self.create_subscription(String, f'/{ns}/mode', self.on_mode, 10)
        self.create_subscription(Twist, f'/{ns}/remote_cmd', self.on_remote, 10)
        self.create_subscription(LaserScan, f'/{ns}/scan', self.on_scan, qos_profile_sensor_data)
        self.remote = Twist()
        self.remote_t = 0.0
        self.scan = None
        self.turn_dir = 0.0
        self.turn_since = None
        self.create_timer(0.1, self.tick)
        self.publish_state()

    # ---------- girisler ----------
    def on_mode(self, msg):
        m = msg.data.strip().upper()
        if m not in MODES:
            self.get_logger().warn(f'bilinmeyen mod: {msg.data!r} (gecerli: {MODES})')
            return
        if m != self.mode:
            self.get_logger().info(f'MOD: {self.mode} -> {m}')
            self.mode = m
            self.turn_dir = 0.0
        self.publish_state()

    def on_remote(self, msg):
        self.remote = msg
        self.remote_t = sim_clock.now(self)

    def on_scan(self, msg):
        self.scan = msg

    def publish_state(self):
        self.state_pub.publish(String(data=self.mode))

    # ---------- otonom 'bocek beyni' ----------
    def sector_min(self, a0, a1):
        s = self.scan
        best = s.range_max
        for i, r in enumerate(s.ranges):
            a = s.angle_min + i * s.angle_increment
            if a0 <= a <= a1:
                if math.isfinite(r) and r >= s.range_min:
                    best = min(best, r)
        return best

    def autonomous(self):
        cmd = Twist()
        if self.scan is None:
            return cmd
        d = math.radians
        front = self.sector_min(d(-25), d(25))
        fl = self.sector_min(d(25), d(60))
        fr = self.sector_min(d(-60), d(-25))
        left = self.sector_min(d(60), d(90))
        right = self.sector_min(d(-90), d(-60))

        blocked = front < FRONT_STOP or fl < SIDE_STOP or fr < SIDE_STOP
        if blocked or (self.turn_dir and front < FRONT_STOP * 1.8):
            now = sim_clock.now(self)
            if not self.turn_dir:
                # daha acik tarafa don (esitse rastgele)
                ls, rs = min(fl, 1.0) + min(left, 1.0), min(fr, 1.0) + min(right, 1.0)
                self.turn_dir = 1.0 if ls > rs + 0.05 else -1.0 if rs > ls + 0.05 else random.choice((-1.0, 1.0))
                self.turn_since = now
            elif now - self.turn_since > 4.0:     # bir yone cok uzun donduyse ters cevir
                self.turn_dir *= -1.0
                self.turn_since = now
            cmd.linear.x = 0.0
            cmd.angular.z = self.turn_dir * TURN_RATE
            return cmd

        self.turn_dir = 0.0
        # aciklia yonel: sol-sag bosluk farkina gore hafif direksiyon
        cap = 0.8
        steer = STEER_GAIN * ((min(fl, cap) + 0.5 * min(left, cap)) - (min(fr, cap) + 0.5 * min(right, cap)))
        cmd.angular.z = max(-1.0, min(1.0, steer))
        cmd.linear.x = CRUISE * max(0.4, min(1.0, (front - FRONT_STOP) / 0.4))
        return cmd

    # ---------- dongu ----------
    def tick(self):
        if self.mode == 'REMOTE':
            cmd = self.remote if sim_clock.now(self) - self.remote_t < 0.5 else Twist()
        else:
            cmd = self.autonomous()
        self.pub.publish(cmd)


def main():
    ns = sys.argv[1] if len(sys.argv) > 1 else 'biyobot_1'
    mode = (sys.argv[2] if len(sys.argv) > 2 else 'AUTONOMOUS').upper()
    rclpy.init()
    node = ModeMux(ns, mode if mode in MODES else 'AUTONOMOUS')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
