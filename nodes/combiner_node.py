import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32
from rclpy.qos import qos_profile_sensor_data
import numpy as np
import math, random, sys
import sim_clock

SCAN_STATIC_DIFF = 0.008   # m: 1 sn arayla taramalarin ortanca farki bundan kucukse 'kipirdamiyor'
SCAN_MIN_VALID = 10        # en az bu kadar gecerli (menzil ici) isin yoksa tarama kaniti kullanilmaz

class CombinerNode(Node):
    def __init__(self, ns):
        super().__init__(f'combiner_{ns}', parameter_overrides=sim_clock.overrides())
        self.bio_sub = self.create_subscription(Twist, f'/{ns}/bio_noise', self.bio_callback, 10)
        self.control_sub = self.create_subscription(Twist, f'/{ns}/control_cmd', self.control_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, f'/{ns}/odom', self.odom_callback, 10)
        self.publisher_ = self.create_publisher(Twist, f'/{ns}/cmd_vel', 10)
        # Temas olayi: kacis refleksi her tetiklendiginde (merkez bunu 'engel' kaniti sayar)
        self.bump_pub = self.create_publisher(Int32, f'/{ns}/bump', 10)
        # Sikisma kaniti 2: LiDAR taramasi degismiyor mu? (enkoder odometrisi teker bosa
        # donerken 'hareket ediyorum' der; tarama ise gercegi gosterir)
        self.create_subscription(LaserScan, f'/{ns}/scan', self.scan_callback, qos_profile_sensor_data)
        self.scan_hist = []   # (zaman, ranges)
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.bio_linear = 0.0
        self.bio_angular = 0.0
        self.control_linear = 0.0
        self.control_angular = 0.0
        self.control_last_seen = 0.0
        self.measured_speed = 0.0
        self.stuck_since = None
        self.STUCK_SPEED_THRESHOLD = 0.03
        self.STUCK_TIME_THRESHOLD = 1.0
        self.escaping = False
        self.escape_phase = None
        self.escape_start = None
        self.REVERSE_DURATION = 0.7
        self.TURN_DURATION = 0.8
        self.MEGA_REVERSE_DURATION = 3.5
        self.cooldown_until = 0.0
        self.COOLDOWN_DURATION = 2.5
        self.consecutive_escapes = 0
        self.PANIC_THRESHOLD = 4
        self.MEGA_PANIC_THRESHOLD = 10

    def bio_callback(self, msg):
        self.bio_linear = msg.linear.x
        self.bio_angular = msg.angular.z

    def control_callback(self, msg):
        self.control_linear = msg.linear.x
        self.control_angular = msg.angular.z
        self.control_last_seen = sim_clock.now(self)

    def odom_callback(self, msg):
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        self.measured_speed = math.sqrt(vx*vx + vy*vy)

    def scan_callback(self, msg):
        now = sim_clock.now(self)
        self.scan_hist.append((now, np.array(msg.ranges, dtype=float)))
        while self.scan_hist and now - self.scan_hist[0][0] > 1.5:
            self.scan_hist.pop(0)

    def scan_is_static(self):
        """~1 sn once ile simdiki tarama neredeyse ayni mi (gecerli isinlarda)?"""
        if len(self.scan_hist) < 2:
            return False
        now_t, now_r = self.scan_hist[-1]
        old = [h for h in self.scan_hist if now_t - h[0] >= 0.9]
        if not old:
            return False
        old_r = old[-1][1]
        ok = np.isfinite(now_r) & np.isfinite(old_r) & (now_r < 2.9) & (old_r < 2.9)
        if ok.sum() < SCAN_MIN_VALID:
            return False
        return float(np.median(np.abs(now_r[ok] - old_r[ok]))) < SCAN_STATIC_DIFF

    def check_stuck(self):
        now = sim_clock.now(self)
        if now < self.cooldown_until:
            self.stuck_since = None
            return False
        moving_command = abs(self.control_linear) > 0.05
        if moving_command and (self.measured_speed < self.STUCK_SPEED_THRESHOLD or self.scan_is_static()):
            if self.stuck_since is None:
                self.stuck_since = now
            elif (now - self.stuck_since) > self.STUCK_TIME_THRESHOLD:
                return True
        else:
            self.stuck_since = None
        return False

    def start_escape(self):
        self.escaping = True
        self.escape_phase = 'REVERSE'
        self.escape_start = sim_clock.now(self)
        self.consecutive_escapes += 1
        self.bump_pub.publish(Int32(data=self.consecutive_escapes))

    def timer_callback(self):
        msg = Twist()
        now = sim_clock.now(self)
        mega = self.consecutive_escapes >= self.MEGA_PANIC_THRESHOLD
        panic = self.consecutive_escapes >= self.PANIC_THRESHOLD

        if self.escaping:
            elapsed = now - self.escape_start
            if mega:
                reverse_dur = self.MEGA_REVERSE_DURATION
                turn_dur = self.TURN_DURATION * 2.0
            elif panic:
                reverse_dur = self.REVERSE_DURATION * 2.0
                turn_dur = self.TURN_DURATION * 2.0
            else:
                reverse_dur = self.REVERSE_DURATION
                turn_dur = self.TURN_DURATION

            if self.escape_phase == 'REVERSE':
                if elapsed < reverse_dur:
                    msg.linear.x = -0.3 if mega else -0.25
                    msg.angular.z = 0.0
                    self.publisher_.publish(msg)
                    return
                else:
                    self.escape_phase = 'TURN'
                    self.escape_start = now
                    self.turn_direction = random.choice([-1.0, 1.0])
                    elapsed = 0.0

            if self.escape_phase == 'TURN':
                if elapsed < turn_dur:
                    msg.linear.x = 0.0
                    msg.angular.z = self.turn_direction * random.uniform(1.0, 1.8)
                    self.publisher_.publish(msg)
                    return
                else:
                    self.escaping = False
                    self.cooldown_until = now + self.COOLDOWN_DURATION
                    self.stuck_since = None
                    if mega:
                        self.consecutive_escapes = 0

        if not self.escaping and self.check_stuck():
            self.start_escape()
            return

        if self.measured_speed > 0.05:
            self.consecutive_escapes = 0

        control_fresh = (now - self.control_last_seen) < 1.0
        if control_fresh:
            msg.linear.x = self.control_linear + self.bio_linear
            msg.angular.z = self.control_angular + self.bio_angular
        else:
            msg.linear.x = 0.0
            msg.angular.z = self.bio_angular

        self.publisher_.publish(msg)

def main(args=None):
    ns = sys.argv[1] if len(sys.argv) > 1 else 'biyobot_1'
    rclpy.init(args=args)
    node = CombinerNode(ns)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
