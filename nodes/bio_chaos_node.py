import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import random, sys
import sim_clock

class BioChaosNode(Node):
    def __init__(self, ns):
        super().__init__(f'bio_chaos_{ns}', parameter_overrides=sim_clock.overrides())
        self.publisher_ = self.create_publisher(Twist, f'/{ns}/bio_noise', 10)
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.linear_jitter = 0.0
        self.angular_jitter = 0.0
        self.last_resample = sim_clock.now(self)
        self.resample_interval = random.uniform(0.15, 0.35)

    def timer_callback(self):
        now = sim_clock.now(self)
        if (now - self.last_resample) > self.resample_interval:
            self.linear_jitter = random.uniform(-0.04, 0.04)
            self.angular_jitter = random.uniform(-0.25, 0.25)
            self.last_resample = now
            self.resample_interval = random.uniform(0.15, 0.35)
        msg = Twist()
        msg.linear.x = self.linear_jitter
        msg.angular.z = self.angular_jitter
        self.publisher_.publish(msg)

def main(args=None):
    ns = sys.argv[1] if len(sys.argv) > 1 else 'biyobot_1'
    rclpy.init(args=args)
    node = BioChaosNode(ns)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
