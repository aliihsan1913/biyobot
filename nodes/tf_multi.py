"""Robot basina TF topic'leri (/biyobot_N/tf, /biyobot_N/tf_static) icin ortak tf2 Buffer besleyicisi.

Olcekleme: tum boceklerin TF'i tek /tf topic'inde olunca her SLAM tum boceklerin TF'ini isler (N^2 yuk).
Bocek basina TF topic'iyle her SLAM yalniz kendi TF'ini dinler; merkezi node'lar bu sinifla hepsini dinler.
"""
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

STATIC_QOS = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                        reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)


class MultiTF:
    def __init__(self, node, robots, cache_sec=30.0):
        from rclpy.duration import Duration
        self.buffer = Buffer(cache_time=Duration(seconds=cache_sec))
        self._subs = []
        for ns in robots:
            self._subs.append(node.create_subscription(TFMessage, f'/{ns}/tf', self._dyn, 100))
            self._subs.append(node.create_subscription(TFMessage, f'/{ns}/tf_static', self._stat, STATIC_QOS))

    def _dyn(self, msg):
        for t in msg.transforms:
            self.buffer.set_transform(t, 'multi_tf')

    def _stat(self, msg):
        for t in msg.transforms:
            self.buffer.set_transform_static(t, 'multi_tf')
