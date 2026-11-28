"""MERKEZ bilgisayar: gecilebilirlik katmani (canli).

Bocekler sadece kendi poz tahminlerini (TF: {ns}/map -> {ns}/base_link) iletir. Bu node her bocek icin
govde izinin gectigi hucreleri 'serbest kanit' olarak isaretler ve yayinlar:
  /{ns}/traversed      nav_msgs/OccupancyGrid, frame {ns}/map  (0 = bocek gecti, -1 = bilgi yok)
  /{ns}/contacts       temas katmani (100 = kacis refleksi burada tetiklendi -> engel, -1 = bilgi yok)
  /{ns}/map_fused      SLAM + gecilebilirlik (gecilen hucre bos) + temas (temas hucresi dolu)
Kullanim: python3 traversability_node.py biyobot_1 [biyobot_2 ...]
"""
import math
import sys

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Int32
from tf_multi import MultiTF

RES = 0.05
SIZE = 16.0          # m, {ns}/map frame'inde (-8..8)
FOOT = 0.05          # m govde izi yaricapi
CONTACT_AHEAD = 0.085  # m: temas noktasi = govde merkezi + bu kadar ileri (govde yari boyu 0.052)


class Traversability(Node):
    def __init__(self, robots):
        super().__init__('traversability', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.robots = robots
        self.n = int(SIZE / RES)
        self.grid = {ns: np.zeros((self.n, self.n), bool) for ns in robots}
        self.last = {ns: None for ns in robots}
        self.slam = {}
        self.mtf = MultiTF(self, robots)     # bocek basina /biyobot_N/tf
        self.tf = self.mtf.buffer
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub_t = {ns: self.create_publisher(OccupancyGrid, f'/{ns}/traversed', latched) for ns in robots}
        self.pub_f = {ns: self.create_publisher(OccupancyGrid, f'/{ns}/map_fused', latched) for ns in robots}
        # Temas katmani: kacis refleksi tetiklendiginde bocegin onu (govde ucu + ~3 cm) 'engel' kaniti
        self.contact = {ns: np.zeros((self.n, self.n), bool) for ns in robots}
        self.pub_c = {ns: self.create_publisher(OccupancyGrid, f'/{ns}/contacts', latched) for ns in robots}
        for ns in robots:
            self.create_subscription(Int32, f'/{ns}/bump', lambda m, ns=ns: self.on_bump(ns), 10)
        for ns in robots:
            self.create_subscription(OccupancyGrid, f'/{ns}/map', lambda m, ns=ns: self.slam.__setitem__(ns, m),
                                     latched)
        self.create_timer(0.2, self.sample)
        self.create_timer(2.0, self.publish)
        r = int(math.ceil(FOOT / RES))
        yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
        self.disk = (np.hypot(xx, yy) * RES <= FOOT)
        self.r = r

    def stamp(self, ns, x, y, layer=None):
        g = self.grid[ns] if layer is None else layer
        i, j = int((y + SIZE / 2) / RES), int((x + SIZE / 2) / RES)
        r = self.r
        if r <= i < self.n - r and r <= j < self.n - r:
            g[i - r:i + r + 1, j - r:j + r + 1] |= self.disk

    def on_bump(self, ns):
        try:
            tr = self.tf.lookup_transform(f'{ns}/map', f'{ns}/base_link', Time())
        except Exception:
            return
        q = tr.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        x = tr.transform.translation.x + CONTACT_AHEAD * math.cos(yaw)
        y = tr.transform.translation.y + CONTACT_AHEAD * math.sin(yaw)
        self.stamp(ns, x, y, self.contact[ns])

    def sample(self):
        for ns in self.robots:
            try:
                tr = self.tf.lookup_transform(f'{ns}/map', f'{ns}/base_link', Time())
            except Exception:
                continue
            x, y = tr.transform.translation.x, tr.transform.translation.y
            p = self.last[ns]
            if p is None:
                self.stamp(ns, x, y)
            else:   # aradaki yolu 2 cm adimla doldur
                k = int(math.hypot(x - p[0], y - p[1]) / 0.02) + 1
                for a in np.linspace(0, 1, k + 1)[1:]:
                    self.stamp(ns, p[0] + a * (x - p[0]), p[1] + a * (y - p[1]))
            self.last[ns] = (x, y)

    def publish(self):
        now = self.get_clock().now().to_msg()
        for ns in self.robots:
            m = OccupancyGrid()
            m.header.frame_id = f'{ns}/map'
            m.header.stamp = now
            m.info.resolution = RES
            m.info.width = m.info.height = self.n
            m.info.origin.position.x = m.info.origin.position.y = -SIZE / 2
            m.info.origin.orientation.w = 1.0
            m.data = np.where(self.grid[ns], 0, -1).astype(np.int8).ravel().tolist()
            self.pub_t[ns].publish(m)
            contact_only = self.contact[ns] & ~self.grid[ns]   # sonradan gecildiyse engel degilmis
            c = OccupancyGrid()
            c.header, c.info = m.header, m.info
            c.data = np.where(contact_only, 100, -1).astype(np.int8).ravel().tolist()
            self.pub_c[ns].publish(c)
            s = self.slam.get(ns)
            if s is None:
                continue
            # SLAM haritasini kopyala: gecilen hucre -> bos, temas hucresi -> dolu (SLAM izgarasinda)
            d = np.array(s.data, np.int8).reshape(s.info.height, s.info.width).copy()
            for layer, val in ((self.grid[ns], 0), (contact_only, 100)):
                ii, jj = np.nonzero(layer)
                wx = jj * RES - SIZE / 2 + RES / 2
                wy = ii * RES - SIZE / 2 + RES / 2
                sj = np.floor((wx - s.info.origin.position.x) / s.info.resolution).astype(int)
                si = np.floor((wy - s.info.origin.position.y) / s.info.resolution).astype(int)
                ok = (si >= 0) & (sj >= 0) & (si < d.shape[0]) & (sj < d.shape[1])
                d[si[ok], sj[ok]] = val
            f = OccupancyGrid()
            f.header = s.header
            f.info = s.info
            f.data = d.ravel().tolist()
            self.pub_f[ns].publish(f)


def main():
    rclpy.init()
    node = Traversability(sys.argv[1:] or ['biyobot_1'])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
