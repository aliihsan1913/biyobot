"""Bir ya da birden cok bocegin uc katmanini (biyolojik kaos, kumanda mux'i, birlestirici+refleks) TEK surecte calistirir.
Node'lar ve topic'ler ayni kalir; sadece surec/DDS katilimci sayisi azalir (cok robot icin RAM tasarrufu).
Kullanim: python3 bug_process.py biyobot_1 [biyobot_2 ...] [AUTONOMOUS|REMOTE]
"""
import sys

import rclpy
from rclpy.executors import SingleThreadedExecutor

from bio_chaos_node import BioChaosNode
from combiner_node import CombinerNode
from mode_mux_node import MODES, ModeMux


def main():
    args = sys.argv[1:]
    robots = [a for a in args if a.startswith('biyobot_')] or ['biyobot_1']
    modes = [a.upper() for a in args if a.upper() in MODES]
    mode = modes[0] if modes else 'AUTONOMOUS'
    rclpy.init()
    nodes = []
    for ns in robots:
        nodes += [BioChaosNode(ns), ModeMux(ns, mode), CombinerNode(ns)]
    ex = SingleThreadedExecutor()
    for n in nodes:
        ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        for n in nodes:
            n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
