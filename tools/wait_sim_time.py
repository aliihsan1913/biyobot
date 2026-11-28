#!/usr/bin/env python3
"""/clock uzerinden T simulasyon saniyesi gecene kadar bekler (RTF<1 olsa da adil karsilastirma).
Kullanim: wait_sim_time.py T [rapor_dosyasi]   -> bitince gecen duvar saatini ve RTF'yi yazar
"""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock


def main():
    T = float(sys.argv[1])
    rclpy.init()
    node = Node('wait_sim_time')
    st = {'t0': None, 't': None, 'moved': None}

    def cb(m):
        t = m.clock.sec + m.clock.nanosec * 1e-9
        if st['t0'] is None:
            st['t0'] = t
        if st['t'] is None or t > st['t']:
            st['moved'] = time.time()
        st['t'] = t
    node.create_subscription(Clock, '/clock', cb, qos_profile_sensor_data)
    w0 = time.time()
    last = w0
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.5)
        if st['t0'] is not None and st['t'] - st['t0'] >= T:
            break
        if st['t0'] is None and time.time() - w0 > 60:
            print('HATA: 60 sn boyunca /clock gelmedi (gzserver olu?)')
            break
        if st.get('moved') and time.time() - st['moved'] > 60:
            print('HATA: simulasyon saati 60 sn ilerlemedi (gzserver durdu? RAM bekcisi?)')
            if len(sys.argv) > 2:
                open(sys.argv[2], 'a').write(f'DURDU: sim {st["t"] - st["t0"]:.0f} sn\n')
            T = st['t'] - st['t0']
            break
        if time.time() - last > 60:
            last = time.time()
            if st['t0'] is not None:
                print(f'  sim {st["t"] - st["t0"]:.0f}/{T:.0f} sn, RTF {(st["t"] - st["t0"]) / (last - w0):.2f}', flush=True)
    wall = time.time() - w0
    msg = f'sim_sn={T:.0f} duvar_sn={wall:.0f} RTF={T / wall:.2f}'
    print(msg)
    if len(sys.argv) > 2:
        open(sys.argv[2], 'a').write(msg + '\n')
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
