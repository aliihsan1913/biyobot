#!/usr/bin/env python3
"""Tum bocekleri TEK surecten /spawn_entity servisiyle yerlestirir (bocek basina ayri ROS sureci acmak
cok bocekte DDS keşfini tikiyordu). Her cagri icin zaman asimi + yeniden deneme.
Kullanim: spawn_many.py <liste_dosyasi>     satir: ns urdf_yolu x y yaw
Cikis 0 = hepsi yerlesti. Her bocek icin '  [OK] ns @ (x, y)  t sn' basar.
"""
import sys
import time

import rclpy
from gazebo_msgs.srv import SpawnEntity
from geometry_msgs.msg import Pose
from rclpy.node import Node


def main():
    items = [l.split() for l in open(sys.argv[1]) if l.strip()]
    rclpy.init()
    node = Node('spawn_many')
    cli = node.create_client(SpawnEntity, '/spawn_entity')
    if not cli.wait_for_service(timeout_sec=60.0):
        print('HATA: /spawn_entity servisi 60 sn icinde bulunamadi')
        sys.exit(1)
    for ns, path, x, y, yaw in items:
        req = SpawnEntity.Request()
        req.name = ns
        req.xml = open(path).read()
        p = Pose()
        p.position.x, p.position.y, p.position.z = float(x), float(y), 0.05
        import math
        p.orientation.z, p.orientation.w = math.sin(float(yaw) / 2), math.cos(float(yaw) / 2)
        req.initial_pose = p
        req.reference_frame = 'world'
        ok = False
        for attempt in range(3):
            t0 = time.time()
            fut = cli.call_async(req)
            rclpy.spin_until_future_complete(node, fut, timeout_sec=60.0)
            if fut.done() and fut.result() is not None and fut.result().success:
                print(f'  [OK] {ns} @ ({x}, {y})  {time.time() - t0:.0f} sn', flush=True)
                ok = True
                break
            msg = fut.result().status_message if fut.done() and fut.result() else 'zaman asimi'
            print(f'  [!] {ns} deneme {attempt + 1} basarisiz: {msg}', flush=True)
        if not ok:
            print(f'HATA: {ns} yerlestirilemedi')
            sys.exit(1)
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
