"""Davranis node'lari icin ortak saat: varsayilan SIMULASYON saati (use_sim_time, /clock).

Duvar saati (time.time) kullanilirsa simulasyon yavasladiginda (RTF < 1) refleks sureleri, kaos ornekleme
araligi ve zaman asimlari simulasyona gore kisalir: davranis RTF'ye bagli olur. Sim saatinde davranis RTF'den bagimsizdir.
BEHAVIOR_SIM_TIME=0 ile eski (duvar saati) davranis yeniden uretilebilir.
"""
import os

import rclpy

USE_SIM = os.environ.get('BEHAVIOR_SIM_TIME', '1') == '1'


def overrides():
    return [rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, USE_SIM)]


def now(node):
    return node.get_clock().now().nanoseconds * 1e-9
