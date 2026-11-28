#!/usr/bin/env python3
"""Sablon URDF'den robot basina URDF + robot_state_publisher YAML'i uretir.
Kullanim: make_urdf.py biyobot_3 /cikti/klasoru
"""
import os
import sys

WS = os.path.expanduser(os.environ.get('BIYOBOT_WS', '~/biyobot_ws') + '')
TEMPLATE = os.path.join(WS, 'model/biyobot_template.urdf')


def main():
    if len(sys.argv) != 3:
        sys.exit('kullanim: make_urdf.py <namespace> <cikti_klasoru>')
    ns, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)
    with open(TEMPLATE) as f:
        urdf = f.read().replace('__NS__', ns).replace('__WS__', WS)   # __WS__: calisma alani (mesh yolu)
    # olcekleme: LiDAR ve odometri yayin hizlari (isin sayisi / menzil degismez)
    lidar_hz = os.environ.get('LIDAR_HZ', '10')
    odom_hz = os.environ.get('ODOM_HZ', '50')
    urdf = urdf.replace('<update_rate>10</update_rate>\n            <ray>',
                        f'<update_rate>{lidar_hz}</update_rate>\n            <ray>')
    urdf = urdf.replace('<update_rate>50</update_rate>\n            <left_joint>',
                        f'<update_rate>{odom_hz}</update_rate>\n            <left_joint>')
    imu_hz = os.environ.get('IMU_HZ', '50')
    urdf = urdf.replace('<update_rate>50</update_rate>\n            <imu>',
                        f'<update_rate>{imu_hz}</update_rate>\n            <imu>')
    if '__NS__' in urdf or 'biological_chaos' in urdf:
        sys.exit('HATA: sablon bozuk')
    urdf_path = os.path.join(out, f'{ns}.urdf')
    with open(urdf_path, 'w') as f:
        f.write(urdf)
    # robot_state_publisher: URDF'yi YAML icine gom (komut satirindan vermek kiriliyor)
    indented = '\n'.join('      ' + line for line in urdf.splitlines())
    yaml_path = os.path.join(out, f'{ns}_rsp.yaml')
    with open(yaml_path, 'w') as f:
        f.write('/**:\n  ros__parameters:\n')
        f.write('    use_sim_time: true\n')
        f.write(f'    frame_prefix: "{ns}/"\n')
        f.write('    robot_description: |\n')
        f.write(indented + '\n')
    print(urdf_path)


if __name__ == '__main__':
    main()
