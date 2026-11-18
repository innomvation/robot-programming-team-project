"""라이다 평행 주차 시험용 슈퍼바이저 (worlds/limo_lidar_align.wbt 의 Robot "align_probe").

check_lidar_align.sh 가 webots-controller 로 띄운다 (ROS 2 를 source 한 셸에서).
  /sim_probe/pose (std_msgs/String, JSON {t, x, y, yaw_deg})  LIMO(DEF LIMO) 의 참 위치, 시뮬 50 ms 마다
  /sim_probe/set  (std_msgs/String "x y yaw_deg")             LIMO 를 그 자리로 옮기고 물리 상태(속도)를 지운다
"""
import json
import math

import rclpy
from controller import Supervisor
from std_msgs.msg import String

sup = Supervisor()
dt = int(sup.getBasicTimeStep())
limo = sup.getFromDef('LIMO')
f_tr = limo.getField('translation')
f_rot = limo.getField('rotation')

rclpy.init()
node = rclpy.create_node('align_probe')
pub = node.create_publisher(String, '/sim_probe/pose', 10)
pending = []
node.create_subscription(String, '/sim_probe/set', lambda m: pending.append(m.data), 10)

k = 0
while sup.step(dt) != -1:
    rclpy.spin_once(node, timeout_sec=0)
    while pending:
        try:
            x, y, yd = (float(v) for v in pending.pop(0).split())
        except ValueError:
            continue
        z = f_tr.getSFVec3f()[2]
        f_tr.setSFVec3f([x, y, z])
        f_rot.setSFRotation([0.0, 0.0, 1.0, math.radians(yd)])
        limo.resetPhysics()
    k += 1
    if k % max(1, 50 // dt) == 0:
        p = limo.getPosition()
        R = limo.getOrientation()
        pub.publish(String(data=json.dumps({'t': round(sup.getTime(), 3), 'x': p[0], 'y': p[1],
                                            'yaw_deg': math.degrees(math.atan2(R[3], R[0]))})))
node.destroy_node()
rclpy.try_shutdown()
