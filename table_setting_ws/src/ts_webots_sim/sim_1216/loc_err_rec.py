#!/usr/bin/env python3
"""[시뮬 전용, 기록만] 위치 추정 (진짜 ts_localizer) 오차 = 추정 자세 vs Webots 참값. 아무것도 내지 않는다 (주행·위치 추정에 안 끼어듦).

  추정 자세 = /ts/localizer/map_to_odom (odom 원점의 map 좌표) ∘ /odometry/filtered (odom->base_link)
  참값      = /ts/sim/truth 의 limo (Webots 세상 틀 = map 틀)
  10 Hz 참값마다 한 줄 JSON: t(시뮬 s), truth, est, err_m, err_deg, phase, loc_src  ->  argv[1]
"""
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


rclpy.init()
n = rclpy.create_node('ts_sim_loc_err_rec', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
f = open(sys.argv[1], 'w')
S = {'m2o': None, 'odom': None, 'phase': '', 'src': ''}


def on_m2o(m):
    S['m2o'] = (m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation))


def on_odom(m):
    p = m.pose.pose
    S['odom'] = (p.position.x, p.position.y, yaw_of(p.orientation))


def on_state(m):
    try:
        S['src'] = json.loads(m.data).get('source', '')
    except ValueError:
        pass


def on_truth(m):
    d = json.loads(m.data)
    if S['m2o'] is None or S['odom'] is None:
        return
    tr = d['limo']
    est = compose(S['m2o'], S['odom'])
    f.write(json.dumps({'t': round(d['t'], 2), 'wall': round(time.time(), 2), 'truth': [round(v, 4) for v in tr], 'est': [round(v, 4) for v in est],
                        'err_m': round(math.hypot(est[0] - tr[0], est[1] - tr[1]), 4),
                        'err_deg': round(math.degrees(wrap(est[2] - tr[2])), 2), 'phase': S['phase'], 'loc_src': S['src']}) + '\n')
    f.flush()


latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(PoseStamped, '/ts/localizer/map_to_odom', on_m2o, 10)
n.create_subscription(Odometry, '/odometry/filtered', on_odom, 20)
n.create_subscription(String, '/ts/localizer/state', on_state, 10)
n.create_subscription(String, '/ts/phase', lambda m: S.__setitem__('phase', m.data), latched)
n.create_subscription(String, '/ts/sim/truth', on_truth, 10)
try:
    rclpy.spin(n)
except BaseException:
    pass
