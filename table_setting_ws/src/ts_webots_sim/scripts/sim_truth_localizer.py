#!/usr/bin/env python3
"""[시뮬 전용] 위치 추정 노드 (ts_localizer) 대신: Webots 참값 (/ts/sim/truth) 으로 map->odom 과 가구 목록을 낸다 (BT 도킹 시험용).

  map 틀 = Webots 세상 틀 (= 실물 지도 'home' 틀, 가구를 실물 지도 값으로 놓음)
  map->odom = 참값 LIMO 자세 ∘ odom 자세의 역. 실물 위치 추정처럼 LIMO 가 멈춰 있을 때 (odom 이 0.5 s 동안 2 mm·0.2° 안) 만 고친다.
  내는 것: TF map->odom (20 Hz), /ts/localizer/map_to_odom (PoseStamped), /ts/localizer/furniture_list (String JSON, transient_local)
위치 추정 오차를 흉내 내지 않는다 (지도 위치 = 참값). 실물과 다른 점은 이것 하나다.
"""
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

SIZE = {'holder': [0.60, 0.40], 'table': [0.65, 0.61]}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def main():
    rclpy.init(args=sys.argv)
    n = rclpy.create_node('ts_sim_truth_localizer', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    tfb = TransformBroadcaster(n)
    m2o_pub = n.create_publisher(PoseStamped, '/ts/localizer/map_to_odom', 10)
    furn_pub = n.create_publisher(String, '/ts/localizer/furniture_list', latched)
    S = {'truth': None, 'odom': None, 'hist': [], 'm2o': None, 'furn': None}

    def on_truth(m):
        S['truth'] = (time.monotonic(), json.loads(m.data))

    def on_odom(m):
        p = m.pose.pose
        o = (p.position.x, p.position.y, yaw_of(p.orientation))
        S['odom'] = o
        S['hist'] = [h for h in S['hist'] if time.monotonic() - h[0] < 0.6] + [(time.monotonic(),) + o]

    n.create_subscription(String, '/ts/sim/truth', on_truth, 10)
    n.create_subscription(Odometry, '/odometry/filtered', on_odom, 20)

    def still():
        h = S['hist']
        if len(h) < 3 or h[-1][0] - h[0][0] < 0.45:
            return False
        return all(math.hypot(a[1] - h[-1][1], a[2] - h[-1][2]) < 0.002 and abs(wrap(a[3] - h[-1][3])) < math.radians(0.2) for a in h)

    def tick():
        tr, o = S['truth'], S['odom']
        if tr is None or o is None:
            return
        t = tr[1]
        if (S['m2o'] is None or still()) and time.monotonic() - tr[0] < 0.3:
            L = t['limo']
            yaw = wrap(L[2] - o[2])
            c, s = math.cos(yaw), math.sin(yaw)
            new = (L[0] - (c * o[0] - s * o[1]), L[1] - (s * o[0] + c * o[1]), yaw)
            if S['m2o'] is None or math.hypot(new[0] - S['m2o'][0], new[1] - S['m2o'][1]) > 0.003 or abs(wrap(new[2] - S['m2o'][2])) > math.radians(0.3):
                if S['m2o'] is not None:
                    n.get_logger().info('map->odom 고침 (멈춰 있음): (%.3f, %.3f, %.1f°)' % (new[0], new[1], math.degrees(new[2])))
                S['m2o'] = new
        furn = []
        for kind in ('holder', 'table'):
            f = t.get(kind)
            if f:
                furn.append({'kind': kind, 'center': [f[0], f[1]], 'yaw': f[2], 'dims': SIZE[kind],
                             'number': 1 if kind == 'table' else None, 'key': 'holder' if kind == 'holder' else 'table1'})
        js = json.dumps(furn)
        if js != S['furn']:
            S['furn'] = js
            furn_pub.publish(String(data=js))
            n.get_logger().info('가구 목록 (참값): %s' % js)
        if S['m2o'] is None:
            return
        x, y, h = S['m2o']
        stamp = n.get_clock().now().to_msg()
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, 'map', 'odom'
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(h / 2), math.cos(h / 2)
        tfb.sendTransform(tf)
        ps = PoseStamped()
        ps.header.stamp, ps.header.frame_id = stamp, 'map'
        ps.pose.position.x, ps.pose.position.y = x, y
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
        m2o_pub.publish(ps)

    n.create_timer(0.05, tick)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
