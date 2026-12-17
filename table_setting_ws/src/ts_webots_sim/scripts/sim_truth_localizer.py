#!/usr/bin/env python3
"""[시뮬 전용] 위치 추정 노드 (ts_localizer) 대신: Webots 참값 (/ts/sim/truth) 으로 map->odom 과 가구 목록을 낸다 (BT 도킹 시험용).

  map 틀 = Webots 세상 틀 (= 실물 지도 'home' 틀, 가구를 실물 지도 값으로 놓음)
  map->odom = 참값 LIMO 자세 ∘ odom 자세의 역. 실물 위치 추정처럼 LIMO 가 멈춰 있을 때 (odom 이 0.5 s 동안 2 mm·0.2° 안) 만 고친다.
  내는 것: TF map->odom (20 Hz), /ts/localizer/map_to_odom (PoseStamped), /ts/localizer/furniture_list (String JSON, transient_local)
위치 추정 오차를 흉내 내지 않는다 (지도 위치 = 참값). 실물과 다른 점은 이것 하나다.
"""
import json
import math
import os
import random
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
    from nav_msgs.msg import OccupancyGrid
    import numpy as np, yaml, os
    fmap_pub = n.create_publisher(OccupancyGrid, '/ts/nav2/furniture_map', latched)
    PAD = float((yaml.safe_load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'ts_demo', 'config', 'demo_runner.yaml'))).get('nav') or {}).get('furniture_pad_m', 0.0))

    def pub_fmap(furn, res=0.05):      # ts_localizer._pub_fmap 과 같은 그리기
        C = np.array([f['center'] for f in furn], float); lo, hi = C.min(axis=0) - 1.5, C.max(axis=0) + 1.5
        nx, ny = int(math.ceil((hi[0] - lo[0]) / res)), int(math.ceil((hi[1] - lo[1]) / res))
        gx, gy = np.meshgrid(lo[0] + (np.arange(nx) + 0.5) * res, lo[1] + (np.arange(ny) + 0.5) * res)
        occ = np.zeros((ny, nx), bool)
        for f in furn:
            c, y, dm = f['center'], f['yaw'], f['dims']
            dx, dy = gx - c[0], gy - c[1]
            lx, ly = np.cos(y) * dx + np.sin(y) * dy, -np.sin(y) * dx + np.cos(y) * dy
            occ |= (np.abs(lx) <= dm[0] / 2 + PAD) & (np.abs(ly) <= dm[1] / 2 + PAD)
        g = OccupancyGrid(); g.header.frame_id = 'map'; g.info.resolution = res; g.info.width, g.info.height = nx, ny
        g.info.origin.position.x, g.info.origin.position.y = float(lo[0]), float(lo[1]); g.info.origin.orientation.w = 1.0
        g.data = np.where(occ, 100, 0).astype(np.int8).ravel().tolist(); fmap_pub.publish(g)

    def on_truth(m):
        S['truth'] = (time.monotonic(), json.loads(m.data))

    def on_odom(m):
        p = m.pose.pose
        o = (p.position.x, p.position.y, yaw_of(p.orientation))
        if DR['on'] and DR['prev'] is not None:     # 위치 추정 천천히 밀림: 1 cm/m 이동, 0.5°/90° 회전 (SIM_DRIFT_M, SIM_DRIFT_DEG90)
            dd, da = math.hypot(o[0] - DR['prev'][0], o[1] - DR['prev'][1]), abs(wrap(o[2] - DR['prev'][2]))
            DR['d'][0] += PER_M * dd * math.cos(DR['dir']); DR['d'][1] += PER_M * dd * math.sin(DR['dir'])
            DR['d'][2] += DR['ysg'] * PER_ROT * da / (math.pi / 2)
        DR['prev'] = o
        S['odom'] = o
        S['hist'] = [h for h in S['hist'] if time.monotonic() - h[0] < 0.6] + [(time.monotonic(),) + o]

    S['noise'] = {}
    rng = random.Random(int(os.environ.get('SIM_SEED', 12)))
    if os.environ.get('SIM_MAPNOISE', '1') != '0':      # 12/12 실물: 지도 가구 자리가 5~20 cm·0~3° 어긋남 (월드는 그대로). 판마다 같은 값 (SIM_SEED)
        for kind in ('holder', 'table'):
            r, a = rng.uniform(0.05, 0.20), rng.uniform(0, 2 * math.pi)
            S['noise'][kind] = [r * math.cos(a), r * math.sin(a), math.radians(rng.uniform(-3, 3))]
        n.get_logger().info('가구 지도 어긋남 (SIM_MAPNOISE): ' + ', '.join('%s (%+.1f, %+.1f) cm %+.1f°' % (k, 100 * v[0], 100 * v[1], math.degrees(v[2])) for k, v in S['noise'].items()))
    DR = {'on': os.environ.get('SIM_LOC_DRIFT', '1') != '0', 'd': [0.0, 0.0, 0.0], 'prev': None, 'dir': rng.uniform(0, 2 * math.pi),
          'ysg': rng.choice((-1, 1)), 'tlog': 0.0, 't': time.monotonic()}
    PER_M, PER_ROT, SEE_M, TAU = float(os.environ.get('SIM_DRIFT_M', 0.01)), math.radians(float(os.environ.get('SIM_DRIFT_DEG90', 0.5))), 1.8, 3.0
    n.create_subscription(String, '/ts/sim/mapnoise', lambda m: S.__setitem__('noise', json.loads(m.data)), 10)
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
                e = S['noise'].get(kind, [0.0, 0.0, 0.0])
                f = [f[0] + e[0], f[1] + e[1], f[2] + e[2]]
                furn.append({'kind': kind, 'center': [f[0], f[1]], 'yaw': f[2], 'dims': SIZE[kind],
                             'number': 1 if kind == 'table' else None, 'key': 'holder' if kind == 'holder' else 'table1'})
        js = json.dumps([dict(f, center=[round(v, 3) for v in f['center']], yaw=round(f['yaw'], 3)) for f in furn])
        if js != S['furn']:
            S['furn'] = js
            pub_fmap(furn)
            furn_pub.publish(String(data=js))
            n.get_logger().info('가구 목록 (참값): %s' % js)
        if S['m2o'] is None:
            return
        x, y, h = S['m2o']
        if DR['on']:
            now = time.monotonic(); dt = now - DR['t']; DR['t'] = now
            L = t['limo']
            if any(t.get(k) and math.hypot(L[0] - t[k][0], L[1] - t[k][1]) < SEE_M for k in ('holder', 'table')):   # 가구가 보일 때만 고침
                f = math.exp(-dt / TAU); DR['d'] = [v * f for v in DR['d']]
            if now - DR['tlog'] > 5.0 and max(abs(DR['d'][0]), abs(DR['d'][1])) > 0.003:
                DR['tlog'] = now; n.get_logger().info('위치 추정 밀림: (%+.1f, %+.1f) cm %+.2f°' % (100 * DR['d'][0], 100 * DR['d'][1], math.degrees(DR['d'][2])))
            x, y, h = x + DR['d'][0], y + DR['d'][1], h + DR['d'][2]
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
