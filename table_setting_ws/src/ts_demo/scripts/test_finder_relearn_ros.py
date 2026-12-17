#!/usr/bin/env python3
"""가구 찾기 노드 (nav2/ts_furniture_finder.py) 의 다시 찾기·확인·저장 자리 흐름 시험 (11/26). ROS 2 (Jazzy) 만, Nav2·Webots·LIMO 없음.

실물 라이다 녹화 두 장 (11/25) 을 /scan 으로 번갈아 내고, Nav2 Spin·NavigateToPose 는 바로 성공하는 대역 (LIMO 는 제자리, 회전 수만 셈).
그래서 '돌았을 때 다른 쪽이 보이는지' 는 시험하지 않는다 (실물 확인 필요). 시험하는 것은 서비스·토픽·저장 규칙:
  1. 지도 없음 → 다시 찾기: 바로 답함, /ts/phase drive → idle, Spin 3 번, 제안 (식기함·식탁1, 맞은 장 수), 지도 파일은 안 만듦
  2. 확인 (식탁 x 고침) → 지도 파일 저장 (시각·map 값·고친 값), 상태 saved, 위치 추정 노드에 새 목록
  3. 주문 찾기 (/ts/find_furniture) + 맞는 저장 자리 → 저장 자리에서 확인 (checked, prior ok), 돌지 않음, 지도 파일 그대로
  4. 저장 자리를 1 m 옮겨 둠 → stale (stale_items, 앱 문장) → 넓게 찾아 성공, 지도 파일은 그대로 (옮긴 값)
  5. 제안 없이 확인 → rejected. BT 가 arm 인 동안 다시 찾기 → 거절
  ROS_DOMAIN_ID=78 python3 test_finder_relearn_ros.py
"""
import json
import math
import os
import subprocess
import sys
import tempfile
import threading
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import test_real_replay as rr  # noqa: E402

DIRS = [os.path.join(rr.REAL_1125, d) for d in ('20261125_161744', '20261125_162721')]
res = []


def check(name, ok, detail=''):
    res.append(bool(ok))
    print('%s  %s  %s' % ('PASS' if ok else 'FAIL', name, detail), flush=True)


class World(Node):
    def __init__(self):
        super().__init__('fake_world')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.scans = [rr.load(d) for d in DIRS]
        self.k = 0
        self.scan_pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.m2o_pub = self.create_publisher(PoseStamped, '/ts/localizer/map_to_odom', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odometry/filtered', 10)
        self.confirm_pub = self.create_publisher(String, '/ts/furniture/confirm', 10)
        self.bt_phase = self.create_publisher(String, '/ts/phase', latched)
        self.status, self.proposal, self.phases, self.loc = [], [], [], []
        self.create_subscription(String, '/ts/furniture/status', lambda m: self.status.append(json.loads(m.data)), latched)
        self.create_subscription(String, '/ts/furniture/proposal', lambda m: self.proposal.append(json.loads(m.data)), latched)
        self.create_subscription(String, '/ts/phase', lambda m: self.phases.append(m.data), latched)
        self.create_subscription(String, '/ts/localizer/furniture', lambda m: self.loc.append(json.loads(m.data)), latched)
        self.spins, self.navs = 0, 0
        ActionServer(self, Spin, 'spin', self._spin)
        ActionServer(self, NavigateToPose, 'navigate_to_pose', self._nav)
        self.relearn = self.create_client(Trigger, '/ts/furniture/relearn')
        self.find = self.create_client(Trigger, '/ts/find_furniture')
        self.create_timer(0.1, self._tick)

    def _spin(self, gh):
        self.spins += 1
        gh.succeed()
        return Spin.Result()

    def _nav(self, gh):
        self.navs += 1
        gh.succeed()
        return NavigateToPose.Result()

    def _tick(self):
        a0, inc, r, I = self.scans[self.k % 2]
        self.k += 1
        now = self.get_clock().now().to_msg()
        m = LaserScan()
        m.header.stamp, m.header.frame_id = now, 'laser_link'
        m.angle_min, m.angle_increment = float(a0), float(inc)
        m.angle_max = float(a0 + inc * (len(r) - 1))
        m.range_min, m.range_max = 0.01, 64.0
        m.ranges = [float(x) if math.isfinite(x) else 0.0 for x in r]
        m.intensities = [float(x) for x in I]
        self.scan_pub.publish(m)
        p = PoseStamped()
        p.header.stamp, p.header.frame_id = now, 'map'
        p.pose.orientation.w = 1.0
        self.m2o_pub.publish(p)
        o = Odometry()
        o.header.stamp, o.header.frame_id = now, 'odom'
        o.pose.pose.orientation.w = 1.0
        self.odom_pub.publish(o)


def wait(pred, t=20.0):
    t0 = time.time()
    while time.time() - t0 < t:
        if pred():
            return True
        time.sleep(0.05)
    return False


def call(cli, t=60.0):
    if not cli.wait_for_service(timeout_sec=15.0):
        return None
    f = cli.call_async(Trigger.Request())
    wait(f.done, t)
    return f.result()


def main():
    os.environ.setdefault('ROS_DOMAIN_ID', '78')
    tmp = tempfile.mkdtemp(prefix='ts_relearn_')
    mp, pp = os.path.join(tmp, 'map.yaml'), os.path.join(tmp, 'poses.yaml')
    open(pp, 'w').write('poses:\n  home: [0.0, 0.0, 0.0]\n')
    finder = subprocess.Popen([sys.executable, '-u', os.path.join(HERE, '..', 'nav2', 'ts_furniture_finder.py'), '--ros-args',
                               '-p', 'map_path:=%s' % mp, '-p', 'poses_path:=%s' % pp],
                              stdout=open(os.path.join(tmp, 'finder.log'), 'w'), stderr=subprocess.STDOUT)
    rclpy.init()
    w = World()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(w)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        # 1. 다시 찾기
        t0 = time.time()
        r = call(w.relearn, 5.0)
        check('1 다시 찾기: 바로 답함 (뒤에서 돎)', r is not None and r.success and time.time() - t0 < 5.0, r.message if r else '응답 없음')
        ok = wait(lambda: any(s['state'] == 'proposal' for s in w.status), 60.0)
        prop = w.proposal[-1] if w.proposal else {}
        keys = sorted(i['key'] for i in prop.get('items', []))
        check('1 제안: 식기함·식탁1, 맞은 장 수·confidence', ok and keys == ['holder', 'table1'] and all(i['frames_agreed'] >= 4 for i in prop['items']),
              json.dumps(prop.get('items'), ensure_ascii=False)[:300])
        wait(lambda: w.phases[-1:] == ['idle'], 5.0)
        check('1 /ts/phase drive → idle', 'drive' in w.phases and w.phases[-1] == 'idle', str(w.phases))
        check('1 제자리 회전 3 번 (Nav2 Spin), 다가가기 없음', w.spins == 3 and w.navs == 0, 'spin %d nav %d' % (w.spins, w.navs))
        check('1 확인 전에는 지도 파일 없음', not os.path.exists(mp))
        h = next(i for i in prop['items'] if i['key'] == 'holder')
        t1 = next(i for i in prop['items'] if i['key'] == 'table1')
        check('1 제안 자리 = 11/25 실물 자리 (10 cm 안)', math.hypot(h['x'] - 1.50, h['y'] - 0.51) < 0.10 and math.hypot(t1['x'] - 2.90, t1['y'] + 0.58) < 0.10,
              'holder (%.2f, %.2f) table1 (%.2f, %.2f, %.0f°)' % (h['x'], h['y'], t1['x'], t1['y'], t1['yaw_deg']))
        # 2. 확인 (식탁 x 를 고침)
        n0 = len(w.loc)
        w.confirm_pub.publish(String(data=json.dumps({'accept': True, 'proposal_id': prop['id'], 'corrections': {'table1': {'x': round(t1['x'] + 0.02, 4)}}})))
        ok = wait(lambda: any(s['state'] == 'saved' for s in w.status), 10.0)
        doc = yaml.safe_load(open(mp)) if os.path.exists(mp) else {}
        f1 = next((f for f in doc.get('furniture', []) if f['id'] == 'table1'), {})
        check('2 확인 → 지도 파일 저장 (시각, map 값, 고친 값)', ok and doc.get('saved') and abs(f1.get('map_x', 0) - (t1['x'] + 0.02)) < 1e-3 and f1.get('corrected'),
              'saved %s, table1 map_x %s' % (doc.get('saved'), f1.get('map_x')))
        check('2 위치 추정 노드에 새 목록 (verified)', wait(lambda: len(w.loc) > n0, 5.0) and all(x['verified'] for x in w.loc[-1]), str(w.loc[-1:])[:200])
        # 3. 주문 찾기 + 맞는 저장 자리
        sp, mt = w.spins, os.path.getmtime(mp)
        t0 = time.time()
        r = call(w.find)
        dt = time.time() - t0
        st = [s for s in w.status if s['state'] in ('checked', 'stale')]
        check('3 맞는 저장 자리 → 저장 자리에서 확인 (prior ok), 돌지 않음, 빠름',
              r is not None and r.success and st and st[-1]['state'] == 'checked' and st[-1].get('prior') == 'ok' and w.spins == sp and dt < 10.0,
              '%s (%.1f s)' % (r.message if r else '응답 없음', dt))
        check('3 지도 파일 그대로', os.path.getmtime(mp) == mt)
        # 4. 1 m 옮긴 저장 자리
        for f in doc['furniture']:
            f['x'] += 1.0
        yaml.safe_dump(doc, open(mp, 'w'))
        mt = os.path.getmtime(mp)
        n_st = len(w.status)
        r = call(w.find, 120.0)
        new = w.status[n_st:]
        stale = [s for s in new if s['state'] == 'stale']
        check('4 1 m 옮김 → stale (두 가구, 앱 문장)', stale and sorted(stale[0]['stale_items']) == ['holder', 'table1'] and '다시 찾기' in stale[0]['message'],
              json.dumps(stale[:1], ensure_ascii=False)[:200])
        loc = w.loc[-1]
        check('4 넓게 찾아 성공 (실제 자리를 위치 추정 노드에)', r is not None and r.success and any(
            x['kind'] == 'holder' and math.hypot(x['center'][0] - 1.5, x['center'][1] - 0.51) < 0.1 for x in loc), r.message if r else '응답 없음')
        check('4 지도 파일은 그대로 (확인 전엔 안 고침)', os.path.getmtime(mp) == mt)
        # 5. 제안 없이 확인 / BT 가 일하는 중
        n_st = len(w.status)
        w.confirm_pub.publish(String(data=json.dumps({'accept': True})))
        check('5 제안 없이 확인 → rejected', wait(lambda: any(s['state'] == 'rejected' for s in w.status[n_st:]), 5.0))
        w.bt_phase.publish(String(data='arm'))
        time.sleep(0.5)
        r = call(w.relearn, 5.0)
        check('5 BT 가 arm 인 동안 다시 찾기 → 거절', r is not None and not r.success, r.message if r else '응답 없음')
        w.bt_phase.publish(String(data='idle'))
    finally:
        finder.terminate()
        finder.wait(5)
        ex.shutdown()
        rclpy.try_shutdown()
    print('결과: %d/%d 통과 (로그 %s)' % (sum(res), len(res), os.path.join(tmp, 'finder.log')))
    return 0 if all(res) else 1


if __name__ == '__main__':
    sys.exit(main())
