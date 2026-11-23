#!/usr/bin/env python3
"""가짜 LIMO (데스크탑 시험 전용). 앱이 보낸 주문·정지를 받아, 진짜 실행기처럼 움직이는 척하며 상태·자세·라이다를 보낸다.
상태·지도 JSON 은 실행기(feature/limo-demo-runner, docs/setup/limo_demo_runner.md "리모컨 앱과 붙기") 형식과 같게 보낸다.
- "1번·2번 테이블 1명" 을 받는다 (2명·3번 테이블·실행 중 주문은 거절하고 이유를 상태로 알린다).
  진짜 실행기는 지금 1번 테이블 1명만 받고, 2번 테이블·2명은 실행기 쪽에서 작업 중이다.
- /odometry/filtered 는 일부러 출발 자리(home)와 다른 원점(odom)으로 보낸다 → 앱이 scene.robot 으로 두 좌표를 맞추는지 시험.
- 방(5 x 4 m) 안에 식기함 1개·식탁 1개. LIMO 는 출발 자리 home(0,0) 에서 시작.
- /ts/order 를 받으면 물건 4개마다 식기함 → 집기 → 식탁 → 놓기, 끝나면 home 으로 0.35 m/s 로 실제로 이동한다.
- 보내는 것: /ts/demo/status(1 Hz) · /ts/say · /odometry/filtered(20 Hz) · /scan(10 Hz, 방 벽·물체를 광선으로 계산) · /ts/demo/scene(1 Hz)
- /ts/demo/stop 을 받으면 그 자리에서 바로 멈추고 state=stopped.
반드시 ROS_DOMAIN_ID(0 아님)와 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST 로 돌린다 (진짜 LIMO 에 가지 않게).
"""
import json
import math
import re
import os
import sys

import rclpy
import rclpy.executors
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, CompressedImage
from std_msgs.msg import Empty, String

if os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST' or os.environ.get('ROS_DOMAIN_ID', '0') == '0':
    sys.exit('STOP: ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST 와 ROS_DOMAIN_ID(0 아님)를 먼저 설정')

ROOM = (-1.0, -2.0, 4.0, 2.0)        # 방 (x0, y0, x1, y1), home 기준
OBJECTS = [
    {'id': 'holder', 'kind': 'holder', 'x': 1.6, 'y': 1.35, 'yaw': 0.0, 'w': 0.60, 'h': 0.40, 'confirmed': True},
    {'id': 'tA', 'kind': 'table', 'x': 2.9, 'y': -1.1, 'yaw': 0.0, 'w': 0.65, 'h': 0.61, 'confirmed': True, 'number': None},
    {'id': 'tB', 'kind': 'table', 'x': 2.9, 'y': 0.55, 'yaw': 0.0, 'w': 0.65, 'h': 0.61, 'confirmed': True, 'number': None},
]
# 식탁 배치가 무작위라 id(tA·tB)와 번호는 상관없다. 시작은 기본 규칙(식기함에 가까운 쪽 = 1번)으로 붙이고 table_assign=default.
# FAKE_ASSIGN=needed 로 켜면 번호 없이 시작 (앱에서 정해야 주문을 받음)
# FAKE_MERGED=1 이면 두 식탁을 붙여 하나로 (번호 1 = 작은 번호, 2번은 없어짐). 형식은 실행기 확정 전 가정: merged
if os.environ.get('FAKE_MERGED') == '1':
    OBJECTS[1:] = [{'id': 'tAB', 'kind': 'table', 'x': 2.9, 'y': -0.6, 'yaw': 0.0, 'w': 1.30, 'h': 0.61, 'confirmed': True,
                    'number': 1, 'number_by': 'default', 'merged': True}]
ODOM_IN_HOME = (0.4, -0.25, 0.35)     # odom 원점이 home 에서 본 자리 (x, y, yaw). 진짜 LIMO 도 둘이 다를 수 있다
# FAKE_SCENARIO=merge: 실제로는 두 식탁이 붙어 있는데(라이다는 붙은 모양을 봄), 처음 지도는 따로 떨어진 두 식탁(기본 지도).
#   LIMO 가 식탁에 1.3 m 안으로 다가가면 "붙어 있다"고 알아채 scene 을 합친 식탁 하나(1번, merged)로 바꾸고 그쪽 자리로 길을 바꾼다.
MERGE = os.environ.get('FAKE_SCENARIO') == 'merge'
MERGED_TABLE = {'id': 'tAB', 'kind': 'table', 'x': 2.9, 'y': -0.795, 'yaw': 0.0, 'w': 0.65, 'h': 1.22, 'confirmed': True,
                'number': 1, 'number_by': 'map', 'merged': True}
if MERGE:
    OBJECTS[1:] = [dict(OBJECTS[1], number=1, number_by='map'), dict(OBJECTS[2], y=-0.49, number=2, number_by='map')]
SPOTS = {'holder': (1.6, 0.85, 0.0), 'home': (0.0, 0.0, 0.0)}   # 서는 자리
TABLE_SPOTS = {'tA': (2.9, -0.5, 0.0), 'tB': (2.9, 1.15, 0.0), 'tAB': (2.9, 0.12, 0.0)}   # 식탁마다 서는 자리 (식탁 옆, 식기함 쪽 변)
ITEMS = ['plate', 'cup', 'spoon', 'chopsticks']
PLAN = [(it, st) for it in ITEMS for st in ['holder', 'pick', 'table', 'place']] + [('', 'home')]
SPEED, TURN = 0.35, 1.2               # m/s, rad/s
# 물체 골라 배달 (/ts/fetch): 11/19 21:10 실물 scan (팔 세션 ~/limo_logs/scan_1119) 을 그대로 흉내 냄. 좌표는 예시
PHOTO_FILE = os.environ.get('FAKE_PHOTO', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'fake_scan_overview.jpg'))
ARM_OBJECTS = [
    {'id': 'paper_cup#1', 'kind': 'paper_cup', 'name': '종이컵', 'conf': 0.75, 'box_px': [98, 208, 239, 362],
     'reach': {'ok': True, 'along_x_m': 0.0}, 'xyz': [1.55, 1.30, 0.09]},
    {'id': 'paper_cup#4', 'kind': 'paper_cup', 'name': '종이컵', 'conf': 0.63, 'box_px': [489, 2, 599, 136],
     'reach': {'ok': False, 'along_x_m': 0.48}, 'xyz': [1.85, 1.20, 0.09]},
    {'id': 'plate#1', 'kind': 'plate', 'name': '접시', 'conf': 0.86, 'box_px': [327, 172, 530, 358],
     'reach': {'ok': True, 'along_x_m': 0.0}, 'xyz': [1.70, 1.35, 0.02]},
    {'id': 'plate#2', 'kind': 'plate', 'name': '접시', 'conf': 0.70, 'box_px': [279, 18, 448, 156],
     'reach': {'ok': True, 'along_x_m': 0.0}, 'xyz': [1.72, 1.45, 0.02]},
]
FETCH_STAGES = [('to_holder', 2.0), ('pick', 2.5), ('to_table', 2.0), ('place', 2.0)]


def rect_segments(o):
    c, s = math.cos(o['yaw']), math.sin(o['yaw'])
    pts = [(o['x'] + c * dx - s * dy, o['y'] + s * dx + c * dy)
           for dx, dy in [(-o['w'] / 2, -o['h'] / 2), (o['w'] / 2, -o['h'] / 2), (o['w'] / 2, o['h'] / 2), (-o['w'] / 2, o['h'] / 2)]]
    return [(pts[i], pts[(i + 1) % 4]) for i in range(4)]


x0, y0, x1, y1 = ROOM
SEGS = [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]
for o in ([OBJECTS[0], MERGED_TABLE] if MERGE else OBJECTS):
    SEGS += rect_segments(o)


def ray(px, py, a):
    dx, dy, best = math.cos(a), math.sin(a), float('inf')
    for (ax, ay), (bx, by) in SEGS:
        ex, ey = bx - ax, by - ay
        den = dx * ey - dy * ex
        if abs(den) < 1e-9:
            continue
        t = ((ax - px) * ey - (ay - py) * ex) / den
        u = ((ax - px) * dy - (ay - py) * dx) / den
        if t > 0 and 0 <= u <= 1:
            best = min(best, t)
    return best


class FakeLimo(Node):
    def __init__(self):
        super().__init__('fake_limo')
        self.p_status = self.create_publisher(String, '/ts/demo/status', 10)
        self.p_say = self.create_publisher(String, '/ts/say', 10)
        self.p_scene = self.create_publisher(String, '/ts/demo/scene', 10)
        self.p_odom = self.create_publisher(Odometry, '/odometry/filtered', 10)
        self.p_scan = self.create_publisher(LaserScan, '/scan', 10)
        self.create_subscription(String, '/ts/order', self.on_order, 10)
        self.create_subscription(Empty, '/ts/demo/stop', self.on_stop, 10)
        self.create_subscription(String, '/ts/demo/assign', self.on_assign, 10)
        # 목표 보내기·위치 맞추기 (Nav2 표준 입구). 가짜에서는 map = home 이라 map->odom = ODOM_IN_HOME
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        self.create_subscription(PoseStamped, '/ts/nav/goal', self.on_nav_goal, 10)   # 자체 실행기 목표 (frame odom)
        self.p_navst = self.create_publisher(String, '/ts/nav/goal/status', 10)
        self.nav_st, self.nav_tail = None, 0.0
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initialpose, 10)
        self.p_plan = self.create_publisher(Path, '/plan', 10)
        self.p_m2o = self.create_publisher(PoseStamped, '/ts/localizer/map_to_odom', 10)
        self.nav = None                             # Nav2 목표 (map = home 기준 x, y, yaw)
        # 물체 골라 배달
        from rclpy.qos import QoSProfile, DurabilityPolicy
        self.p_objs = self.create_publisher(String, '/ts/arm/objects', 10)
        self.p_photo = self.create_publisher(CompressedImage, '/ts/arm/scan_photo', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.p_fetch = self.create_publisher(String, '/ts/fetch/status', 10)
        self.create_subscription(String, '/ts/fetch', self.on_fetch, 10)
        self.photo_name, self.scanned = '', False   # 처음엔 사진 없음 ('새로 찍기' 뒤에 생김). FAKE_SCANNED=1 이면 처음부터
        self.objs = [dict(o, state='seen', where='holder') for o in ARM_OBJECTS]
        self.job, self.job_t, self.job_tail = None, 0.0, 0.0
        if os.environ.get('FAKE_SCANNED') == '1':
            self.publish_photo()
        self.create_timer(0.5, self.tick_objects)
        self.create_timer(0.1, self.tick_fetch)
        self.create_timer(0.5, self.tick_nav_topics)
        self.assign = os.environ.get('FAKE_ASSIGN', 'default')
        if self.assign == 'fixed':          # 미리 정해진 지도 (리드 확정 기본): tA=1번, tB=2번, 안내 띠 없음
            for o in OBJECTS:
                if o['kind'] == 'table':
                    o['number'] = o.get('number') or {'tA': 1, 'tB': 2}.get(o['id'])
                    o['number_by'] = 'map'
            self.assign = ''
        elif self.assign == 'default' and os.environ.get('FAKE_MERGED') != '1':
            h = OBJECTS[0]
            ts = sorted([o for o in OBJECTS if o['kind'] == 'table'], key=lambda o: math.hypot(o['x'] - h['x'], o['y'] - h['y']))
            for n, o in enumerate(ts, 1):
                o['number'], o['number_by'] = n, 'default'
        self.x = self.y = self.yaw = 0.0           # home 기준
        self.merged_seen = False
        self.state, self.i, self.wait = 'idle', 0, 0.0
        self.order, self.rejected, self.message, self.seq, self.table, self.people = '', '', '주문을 기다립니다', 0, 1, 1
        self.create_timer(0.05, self.tick_move)
        self.create_timer(0.1, self.tick_scan)
        self.create_timer(1.0, self.tick_status)

    def speak(self, text):
        self.p_say.publish(String(data=text))
        self.get_logger().info('say: ' + text)

    def on_order(self, m):
        text = m.data.strip()
        if self.state == 'running':
            self.rejected, self.message = text, '실행 중이라 새 주문을 받지 않았습니다'
        elif not re.fullmatch(r'([12])번테이블([12])명', text.replace(' ', '')):
            self.rejected, self.message = text, '주문 형식을 모르겠습니다'
        elif self.table_id(int(text.replace(' ', '')[0])) is None:
            self.rejected, self.message = text, '식탁 번호 지정 필요'
        else:
            self.order, self.rejected, self.message = text, '', ''
            self.table = int(text.replace(' ', '')[0])
            self.people = int(text.replace(' ', '')[-2])
            self.speak(text + ' 세팅을 시작합니다')
            self.state, self.i, self.wait = 'running', 0, 1.5
            self.x = self.y = self.yaw = 0.0
            return
        self.speak('주문을 받을 수 없습니다')
        self.tick_status()

    def on_assign(self, m):
        """실행기와 같은 규칙(제안): {"auto":true} = LIMO 에서 가까운 식탁부터 1·2번, {"tableN":"id"} = 그 식탁만 N 번
        (그 번호였던 다른 식탁은 번호를 비움). number_by = auto | app"""
        try:
            a = json.loads(m.data)
        except ValueError:
            return
        tables = [o for o in OBJECTS if o['kind'] == 'table']
        if a.get('auto'):
            for n, o in enumerate(sorted(tables, key=lambda o: math.hypot(o['x'] - self.x, o['y'] - self.y)), 1):
                o['number'], o['number_by'] = n, 'auto'
        else:
            for k, tid in a.items():
                if not k.startswith('table'):
                    continue
                n = int(k[5:])
                for o in tables:
                    if o['id'] == tid:
                        o['number'], o['number_by'] = n, 'app'
                    elif o.get('number') == n:
                        o['number'], o['number_by'] = None, ''
        self.assign = 'manual' if all(o.get('number') for o in tables) else 'needed'
        self.message = '식탁 번호: ' + ', '.join('%s=%s' % (o['id'], '%d번' % o['number'] if o.get('number') else '없음') for o in tables)
        self.get_logger().info('assign: ' + m.data)
        self.tick_status()

    def table_id(self, n):
        return next((o['id'] for o in OBJECTS if o['kind'] == 'table' and o['number'] == n), None)

    def publish_photo(self):
        import time
        self.photo_name, self.scanned = 'scan_%s_overview.jpg' % time.strftime('%H%M%S'), True
        im = CompressedImage()
        im.header.stamp, im.header.frame_id = self.get_clock().now().to_msg(), self.photo_name
        im.format = 'jpeg'
        with open(PHOTO_FILE, 'rb') as f:
            im.data = f.read()
        self.p_photo.publish(im)

    def tick_objects(self):
        import time
        if not self.scanned:
            return
        objs = [dict(o, photo=self.photo_name, age_s=1.0) for o in self.objs]
        self.p_objs.publish(String(data=json.dumps({'t': time.time(), 'frame': 'odom', 'photo': self.photo_name, 'objects': objs}, ensure_ascii=False)))

    def fetch_status(self, state, stage='', reason=''):
        j = self.job
        d = {'req': j['req'], 'cmd': j['cmd'], 'state': state, 'stage': stage, 'reason': reason}
        if j['cmd'] == 'fetch':
            d.update(object=j.get('object', ''), table=j.get('table'))
        j['last'] = d
        self.p_fetch.publish(String(data=json.dumps(d, ensure_ascii=False)))

    def on_fetch(self, m):
        try:
            r = json.loads(m.data)
        except ValueError:
            return
        r.setdefault('cmd', 'fetch')
        self.get_logger().info('fetch %s' % json.dumps(r, ensure_ascii=False))
        busy = self.job is not None and self.job.get('last', {}).get('state') in ('accepted', 'running')
        prev, self.job = self.job, dict(r)
        reason = ''
        if busy or self.state == 'running' or self.nav:
            reason = '다른 일을 하는 중'
        elif r['cmd'] == 'fetch':
            o = next((o for o in self.objs if o['id'] == r.get('object') and o['state'] == 'seen' and o['where'] == 'holder'), None)
            if o is None:
                reason = '그 물체가 식기함에 없음'
            elif not o['reach']['ok']:
                reason = '팔이 안 닿음 (옆으로 %.2f m)' % o['reach']['along_x_m']
            elif o['kind'] == 'plate':
                reason = '접시는 쥐기 자세를 아직 안 가르침'
            elif not any(t.get('number') == r.get('table') for t in OBJECTS if t['kind'] == 'table'):
                reason = '%s번 테이블이 없음' % r.get('table')
        elif r['cmd'] != 'scan':
            reason = '모르는 cmd'
        if reason:
            self.fetch_status('rejected', reason=reason)
            self.job_tail = 10.0
            if busy:
                self.job = prev                        # 하던 일은 계속
            return
        self.fetch_status('accepted')
        self.job['stages'] = [('scan', 3.0)] if r['cmd'] == 'scan' else list(FETCH_STAGES)
        self.job_t, self.job_tail = 0.0, 0.0

    def tick_fetch(self):
        j = self.job
        if j is None:
            return
        last = j.get('last', {}).get('state')
        if last in ('done', 'failed', 'rejected'):     # 끝난 뒤 10 s 동안 1 Hz 로 마지막 상태
            self.job_tail -= 0.1
            if self.job_tail <= 0:
                self.job = None
            elif abs(self.job_tail - round(self.job_tail)) < 0.05:
                self.p_fetch.publish(String(data=json.dumps(j['last'], ensure_ascii=False)))
            return
        if getattr(self, 'fetch_abort', False):        # 비상 정지 = 배달도 멈춤
            self.fetch_abort = False
            self.fetch_status('failed', j['stages'][0][0] if j.get('stages') else '', '비상 정지')
            self.job_tail = 10.0
            return
        st, dur = j['stages'][0]
        prev_t = self.job_t
        self.job_t += 0.1
        if int(prev_t) != int(self.job_t) or prev_t == 0.0:
            self.fetch_status('running', st)            # 일하는 동안 1 Hz
        if self.job_t >= dur:
            if st == 'scan':
                self.publish_photo()
            if st == 'pick':
                for o in self.objs:
                    if o['id'] == j['object']:
                        o.update(state='held', where='gripper')
            if st == 'place':
                for o in self.objs:
                    if o['id'] == j['object']:
                        o.update(state='placed', where='table%s' % j['table'])
            j['stages'].pop(0)
            self.job_t = 0.0
            if not j['stages']:
                self.fetch_status('done')
                nm = next((o['name'] for o in self.objs if o['id'] == j.get('object')), '물체')
                self.speak('%s을 %s번 테이블에 놓았습니다' % (nm, j['table']) if j['cmd'] == 'fetch' else '식기함을 찍었습니다')
                self.job_tail = 10.0

    def on_goal(self, m):
        q = m.pose.orientation
        self.nav = (m.pose.position.x, m.pose.position.y, 2 * math.atan2(q.z, q.w))
        self.get_logger().info('goal %s %.2f %.2f %.2f' % (m.header.frame_id, *self.nav))
        if self.state == 'running':
            self.state = 'stopped'                  # 진짜도 목표 대기 모드 (데모와 동시에 안 돎)

    def on_nav_goal(self, m):
        q = m.pose.orientation
        x, y, yaw = m.pose.position.x, m.pose.position.y, 2 * math.atan2(q.z, q.w)
        if m.header.frame_id.endswith('odom'):      # odom -> home (= 가짜의 map·실행기 틀)
            ox, oy, oyaw = ODOM_IN_HOME
            c, s_ = math.cos(oyaw), math.sin(oyaw)
            x, y, yaw = ox + c * x - s_ * y, oy + s_ * x + c * y, yaw + oyaw
        g = {'x': round(x, 3), 'y': round(y, 3), 'yaw': round(yaw, 3), 'frame': m.header.frame_id}
        self.get_logger().info('nav goal %s' % json.dumps(g))
        if self.state == 'running' or (self.job is not None and self.job.get('last', {}).get('state') in ('accepted', 'running')):
            self.nav_st, self.nav_tail = {'state': 'busy', 'goal': g, 'why': '주문을 하는 중'}, 10.0
            return
        self.nav = (x, y, yaw)
        self.nav_st, self.nav_tail = {'state': 'going', 'goal': g, 'why': ''}, 0.0

    def on_initialpose(self, m):
        q = m.pose.pose.orientation
        self.x, self.y, self.yaw = m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(q.z, q.w)
        self.get_logger().info('initialpose %s %.2f %.2f %.2f cov %.2f %.2f %.2f' % (
            m.header.frame_id, self.x, self.y, self.yaw, m.pose.covariance[0], m.pose.covariance[7], m.pose.covariance[35]))

    def tick_nav_topics(self):
        st = self.get_clock().now().to_msg()
        if self.nav_st:                             # 일하는 동안·끝난 뒤 10 s 동안 반복 (0.5 s 타이머라 두 번에 한 번만)
            self.nav_tick = getattr(self, 'nav_tick', 0) + 1
            if self.nav_st['state'] == 'going' and self.nav is None:
                self.nav_st, self.nav_tail = dict(self.nav_st, state='canceled' if getattr(self, 'nav_canceled', False) else 'done'), 10.0
                self.nav_canceled = False
            if self.nav_tick % 2 == 0:
                self.p_navst.publish(String(data=json.dumps(self.nav_st, ensure_ascii=False)))
            if self.nav_st['state'] != 'going':
                self.nav_tail -= 0.5
                if self.nav_tail <= 0:
                    self.nav_st = None
        t = PoseStamped()
        t.header.stamp, t.header.frame_id = st, 'map'
        ox, oy, oyaw = ODOM_IN_HOME
        t.pose.position.x, t.pose.position.y = ox, oy
        t.pose.orientation.z, t.pose.orientation.w = math.sin(oyaw / 2), math.cos(oyaw / 2)
        self.p_m2o.publish(t)
        path = Path()
        path.header.stamp, path.header.frame_id = st, 'map'
        if self.nav:
            for k in range(11):                     # 곧은 길 (map 기준)
                ps = PoseStamped()
                ps.header.frame_id = 'map'
                ps.pose.position.x = self.x + (self.nav[0] - self.x) * k / 10
                ps.pose.position.y = self.y + (self.nav[1] - self.y) * k / 10
                path.poses.append(ps)
        self.p_plan.publish(path)

    def on_stop(self, _):
        if self.nav is not None:
            self.nav_canceled = True
        self.nav = None                             # 정지는 목표도 취소 (실행기와 같게)
        if self.job is not None and self.job.get('last', {}).get('state') in ('accepted', 'running'):
            self.fetch_abort = True
        self.stops = getattr(self, 'stops', 0) + 1
        self.get_logger().info('stop received %d' % self.stops)     # 연결 시험이 몇 번 닿았는지 센다
        if self.state != 'stopped':
            self.speak('비상 정지')
        self.state = 'stopped'
        self.tick_status()                                         # 실행기처럼 단계가 바뀌면 바로 상태를 보냄

    def goal(self):
        if self.state != 'running':
            return None
        st = PLAN[self.i][1]
        return TABLE_SPOTS[self.table_id(self.table)] if st == 'table' else SPOTS.get(st)

    def tick_move(self):
        dt = 0.05
        if self.state == 'running':
            it, st = PLAN[self.i]
            if MERGE and not self.merged_seen and math.hypot(self.x - MERGED_TABLE['x'], self.y - MERGED_TABLE['y']) < 1.5:
                self.merged_seen = True                       # 라이다로 붙은 모양을 봄 → 지도 고치고 길 바꿈
                OBJECTS[1:] = [MERGED_TABLE]
                self.message = '식탁 두 개가 붙어 있습니다 — 하나(1번)로 보고 차립니다'
                self.speak('식탁 두 개가 붙어 있어요. 하나로 보고 1번 식탁에 차릴게요')
                self.tick_status()
            g = self.goal()
            done = False
            if g is None:                       # 집기·놓기: 제자리에서 잠깐
                self.wait -= dt
                done = self.wait <= 0
            else:                               # 이동: 돌고 → 곧게 가고 → 자리 방향으로 돎
                dx, dy = g[0] - self.x, g[1] - self.y
                d = math.hypot(dx, dy)
                want = math.atan2(dy, dx) if d > 0.03 else g[2]
                err = math.atan2(math.sin(want - self.yaw), math.cos(want - self.yaw))
                if abs(err) > 0.03:
                    self.yaw += max(-TURN * dt, min(TURN * dt, err))
                elif d > 0.03:
                    step = min(SPEED * dt, d)
                    self.x += step * math.cos(self.yaw)
                    self.y += step * math.sin(self.yaw)
                else:
                    done = True
            if done:
                if st == 'place':
                    self.speak({'plate': '접시를', 'cup': '컵을', 'spoon': '숟가락을', 'chopsticks': '젓가락을'}[it] + ' 놓았습니다')
                self.i += 1
                self.wait = 1.5
                if self.i >= len(PLAN):
                    self.state = 'done'
                    self.speak('세팅을 마쳤습니다')
        if self.nav and self.state != 'running':
            g = self.nav
            dx, dy = g[0] - self.x, g[1] - self.y
            d = math.hypot(dx, dy)
            want = math.atan2(dy, dx) if d > 0.03 else g[2]
            err = math.atan2(math.sin(want - self.yaw), math.cos(want - self.yaw))
            if abs(err) > 0.03:
                self.yaw += max(-TURN * dt, min(TURN * dt, err))
            elif d > 0.03:
                step = min(SPEED * dt, d)
                self.x += step * math.cos(self.yaw); self.y += step * math.sin(self.yaw)
            else:
                self.get_logger().info('goal reached %.2f %.2f %.2f' % (self.x, self.y, self.yaw))
                self.nav = None
        o = Odometry()
        o.header.stamp = self.get_clock().now().to_msg()
        o.header.frame_id, o.child_frame_id = 'odom', 'base_link'
        ox, oy, oyaw = ODOM_IN_HOME            # home 자세 → odom 자세
        dx, dy, c, s_ = self.x - ox, self.y - oy, math.cos(-oyaw), math.sin(-oyaw)
        o.pose.pose.position.x, o.pose.pose.position.y = c * dx - s_ * dy, s_ * dx + c * dy
        yo = self.yaw - oyaw
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yo / 2), math.cos(yo / 2)
        self.p_odom.publish(o)

    def tick_scan(self):
        s = LaserScan()
        s.header.stamp = self.get_clock().now().to_msg()
        s.header.frame_id = 'laser_link'
        s.angle_min, s.angle_max = -math.radians(110), math.radians(110)
        n = 248
        s.angle_increment = (s.angle_max - s.angle_min) / (n - 1)
        s.range_min, s.range_max = 0.1, 12.0
        s.ranges = [(lambda r: r if r < 12.0 else 0.0)(ray(self.x, self.y, self.yaw + s.angle_min + k * s.angle_increment)) for k in range(n)]
        self.p_scan.publish(s)

    def tick_status(self):
        import time
        self.seq += 1
        n_done = sum(1 for k in range(min(self.i, len(PLAN))) if PLAN[k][1] == 'place') if self.state != 'idle' else 0
        if self.state == 'done':
            n_done = len(ITEMS)
        d = {'state': self.state, 'step': '', 'item': '', 'result': '', 'message': self.message,
             'order': self.order, 'table': self.table, 'people': self.people,
             'done': ITEMS[:n_done], 'failed': [], 'left': ITEMS[n_done:] if self.state != 'idle' else [],
             'error': '', 'rejected': self.rejected, 'seq': self.seq, 't': time.time(),
             'table_assign': {'needed': any(o.get('number') is None for o in OBJECTS if o['kind'] == 'table'),
                              'default': any(o.get('number_by') in ('auto', 'default') for o in OBJECTS if o['kind'] == 'table')}}  # 실행기 60affca 형식
        if self.state == 'running':
            it, st = PLAN[self.i]
            d.update(step=st, item=it)
        self.p_status.publish(String(data=json.dumps(d, ensure_ascii=False)))
        g = self.goal()
        scene = {'frame': 'home', 'home': {'x': 0, 'y': 0, 'yaw': 0}, 'robot': {'x': self.x, 'y': self.y, 'yaw': self.yaw},
                 'furniture': OBJECTS, 'goal': None, 'path': [], 'seq': self.seq, 't': time.time()}
        if g:
            scene['goal'] = {'name': PLAN[self.i][1], 'x': g[0], 'y': g[1], 'yaw': g[2]}
            scene['path'] = [[self.x, self.y], [g[0], g[1]]]
        self.p_scene.publish(String(data=json.dumps(scene, ensure_ascii=False)))


rclpy.init()
try:
    rclpy.spin(FakeLimo())
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
