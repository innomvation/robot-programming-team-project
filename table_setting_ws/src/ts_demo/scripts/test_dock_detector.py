#!/usr/bin/env python3
"""ts_dock_detector 시험 (11/26 실물 도킹 실패 두 가지를 실물 없이 다시 만듦).

  python3 test_dock_detector.py            # 오프라인: 옆 거리 측정·합치기 (ROS 안 띄움, 1 초)
  python3 test_dock_detector.py ros        # + 노드 발행 빈도: 지금 노드와 예전 노드 (git 의 7fbefdc) 를 같은 부하에서 비교 (~1 분)

오프라인 (실물 로그 11/26 19:00:52~58 꼴):
  1) 상자 가구를 라이다로 쏜 점에서 measure() 가 옆면 옆 거리·방향을 맞게 잼
  2) 처음엔 바깥선만 (+16 cm, 치우침) -> 옆면이 보이면 바로 옆면 값 (+3.5 cm) 으로
  3) 옆면 점이 0 이 되고 바깥선만 +13.5 cm 일 때: 예전 (최근 10 장 중앙값) 은 +13.5 로 튐, 지금은 옆면 값을 붙듦
  4) 옆면이 hold_s 넘게 없으면 바깥선 쪽으로 slew 만큼만 옮김 (한 장에 1 cm 안)
노드 (ros):
  /scan 10 Hz (상자를 쏜 점) + /tf (ekf 30 Hz, 팔 관절처럼 다른 /tf 300 Hz) 를 내고, 노드를 CPU 한 개에 바쁜 프로세스 2 개와 묶어
  Jetson 부하를 흉내 낸다. /detected_dock_pose 빈도가 스캔 빈도와 같고, 발행 시각 나이 (도킹 서버가 1.0 s 와 견줌) 가 0.3 s 안이어야 함.
  (이 PC 는 Jetson 보다 코어가 몇 배 빨라 예전 노드도 1 s 는 안 넘는다. 예전은 나이 0.4~0.6 s, 지금은 0.05 s 꼴로 비교한다.)
"""
import math
import os
import random
import subprocess
import sys
import tempfile
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
NAV2 = os.path.join(HERE, '..', 'nav2')
sys.path.insert(0, NAV2)
import ts_dock_detector as dd  # noqa: E402

OFF = 0.03 + 0.11              # gap + 반폭
TRUE_SHIFT = 0.035             # 실제 옆면이 예상 옆면 줄보다 가구 쪽으로 3.5 cm
BOX = (-0.6, 0.6, OFF + TRUE_SHIFT, OFF + TRUE_SHIFT + 0.5)   # 가구 x0, x1, y0 (옆면), y1 (odom, 예상 주차 자리 = 원점, 방향 0)


def raycast(lx, ly, lh, n=450, box=BOX, yaw_box=0.0, drop_side=False, noise=0.005, rng=None):
    """라이다 (lx, ly, lh) 에서 상자로 n 줄 쏨. 돌려줌: 거리 배열 (안 맞으면 inf), 각도 배열 (라이다 틀)."""
    x0, x1, y0, y1 = box
    c, s = math.cos(yaw_box), math.sin(yaw_box)
    cx = (x0 + x1) / 2.0
    pts = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    pts = [(cx + (px - cx) * c - (py - y0) * s, y0 + (px - cx) * s + (py - y0) * c) for px, py in pts]   # 옆면 가운데를 축으로 기울임
    edges = [(pts[i], pts[(i + 1) % 4], i == 0) for i in range(4)]       # i == 0: 옆면 (y0)
    a = -math.pi + 2 * math.pi * np.arange(n) / n
    dx, dy = np.cos(a + lh), np.sin(a + lh)
    r = np.full(n, np.inf)
    for (ax, ay), (bx, by), side in edges:
        if side and drop_side:
            continue
        ex_, ey_ = bx - ax, by - ay
        den = dx * ey_ - dy * ex_
        with np.errstate(divide='ignore', invalid='ignore'):
            t = ((ax - lx) * ey_ - (ay - ly) * ex_) / den
            u = ((ax - lx) * dy - (ay - ly) * dx) / den
        hit = (np.abs(den) > 1e-9) & (t > 0) & (u >= 0) & (u <= 1)
        r = np.where(hit & (t < r), t, r)
    if rng is not None:
        r = r + rng.normal(0, noise, n)
    return r, a


def world_points(lx, ly, lh, **kw):
    r, a = raycast(lx, ly, lh, **kw)
    ok = np.isfinite(r) & (r < 3.0)
    return lx + r[ok] * np.cos(a[ok] + lh), ly + r[ok] * np.sin(a[ok] + lh)


def old_shift(hist, z):
    """예전 노드: 바깥선 (옆면 점 포함) 하위 5 % 의 최근 10 장 중앙값 (옆면 따로 안 봄)."""
    if z is not None:
        hist[:] = (hist + [z])[-10:]
    return float(np.median(hist)) if hist else None


def test_offline():
    fails = []
    rng = np.random.default_rng(0)
    # 1) measure: 상자 옆면 3.5 cm, 기울기 2°, 로봇은 주차 자리 0.3 m 뒤
    wx, wy = world_points(-0.3 + 0.1, 0.0, 0.0, yaw_box=math.radians(2.0), rng=rng)
    z = dd.measure(wx, wy, (0.0, 0.0, 0.0))
    ok = z['z_side'] is not None and abs(z['z_side'] - TRUE_SHIFT) < 0.01 and z['dyaw'] is not None and abs(math.degrees(z['dyaw']) - 2.0) < 0.7
    print('1) measure: 옆면 %s cm (참 %.1f), 방향 %s° (참 2.0), 옆면 점 %d, 바깥선 점 %d  %s' % (
        '-' if z['z_side'] is None else '%.1f' % (100 * z['z_side']), 100 * TRUE_SHIFT,
        '-' if z['dyaw'] is None else '%.1f' % math.degrees(z['dyaw']), z['n_side'], z['n_out'], 'OK' if ok else 'FAIL'))
    if not ok:
        fails.append('measure')
    t0 = time.perf_counter()
    for _ in range(200):
        dd.measure(wx, wy, (0.0, 0.0, 0.0))
    ms = (time.perf_counter() - t0) / 200 * 1e3
    print('   measure 한 장 %.2f ms (이 PC, 점 %d 개) -> 스캔 계산은 1 Hz 의 원인이 아님' % (ms, len(wx)))

    # 2)~4) 실물 로그 꼴: 10 Hz, 0~1 s 바깥선만 +16 cm, 1~5 s 옆면 3.5 cm (바깥선도 옆면 근처), 5 s~ 옆면 0 + 바깥선 +13.5 cm
    f = dd.LateralFilter()
    hist, rows = [], []
    for k in range(120):
        t = k * 0.1
        if t < 1.0:
            zs, zo = None, 0.16 + rng.normal(0, 0.01)
        elif t < 5.0:
            zs = TRUE_SHIFT + rng.normal(0, 0.008)
            zo = zs - abs(rng.normal(0, 0.008))
        else:
            zs, zo = None, 0.135 + rng.normal(0, 0.01)
        rows.append((t, f.update(t, zs, zo), old_shift(hist, zo), f.mode))
    x = {round(t, 1): (v, o, m) for t, v, o, m in rows}
    print('   시각   지금   (상태)        예전 (10 장 중앙값)')
    for t in (0.5, 1.0, 1.1, 3.0, 4.9, 5.5, 6.3, 7.9, 8.5, 11.9):
        v, o, m = x[t]
        print('   %4.1f s %+5.1f cm (%s)  %+5.1f cm' % (t, 100 * v, m, 100 * o))
    c2 = abs(x[1.1][0] - TRUE_SHIFT) < 0.015
    print('2) 옆면이 보이자 바로 옆면 값으로: %+.1f cm  %s' % (100 * x[1.1][0], 'OK' if c2 else 'FAIL'))
    hold = [v for t, v, _, _ in rows if 5.0 <= t <= 8.0]
    old = [o for t, _, o, _ in rows if 5.0 <= t <= 8.0]
    c3 = max(abs(v - TRUE_SHIFT) for v in hold) < 0.01
    print('3) 옆면 사라진 뒤 3 s: 지금 최대 어긋남 %.1f cm, 예전 최대 %.1f cm  %s' % (
        100 * max(abs(v - TRUE_SHIFT) for v in hold), 100 * max(abs(o - TRUE_SHIFT) for o in old), 'OK' if c3 else 'FAIL'))
    steps = [abs(rows[i][1] - rows[i - 1][1]) for i in range(len(rows)) if rows[i][0] > 1.15]
    c4 = max(steps) < 0.01
    print('4) 옆면을 본 뒤 한 장 최대 변화 %.1f cm (예전 최대 %.1f cm)  %s' % (
        100 * max(steps), 100 * max(abs(rows[i][2] - rows[i - 1][2]) for i in range(1, len(rows)) if rows[i][0] > 1.15), 'OK' if c4 else 'FAIL'))
    for name, c in (('side_snap', c2), ('hold', c3), ('no_jump', c4)):
        if not c:
            fails.append(name)
    # 5) 옆면 측정 한 장이 튀어도 (12 cm) 버림
    f = dd.LateralFilter()
    for k in range(20):
        f.update(k * 0.1, TRUE_SHIFT, None)
    v = f.update(2.0, 0.12, None)
    c5 = abs(v - TRUE_SHIFT) < 0.005
    print('5) 옆면 측정 한 장이 +12 cm 로 튐: %+.1f cm  %s' % (100 * v, 'OK' if c5 else 'FAIL'))
    if not c5:
        fails.append('side_outlier')
    return fails


def load_old(rev='624f7b1'):
    """예전 ts_dock_detector (예상 줄 ±6 cm 띠·바깥선 -6 cm 에서 잘림) 를 git 에서 꺼내 불러옴."""
    import importlib.util
    root = subprocess.run(['git', 'rev-parse', '--show-toplevel'], cwd=HERE, capture_output=True, text=True).stdout.strip()
    src = subprocess.run(['git', 'show', '%s:table_setting_ws/src/ts_demo/nav2/ts_dock_detector.py' % rev], cwd=root,
                         capture_output=True, text=True).stdout
    fp = tempfile.NamedTemporaryFile('w', suffix='_old_dd.py', delete=False)
    fp.write(src)
    fp.close()
    spec = importlib.util.spec_from_file_location('old_dd', fp.name)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    os.unlink(fp.name)
    return mod


def test_registration_error():
    """11/26 밤 실물 (옆면 점 0, 바깥선만 +6.8 / +11 cm): 등록 식기함 (0.6 x 0.4 m, 긴 면 가운데 주차) 이 옆 -15 ~ +15 cm·방향 ±5° 틀림.
    예상 주차 자리 = 원점 (등록값). 실제 옆면은 예상 옆면 줄에서 err 만큼 가구 쪽 (+), 옆면 가운데를 축으로 dyaw 기욺.
    로봇은 실제 옆면을 따라 대기 자리 (-1.0 m) 에서 주차 자리까지 오며 잰다. 0.6 m 부터는 옆면을 찾아야 하고, 찾은 값은 옆 1.5 cm·방향 1.5° 안이어야 함."""
    old = load_old()
    rng = np.random.default_rng(1)
    fails = []
    for kind, L, D in (('식기함', 0.6, 0.4), ('식탁', 0.65, 0.61)):
        fails += _registration_case(old, rng, kind, L, D)
    print('   %s' % ('OK' if not fails else 'FAIL ' + ', '.join(fails[:6])))
    return fails


def _registration_case(old, rng, kind, L, D, beams=250):
    """실물 라이다는 한 바퀴 250 줄 (0.88°, bag dockdiag_1126). 식탁도 실물 bag 에서 라이다 높이에 63 cm 곧은 옆면 (1.5 cm 간격) 이 보임."""
    fails = []
    print('6) 등록 %s (%.2f x %.2f m, 긴 면 가운데 주차) 이 틀림, 라이다 %d 줄 (열: 로봇 앞뒤 -1.0, -0.6, -0.3, 0.0 m; 칸: 옆면 점 / 잰 옆 cm, 참 = err)' % (kind, L, D, beams))
    for err in (-0.15, -0.10, -0.05, 0.0, 0.10, 0.15):
        for dyaw in (-5.0, 0.0, 5.0):
            y0 = OFF + err
            box = (-L / 2, L / 2, y0, y0 + D)
            cells_o, cells_n = [], []
            for a in (-1.0, -0.6, -0.3, 0.0):
                h = math.radians(dyaw)
                rx, ry = a * math.cos(h), err + a * math.sin(h)        # 실제 주차 줄 위
                wx, wy = world_points(rx + 0.1 * math.cos(h), ry + 0.1 * math.sin(h), h, n=beams, box=box, yaw_box=h, rng=rng)
                zo = old.measure(wx, wy, (0.0, 0.0, 0.0))
                zn = dd.measure(wx, wy, (0.0, 0.0, 0.0))
                ov = zo['z_side'] if zo['z_side'] is not None else zo['z_out']
                cells_o.append('%3d/%s' % (zo['n_side'], '  -  ' if ov is None else '%+5.1f' % (100 * ov)))
                cells_n.append('%3d/%s' % (zn['n_side'], '  -  ' if zn['z_side'] is None else '%+5.1f' % (100 * zn['z_side'])))
                if zn['z_side'] is None:                   # 대기 자리 (1 m) 에선 옆면이 빛과 거의 나란해 점이 적을 수 있음 -> 0.6 m 부터는 꼭
                    good = a <= -1.0
                else:
                    good = abs(zn['z_side'] - err) < 0.015 and abs(math.degrees(zn['dyaw']) - dyaw) < 1.5
                if not good:
                    fails.append('%s 등록 %+.0f cm %+.0f° 앞뒤 %.1f' % (kind, 100 * err, dyaw, a))
            print('   err %+5.1f cm %+3.0f°  예전 %s\n                    지금 %s' % (100 * err, dyaw, '  '.join(cells_o), '  '.join(cells_n)))
    return fails


# ---------------------------------------------------------------- ROS: 발행 빈도
FEEDER = r'''
import math, sys, time, threading
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, TransformStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
sys.path.insert(0, sys.argv[1])
import test_dock_detector as T

DUR = float(sys.argv[2])
TF_HZ = float(sys.argv[3])
import os
SIDE = float(os.environ.get('DOCK_SIDE_ERR', 'nan'))          # 실제 옆면이 예상 줄에서 가구 쪽으로 (등록 오차 흉내)
DROP = os.environ.get('DOCK_DROP_SIDE') == '1'                # 옆면이 안 보임
BOX_S = T.BOX if SIDE != SIDE else (-0.3, 0.3, T.OFF + SIDE, T.OFF + SIDE + 0.4)
FOLLOW = os.environ.get('DOCK_FOLLOW_CMD') == '1'             # 로봇이 /ts/nav2/cmd_vel 을 실물 LIMO 꼴로 따라 움직임 (맞추기 시험)
IDLE = os.environ.get('DOCK_IDLE') == '1'                     # 도킹 안 함 (자리·도킹 목표 없음): 쉬는 동안 CPU 시험
E0 = [float(v) for v in os.environ.get('DOCK_START', '-1.0,0.0,0.0').split(',')]
R = [E0[0], E0[1], math.radians(E0[2])]
CMD = [0.0, 0.0]
first = []
status = []
rclpy.init()
n = Node('dock_feeder')
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
tfp = n.create_publisher(TFMessage, '/tf', 100)
tfs = n.create_publisher(TFMessage, '/tf_static', latched)
scp = n.create_publisher(LaserScan, '/scan', 10)
exp = n.create_publisher(PoseStamped, '/ts/dock/expected', latched)
ph = n.create_publisher(String, '/ts/phase', latched)
stamps = []
def on_pose(m):
    now = time.time()
    if not first:
        first.append((now - T0, R[0], R[1], math.degrees(R[2])))
    stamps.append((now, now - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9), m.pose.position.y))
n.create_subscription(PoseStamped, '/detected_dock_pose', on_pose, 10)
n.create_subscription(String, '/ts/dock/detector_status', lambda m: status.append((time.time(), m.data)), latched)
from geometry_msgs.msg import Twist
from action_msgs.msg import GoalStatusArray, GoalStatus
def on_cmd(m):
    CMD[0], CMD[1] = m.linear.x, m.angular.z
n.create_subscription(Twist, '/ts/nav2/cmd_vel', on_cmd, 10)
stp = n.create_publisher(GoalStatusArray, '/dock_robot/_action/status', latched)

def tf(parent, child, x, y, h, st):
    t = TransformStamped()
    t.header.stamp, t.header.frame_id, t.child_frame_id = st, parent, child
    t.transform.translation.x, t.transform.translation.y = x, y
    t.transform.rotation.z, t.transform.rotation.w = math.sin(h / 2), math.cos(h / 2)
    return t

st = n.get_clock().now().to_msg()
tfs.publish(TFMessage(transforms=[tf('base_link', 'laser_link', 0.10, 0.0, 0.0, st)]))
ph.publish(String(data='drive'))
if not IDLE:
    e = PoseStamped(); e.header.frame_id = 'odom'; e.pose.orientation.w = 1.0
    exp.publish(e)
    gs = GoalStatus(); gs.status = GoalStatus.STATUS_EXECUTING           # 도킹 서버가 DockRobot 을 하는 중
    stp.publish(GoalStatusArray(status_list=[gs]))
T0 = time.time()
hist = []
def pose(t):
    if FOLLOW:
        return R[0], R[1]
    return (-1.0 + 0.1 * (t - T0), 0.0)            # 대기 자리에서 0.1 m/s 로 옆면 따라 들어감
stop = False
def ekf():                                          # odom->base_link 30 Hz
    last = time.time()
    while not stop:
        now = time.time()
        if FOLLOW:
            v, w = CMD
            if abs(v) > 0.01:                       # 실물 LIMO (test_dock_approach.limo): 움직이며 도는 호는 덜 돎
                v, w = math.copysign(max(abs(v), 0.085), v), 0.25 * w
            dt = now - last
            R[0] += v * dt * math.cos(R[2]); R[1] += v * dt * math.sin(R[2]); R[2] += w * dt
        last = now
        x, y = pose(now)
        hist.append((now, x, y, R[2] if FOLLOW else 0.0))
        tfp.publish(TFMessage(transforms=[tf('odom', 'base_link', x, y, R[2] if FOLLOW else 0.0, n.get_clock().now().to_msg())]))
        time.sleep(1 / 30.0)
def arm():                                          # 다른 /tf 300 Hz (팔 관절·map->odom 처럼, 이 노드엔 쓸모없지만 받아야 함)
    while not stop:
        st = n.get_clock().now().to_msg()
        tfp.publish(TFMessage(transforms=[tf('base_link', 'arm_l%d' % i, 0.0, 0.0, 0.1 * i, st) for i in range(6)]))
        time.sleep(1.0 / TF_HZ)
def lidar():                                        # /scan 10 Hz, 시각 = 지금
    k = 0
    while not stop:
        x, y = pose(time.time())
        hh = R[2] if FOLLOW else 0.0
        r, a = T.raycast(x + 0.10 * math.cos(hh), y + 0.10 * math.sin(hh), hh, rng=np.random.default_rng(k), box=BOX_S, drop_side=DROP)
        m = LaserScan()
        m.header.stamp, m.header.frame_id = n.get_clock().now().to_msg(), 'laser_link'
        m.angle_min, m.angle_increment, m.range_min, m.range_max = float(a[0]), float(a[1] - a[0]), 0.05, 12.0
        m.ranges = [float(v) for v in r]
        scp.publish(m)
        k += 1
        time.sleep(0.1)
for f in (ekf, arm, lidar):
    threading.Thread(target=f, daemon=True).start()
ex = rclpy.executors.SingleThreadedExecutor(); ex.add_node(n)
while time.time() - T0 < DUR:
    ex.spin_once(timeout_sec=0.05)
stop = True
if first:
    print('ALIGN %.2f %.4f %.4f %.2f' % first[0])
ab = [x for x in status if x[1].startswith('abort')]
print('SCENE %.3f %.3f %s' % (pose(stamps[-1][0])[0] if stamps else -9, pose(ab[0][0])[0] if ab else -9,
                              (ab[0][1] if ab else '-').replace(' ', '_')))
print('LASTY %.3f' % (stamps[-1][2] if stamps else -9))
s = [x for x in stamps if x[0] - T0 > 2.0]          # 처음 2 s (뜨는 중) 뺌
if len(s) < 2:
    print('RESULT 0 0 0 0'); sys.exit()
ts = [x[0] for x in s]
gaps = np.diff(ts)
print('RESULT %.2f %.3f %.3f %d' % ((len(ts) - 1) / (ts[-1] - ts[0]), max(x[1] for x in s), float(gaps.max()), int(sum(x[1] > 1.0 for x in s))))
'''


def proc_cpu(pid):
    with open('/proc/%d/stat' % pid) as f:
        v = f.read().split(')')[1].split()
    return (int(v[11]) + int(v[12])) / os.sysconf('SC_CLK_TCK')


def run_node(script, dur, load_cpu, hogs_n=2, tf_hz=300, extra_env=None, want='RESULT', args=(), cpu=None):
    env = dict(os.environ, ROS_DOMAIN_ID=str(random.randint(150, 230)), ROS_LOCALHOST_ONLY='1', PYTHONUNBUFFERED='1', **(extra_env or {}))
    env.pop('ROS_AUTOMATIC_DISCOVERY_RANGE', None)
    hogs = []
    pin = ['taskset', '-c', str(load_cpu)] if load_cpu is not None else []
    if load_cpu is not None:                         # 노드와 같은 CPU 에 바쁜 프로세스 2 개 = 노드는 CPU 1/3 (load 17 / 6 코어 ≈ 3 배 붐빔)
        hogs = [subprocess.Popen(pin + ['python3', '-c', 'while True: pass']) for _ in range(hogs_n)]
    det = subprocess.Popen(pin + ['python3', script] + (['--ros-args'] + [x for a in args for x in ('-p', a)] if args else []), env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    with tempfile.NamedTemporaryFile('w', suffix='.py', delete=False) as fp:
        fp.write(FEEDER)
    try:
        if cpu is not None:
            time.sleep(4.0)                          # 뜨는 동안 뺌
            c0, t0 = proc_cpu(det.pid), time.time()
        out = subprocess.run(['python3', fp.name, HERE, str(dur), str(tf_hz)], env=env, capture_output=True, text=True, timeout=dur + 60).stdout
        if cpu is not None:
            cpu.append(100.0 * (proc_cpu(det.pid) - c0) / (time.time() - t0))
    finally:
        det.terminate()
        for h in hogs:
            h.kill()
        try:
            log = det.communicate(timeout=10)[0]
        except subprocess.TimeoutExpired:
            det.kill()
            log = det.communicate()[0]
        os.unlink(fp.name)
    if want != 'RESULT':
        return out, log
    line = [l for l in out.splitlines() if l.startswith('RESULT')]
    if not line:
        print(out[-2000:])
        return None, log
    hz, age, gap, n_old = line[0].split()[1:]
    return (float(hz), float(age), float(gap), int(n_old)), log


def test_ros(dur=20.0):
    fails = []
    root = subprocess.run(['git', 'rev-parse', '--show-toplevel'], cwd=HERE, capture_output=True, text=True).stdout.strip()
    old = tempfile.NamedTemporaryFile('w', suffix='_old_dock_detector.py', delete=False)
    old.write(subprocess.run(['git', 'show', '7fbefdc:table_setting_ws/src/ts_demo/nav2/ts_dock_detector.py'], cwd=root,
                             capture_output=True, text=True).stdout)
    old.close()
    cpu = max(0, (os.cpu_count() or 2) - 1)
    for name, script in (('예전 (7fbefdc)', old.name), ('지금', os.path.join(NAV2, 'ts_dock_detector.py'))):
        for load in (None, cpu):
            r, log = run_node(script, dur, load, args=() if name.startswith('예전') else ('align_before_dock:=false',))
            tag = '%s, %s' % (name, 'CPU 1/3 부하' if load is not None else '부하 없음')
            if r is None:
                print('노드 %s: 결과 없음\n%s' % (tag, log[-1500:]))
                fails.append(tag)
                continue
            hz, age, gap, n_old = r
            print('노드 %-22s: 발행 %.1f Hz (스캔 10 Hz), 발행 시각 최대 나이 %.2f s, 최대 간격 %.2f s, 1.0 s 넘은 장 %d' % (tag, hz, age, gap, n_old))
            if name == '지금' and not (hz > 8.5 and n_old == 0 and gap < 0.5 and age < 0.3):
                fails.append(tag)
                print(log[-1500:])
    os.unlink(old.name)
    return fails


def test_ros_scenes(dur=14.0):
    """노드: 등록이 +11 cm 틀려도 옆면을 찾아 끝까지 내고, 옆면이 안 보이고 바깥선만 +11 cm 면 판 끝 0.6 m 앞에서 멈춘다."""
    fails = []
    script = os.path.join(NAV2, 'ts_dock_detector.py')
    out, log = run_node(script, dur, None, extra_env={'DOCK_SIDE_ERR': '0.11'}, want='SCENE', args=('align_before_dock:=false',))
    sc = [l.split() for l in out.splitlines() if l.startswith('SCENE')][0]
    ly = float([l.split()[1] for l in out.splitlines() if l.startswith('LASTY')][0])
    ok = sc[3] == '-' and float(sc[1]) > 0.2 and abs(ly - 0.11) < 0.015
    print('노드 등록 +11 cm (옆면 보임): 마지막 발행 때 로봇 앞뒤 %+.2f m, 낸 옆 %+.1f cm (참 +11), 멈춤 %s  %s' % (
        float(sc[1]), 100 * ly, sc[3], 'OK' if ok else 'FAIL'))
    if not ok:
        fails.append('ros 등록 +11')
        print(log[-1500:])
    out, log = run_node(script, dur, None, extra_env={'DOCK_SIDE_ERR': '0.11', 'DOCK_DROP_SIDE': '1'}, want='SCENE', args=('align_before_dock:=false',))
    sc = [l.split() for l in out.splitlines() if l.startswith('SCENE')][0]
    ok = sc[3].startswith('abort') and -0.62 < float(sc[2]) < -0.40
    print('노드 등록 +11 cm (옆면 안 보임): 멈춘 때 로봇 앞뒤 %+.2f m (판 끝 -0.30, 몸 앞 +0.17), 까닭 %s  %s' % (
        float(sc[2]), sc[3][:60].replace('_', ' '), 'OK' if ok else 'FAIL'))
    if not ok:
        fails.append('ros 옆면 없음 멈춤')
        print(log[-1500:])
    return fails


def test_ros_align(dur=40.0):
    """노드 맞추기: 실물 20:32 꼴 (대기 자리 옆 -6 cm·방향 -9°, 실제 옆면은 등록보다 가구 쪽 +11 cm = 옆 17 cm 어긋남) 에서
    로봇이 /ts/nav2/cmd_vel 을 실물 LIMO 꼴로 따라 움직일 때, 자리를 처음 낼 때 로봇이 잰 옆면과 나란하고 (1.5°) 옆이 맞고 (1.5 cm)
    곧은 들어감 시작점 (주차 자리 0.5~0.6 m 앞) 에 서 있어야 함."""
    fails = []
    script = os.path.join(NAV2, 'ts_dock_detector.py')
    for start in ('-1.0,-0.06,-9.0', '-1.0,0.15,5.0', '-1.0,0.11,0.0'):
        out, log = run_node(script, dur, None, extra_env={'DOCK_SIDE_ERR': '0.11', 'DOCK_FOLLOW_CMD': '1', 'DOCK_START': start}, want='SCENE')
        al = [l.split() for l in out.splitlines() if l.startswith('ALIGN')]
        if not al:
            print('노드 맞추기 (출발 %s): 자리를 한 번도 안 냄  FAIL' % start)
            print(log[-2500:])
            fails.append('ros 맞추기 %s' % start)
            continue
        t, x, y, hd = (float(v) for v in al[0][1:])
        ok = abs(y - 0.11) < 0.015 and abs(hd) < 1.5 and -0.63 < x < -0.45
        print('노드 맞추기 (출발 앞뒤·옆·방향 %s): %.1f s 뒤 자리 냄, 그때 로봇 앞뒤 %+.2f m, 옆 %+.1f cm (참 +11.0), 방향 %+.1f°  %s' % (
            start, t, x, 100 * y, hd, 'OK' if ok else 'FAIL'))
        if not ok:
            fails.append('ros 맞추기 %s' % start)
            print(log[-2500:])
    return fails


def test_cpu(dur=20.0):
    """쉬는 동안 (도킹 안 함) CPU: /tf 300 Hz (6 개씩) + 30 Hz, /scan 10 Hz 를 받으며. 예전 (116d73b) 대 지금."""
    root = subprocess.run(['git', 'rev-parse', '--show-toplevel'], cwd=HERE, capture_output=True, text=True).stdout.strip()
    old = tempfile.NamedTemporaryFile('w', suffix='_old_dock_detector.py', delete=False)
    old.write(subprocess.run(['git', 'show', '116d73b:table_setting_ws/src/ts_demo/nav2/ts_dock_detector.py'], cwd=root,
                             capture_output=True, text=True).stdout)
    old.close()
    res = {}
    for name, script in (('예전 (116d73b)', old.name), ('지금', os.path.join(NAV2, 'ts_dock_detector.py'))):
        c = []
        run_node(script, dur, None, extra_env={'DOCK_IDLE': '1'}, want='SCENE', cpu=c)
        res[name] = c[0] if c else -1
        print('쉬는 동안 CPU %-14s: %.1f %% (한 코어 기준, 이 PC)' % (name, res[name]))
    os.unlink(old.name)
    return [] if res['지금'] < 0.5 * res['예전 (116d73b)'] else ['쉬는 동안 CPU']


if __name__ == '__main__':
    fails = test_offline()
    fails += test_registration_error()
    if len(sys.argv) > 1 and sys.argv[1] == 'ros':
        fails += test_ros()
        fails += test_ros_scenes()
        fails += test_ros_align()
        fails += test_cpu()
    print('\n결과: %s' % ('모두 통과' if not fails else '실패 ' + ', '.join(fails)))
    sys.exit(1 if fails else 0)
