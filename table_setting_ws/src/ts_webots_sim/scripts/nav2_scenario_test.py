#!/usr/bin/env python3
"""[시뮬 전용] Nav2 도킹 시나리오 시험 (11/24~25): Nav2 도킹으로 식기함 네 면 -> 식탁 자리 1·2 를 차례로. 가구는 LIMO 왼편, 간격 3 cm.
설 수 없는 면 (주차 자리·대기 자리가 전역 지도에서 막힘) 은 건너뜀. 판이 끝나면 가짜 실행기를 끝내 다음 판으로.
  ROS_DOMAIN_ID=79 python3 nav2_scenario_test.py --log ~/webots_demo_i2.log [--now] [--n 1] [--only 식탁]
순서 (자리마다): 대기 자리까지 NavigateToPose (bt/navigate_staging.xml) -> 위치 안정 기다림 -> /ts/dock/expected 알림 -> DockRobot
(대기 자리 주행 없이) -> 앞으로 곧게 빠짐 (후진 없음, 11/25 리드).
대기 자리는 위치까지 곧게 간 뒤 제자리 회전 (Spin) 으로 방향을 맞춘다. 식탁 자리 2 는 자리 1 에서 줄을 따라 앞으로. 시뮬 참값 (/ts/sim/truth) 으로 주차 자리를 계산하고 결과를 잰다. 시뮬 진행 스크립트는 APPROACH_HOLD_S=900 으로
(여섯 자리에 5 분 넘게 걸림) 띄우고, Nav2 는 nav2_demo.launch.py with_docking:=true.
"""
import argparse, json, math, os, re, signal, time
import rclpy
import tf2_ros
from rclpy.time import Time
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import DockRobot, UndockRobot, NavigateToPose, Spin, BackUp, DriveOnHeading

SIZE = {'holder': (0.60, 0.40), 'table': (0.65, 0.61)}   # (yaw 방향 길이, 가로)
LIMO_HALF_W, GAP, STAGE = 0.11, 0.03, 1.0


class T(Node):
    def __init__(self):
        super().__init__('scenario_test')
        self.truth = None
        self.cm = None
        self.create_subscription(String, '/ts/sim/truth', lambda m: setattr(self, 'truth', json.loads(m.data)), 10)
        q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', lambda m: setattr(self, 'cm', m), q)
        self.ac = ActionClient(self, DockRobot, 'dock_robot')
        self.uac = ActionClient(self, UndockRobot, 'undock_robot')
        self.nac = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.sac = ActionClient(self, Spin, 'spin')
        self.bac = ActionClient(self, BackUp, 'backup')
        self.fac = ActionClient(self, DriveOnHeading, 'drive_on_heading')
        self.odom = None
        self.create_subscription(Odometry, '/odometry/filtered', lambda m: setattr(self, 'odom', m), 20)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel_nav', 10)   # Nav2 정지 구역 (collision_monitor) 이 받는 곳
        self.exp_pub = self.create_publisher(PoseStamped, '/ts/dock/expected', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.buf = tf2_ros.Buffer(); tf2_ros.TransformListener(self.buf, self)

    def cost(self, x, y):
        m = self.cm
        if m is None:
            return 0
        i = m.info
        gx, gy = int((x - i.origin.position.x) / i.resolution), int((y - i.origin.position.y) / i.resolution)
        if not (0 <= gx < i.width and 0 <= gy < i.height):
            return 100
        return m.data[gy * i.width + gx]


def sides(f, size):
    """가구 (x,y,yaw) 의 네 옆면 주차 자리. [(이름, x, y, LIMO yaw, 바깥 방향)]. 가구가 LIMO 왼편."""
    x, y, yaw = f
    u = (math.cos(yaw), math.sin(yaw)); n = (-u[1], u[0])
    out = []
    for name, m, half in (('긴+', n, size[1] / 2), ('긴-', (-n[0], -n[1]), size[1] / 2),
                          ('짧+', u, size[0] / 2), ('짧-', (-u[0], -u[1]), size[0] / 2)):
        d = half + GAP + LIMO_HALF_W
        h = math.atan2(m[1], m[0]) + math.pi / 2          # 왼쪽 = -m (가구 쪽)
        out.append((name, x + m[0] * d, y + m[1] * d, math.atan2(math.sin(h), math.cos(h)), m, half))
    return out


def order_holder(S, start=(0.0, 0.0)):
    """① 출발 쪽 긴 면 ② 반대 긴 면 ③ ④ 짧은 면 (출발에서 먼 쪽부터 = 위)."""
    longs = sorted([s for s in S if s[0].startswith('긴')], key=lambda s: math.hypot(s[1] - start[0], s[2] - start[1]))
    shorts = sorted([s for s in S if s[0].startswith('짧')], key=lambda s: -math.hypot(s[1] - start[0], s[2] - start[1]))
    return [('① 출발 쪽 긴 면', longs[0]), ('② 반대 긴 면', longs[1]), ('③ 위 짧은 면', shorts[0]), ('④ 아래 짧은 면', shorts[1])]


def measure(limo, f, spot):
    _, sx, sy, sh, m, half = spot
    lx, ly, lyaw = limo
    off = m[0] * (lx - f[0]) + m[1] * (ly - f[1])
    gap = off - half - LIMO_HALF_W
    along = (lx - sx) * math.cos(sh) + (ly - sy) * math.sin(sh)
    dyaw = math.degrees(math.atan2(math.sin(lyaw - sh), math.cos(lyaw - sh)))
    return gap, along, dyaw


STAGE_BT = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', 'ts_demo', 'nav2', 'bt', 'navigate_staging.xml')


def map_pose(t):
    tf = t.buf.lookup_transform('map', 'base_link', Time()); q = tf.transform.rotation
    return tf.transform.translation.x, tf.transform.translation.y, math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)


def spin_to(t, heading, timeout=30.0):
    """제자리에서 map 방향 heading 으로 (Nav2 Spin, 도는 동안 몸이 닿는지 검사). 대기 자리 (가구에서 1 m) 에서만 쓴다."""
    for _ in range(10):
        try:
            _, _, yaw = map_pose(t); break
        except Exception:
            rclpy.spin_once(t, timeout_sec=0.1)
    else:
        return False
    d = math.atan2(math.sin(heading - yaw), math.cos(heading - yaw))
    if abs(d) < math.radians(2.0):
        return True
    g = Spin.Goal(); g.target_yaw = float(d); g.time_allowance.sec = int(timeout)
    fut = t.sac.send_goal_async(g); rclpy.spin_until_future_complete(t, fut, timeout_sec=5.0)
    gh = fut.result()
    if gh is None or not gh.accepted:
        return False
    rf = gh.get_result_async(); rclpy.spin_until_future_complete(t, rf, timeout_sec=timeout + 5)
    return rf.result() is not None and rf.result().status == 4


def to_staging(t, spot, timeout):
    """대기 자리 (주차 자리에서 뒤로 STAGE) 위치까지 일반 주행 (도착 기준 5 cm, 방향은 안 봄) -> 제자리에서 주차 방향으로 Spin.
    11/25 리드 후진 없음: 후진 없이 위치·방향을 함께 맞추려니 목표 옆에서 'Failed to make progress'. 목표 방향은 '지금 자리에서 대기 자리를
    바라보는 쪽' 으로 줘서 곧게 다가가 멈추게 함."""
    _, x, y, h, _, _ = spot
    sx, sy = x - STAGE * math.cos(h), y - STAGE * math.sin(h)
    try:
        rx, ry, ryaw = map_pose(t); gy = math.atan2(sy - ry, sx - rx) if math.hypot(sx - rx, sy - ry) > 0.1 else ryaw
    except Exception as e:
        print('    (지금 자리 못 읽음: %s)' % e, flush=True)
        rx = ry = ryaw = None; gy = h
    # 가야 할 쪽이 지금 방향과 60° 넘게 다르면 먼저 제자리에서 돈다 (후진 없는 MPPI 는 제자리 180° 회전을 못 하고, 진행 확인은
    # 도는 동안을 진행으로 안 세어 'Failed to make progress'. 11/25 식탁 자리 1 에서 앞으로 빠진 뒤 자리 2 대기 자리로 못 감)
    if ryaw is None:
        print('    (먼저 돌기: 지금 방향을 몰라 건너뜀)', flush=True)
    elif abs(math.atan2(math.sin(gy - ryaw), math.cos(gy - ryaw))) > math.radians(60):
        sp = spin_to(t, gy)
        print('    먼저 제자리 돌기 %.0f° -> %.0f° %s' % (math.degrees(ryaw), math.degrees(gy), '성공' if sp else '실패'), flush=True)
    g = NavigateToPose.Goal()
    g.pose = PoseStamped(); g.pose.header.frame_id = 'map'
    g.pose.pose.position.x, g.pose.pose.position.y = float(sx), float(sy)
    g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(gy / 2), math.cos(gy / 2)
    g.behavior_tree = STAGE_BT
    fut = t.nac.send_goal_async(g); rclpy.spin_until_future_complete(t, fut, timeout_sec=10.0)
    gh = fut.result()
    if gh is None or not gh.accepted:
        return False
    rf = gh.get_result_async(); rclpy.spin_until_future_complete(t, rf, timeout_sec=timeout)
    if rf.result() is None:                       # 시간 초과: 취소가 끝날 때까지 기다림 (안 기다리면 다음 목표가 거절됨, EP 63 ④)
        cf = gh.cancel_goal_async(); rclpy.spin_until_future_complete(t, cf, timeout_sec=5.0)
        rclpy.spin_until_future_complete(t, rf, timeout_sec=5.0)
        return False
    if rf.result().status != 4:
        return False
    return spin_to(t, h)


def wait_localized(t, still_s=0.5, tol_m=0.002, tol_deg=0.2, max_s=3.0):
    """대기 자리에 선 뒤 map->odom 이 still_s 동안 tol 안으로 멈출 때까지 (최대 max_s). 제자리에서 돌면 바퀴가 미끄러져 odom 위치가
    몇 cm 틀어지고, 위치 추정은 도는 중엔 라이다를 안 써서 멈춘 뒤 첫 몇 장에서 고친다. 그 전에 도킹을 시작하면 틀린 자리로 들어감
    (11/25 Webots: 대기 자리에서 LIMO 가 믿는 줄 -0.7 cm, 참값 +2.7 cm -> 1.6 s 뒤 고쳐짐)."""
    t0 = time.time(); hist = []
    while time.time() - t0 < max_s:
        rclpy.spin_once(t, timeout_sec=0.05)
        try:
            tf = t.buf.lookup_transform('map', 'odom', Time())
        except Exception:
            continue
        q = tf.transform.rotation
        hist.append((time.time(), tf.transform.translation.x, tf.transform.translation.y, math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)))
        win = [h for h in hist if hist[-1][0] - h[0] <= still_s]
        if hist[-1][0] - hist[0][0] >= still_s and all(math.hypot(h[1] - hist[-1][1], h[2] - hist[-1][2]) < tol_m and
                                                       abs(math.degrees(h[3] - hist[-1][3])) < tol_deg for h in win):
            return time.time() - t0
    return None


def backup(t, dist=0.06, speed=0.05):
    """곧게 dist 만큼 뒤로 (Nav2 behavior_server BackUp). 1차 도킹 뒤 도킹 서버가 '이미 주차됨' 으로 보지 않게 (주차 기준 3 cm)."""
    g = BackUp.Goal(); g.target.x = float(dist); g.speed = float(speed)
    g.time_allowance.sec = 10
    fut = t.bac.send_goal_async(g); rclpy.spin_until_future_complete(t, fut, timeout_sec=5.0)
    gh = fut.result()
    if gh is None or not gh.accepted:
        return False
    rf = gh.get_result_async(); rclpy.spin_until_future_complete(t, rf, timeout_sec=15.0)
    return rf.result() is not None and rf.result().status == 4


def drive_out(t, dist, speed=0.15):
    """주차 뒤 앞으로 곧게 dist 만큼 (Nav2 behavior_server DriveOnHeading, 가는 길에 닿을 게 있으면 멈춤)."""
    g = DriveOnHeading.Goal(); g.target.x = float(dist); g.speed = float(speed)
    g.time_allowance.sec = int(dist / speed + 8)
    fut = t.fac.send_goal_async(g); rclpy.spin_until_future_complete(t, fut, timeout_sec=5.0)
    gh = fut.result()
    if gh is None or not gh.accepted:
        return False
    rf = gh.get_result_async(); rclpy.spin_until_future_complete(t, rf, timeout_sec=dist / speed + 15)
    return rf.result() is not None and rf.result().status == 4


def to_point(t, spot, timeout):
    """spot 자리로 일반 주행 (기본 트리, 도착 기준 25 cm). 앞으로 빠지기용."""
    _, x, y, h, _, _ = spot
    g = NavigateToPose.Goal()
    g.pose = PoseStamped(); g.pose.header.frame_id = 'map'
    g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
    g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
    fut = t.nac.send_goal_async(g); rclpy.spin_until_future_complete(t, fut, timeout_sec=10.0)
    gh = fut.result()
    if gh is None or not gh.accepted:
        return False
    rf = gh.get_result_async(); rclpy.spin_until_future_complete(t, rf, timeout_sec=timeout)
    if rf.result() is None:
        cf = gh.cancel_goal_async(); rclpy.spin_until_future_complete(t, cf, timeout_sec=5.0)
        rclpy.spin_until_future_complete(t, rf, timeout_sec=5.0)
        return False
    return rf.result().status == 4


def drive_forward(t, dist, v=0.12, stall_s=4.0):
    """앞으로 곧게 dist 만큼 (후진 없음). odom 으로 거리를 재고 출발 방향을 지킨다. 명령은 cmd_vel_nav 로 보내 Nav2 정지 구역
    (Approach) 을 거친다 -> 앞에 무언가 있으면 줄이거나 멈춤. stall_s 동안 못 나아가면 실패 (그 자리에 멈춘 채, 후진 안 함).
    11/25 리드: 언도킹 (1 m 후진) 은 LIMO 뒤에 라이다·카메라가 없어 뺀다. Nav2 의 DriveOnHeading·도킹·MPPI 는 가구 옆 3 cm 에서 못 움직였다."""
    def pose():
        p = t.odom.pose.pose
        return p.position.x, p.position.y, math.atan2(2 * p.orientation.w * p.orientation.z, 1 - 2 * p.orientation.z ** 2)
    for _ in range(20):
        if t.odom is not None:
            break
        rclpy.spin_once(t, timeout_sec=0.1)
    if t.odom is None:
        return False
    x0, y0, h0 = pose(); last_d, last_t = 0.0, time.time(); ok = False
    while True:
        rclpy.spin_once(t, timeout_sec=0.05)
        x, y, h = pose(); d = (x - x0) * math.cos(h0) + (y - y0) * math.sin(h0)
        if d >= dist:
            ok = True; break
        if d > last_d + 0.01:
            last_d, last_t = d, time.time()
        elif time.time() - last_t > stall_s:
            break
        cmd = Twist(); cmd.linear.x = v
        cmd.angular.z = max(-0.2, min(0.2, 1.5 * math.atan2(math.sin(h0 - h), math.cos(h0 - h))))
        t.cmd_pub.publish(cmd)
    for _ in range(3):
        t.cmd_pub.publish(Twist()); rclpy.spin_once(t, timeout_sec=0.05)
    return ok


def dock(t, spot, timeout):
    """대기 자리에 선 뒤 도킹 (대기 자리 주행 없이): 주차 자리를 붙기 직전에 odom 으로 바꿔, 대기 자리까지 돌며 쌓인 odom 오차가 안 남음."""
    _, x, y, h, _, _ = spot
    g = DockRobot.Goal()
    g.use_dock_id = False
    g.dock_pose = PoseStamped(); g.dock_pose.header.frame_id = 'map'
    g.dock_pose.pose.position.x, g.dock_pose.pose.position.y = float(x), float(y)
    g.dock_pose.pose.orientation.z, g.dock_pose.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
    g.dock_type = 'nonchg'; g.max_staging_time = 60.0; g.navigate_to_staging_pose = False
    # stamp 은 비움 (0 = 가장 최근 변환). 이 노드는 컴퓨터 시계라 시뮬 시계 시각을 못 찍음
    t.exp_pub.publish(g.dock_pose)                 # 자리 찾기 노드에 이번 주차 자리
    for _ in range(3):
        rclpy.spin_once(t, timeout_sec=0.05)
    fut = t.ac.send_goal_async(g); rclpy.spin_until_future_complete(t, fut, timeout_sec=10.0)
    gh = fut.result()
    if gh is None or not gh.accepted:
        return None
    rf = gh.get_result_async(); rclpy.spin_until_future_complete(t, rf, timeout_sec=timeout)
    if rf.result() is None:
        gh.cancel_goal_async(); return None
    return rf.result().result


def undock(t):
    """Nav2 언도킹: 주차 자리에서 들어온 줄을 따라 대기 자리까지 곧게 빠짐 (다음 목표 전에)."""
    g = UndockRobot.Goal(); g.dock_type = 'nonchg'; g.max_undocking_time = 30.0
    fut = t.uac.send_goal_async(g); rclpy.spin_until_future_complete(t, fut, timeout_sec=10.0)
    gh = fut.result()
    if gh is None or not gh.accepted:
        return None
    rf = gh.get_result_async(); rclpy.spin_until_future_complete(t, rf, timeout_sec=40.0)
    return rf.result().result if rf.result() is not None else None


def end_episode():
    """판 끝: 앱 멈춤 (/ts/demo/stop -> 속도 문이 Nav2·도킹 목표를 모두 취소) 뒤 가짜 실행기를 끝냄. 11/25: 목표를 안 끄고 판을 바꾸니
    순간 이동 뒤에도 Nav2 가 계속 몰아 새 판 odom 이 0 이 아님 -> 위치 추정이 한 판 내내 못 고침."""
    import subprocess
    subprocess.run(['ros2', 'topic', 'pub', '--once', '/ts/demo/stop', 'std_msgs/msg/Empty', '{}'], capture_output=True, timeout=20)
    time.sleep(1.0)
    for pid in os.listdir('/proc'):
        try:
            cl = open('/proc/%s/cmdline' % pid, 'rb').read().split(b'\0')
        except (OSError, ValueError):
            continue
        if any(b'dummy_demo/scripts/demo_runner.py' in x for x in cl) and b'run' in cl:
            os.kill(int(pid), signal.SIGINT)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--log', required=True)
    ap.add_argument('--n', type=int, default=1)
    ap.add_argument('--now', action='store_true')
    ap.add_argument('--only', default='', help='이 글자로 시작하는 자리만 (예: 식탁)')
    a = ap.parse_args()
    rclpy.init(); t = T()
    n0 = len(re.findall(r'EP (\d+) 시작', open(a.log, errors='replace').read()))
    done = 0
    while done < a.n:
        eps = re.findall(r'EP (\d+) 시작', open(a.log, errors='replace').read())
        if not (a.now and done == 0) and len(eps) <= n0 + done:
            rclpy.spin_once(t, timeout_sec=1.0); continue
        ep = eps[-1] if eps else '?'
        t0 = time.time()
        while time.time() - t0 < (6.0 if a.now and done == 0 else 14.0):
            rclpy.spin_once(t, timeout_sec=0.2)
        if t.truth is None or not t.ac.wait_for_server(timeout_sec=30.0):
            print('EP %s: 참값·dock_robot 없음' % ep, flush=True); done += 1; continue
        H, TB = t.truth['holder'], t.truth['table']
        plan = order_holder(sides(H, SIZE['holder']))
        tlong = sorted([s for s in sides(TB, SIZE['table']) if s[0].startswith('긴')], key=lambda s: math.hypot(s[1], s[2]))
        # 식탁은 벽에 붙이고 로봇 쪽 긴 면에 2 자리 (CLAUDE.md): 긴 면 65 cm 를 둘로 나눠 가운데에서 앞뒤 -/+ 65/4
        nm, sx, sy, sh, sm, shalf = tlong[0]; q = SIZE['table'][0] / 4
        seat = lambda k: (nm, sx + k * q * math.cos(sh), sy + k * q * math.sin(sh), sh, sm, shalf)
        plan += [('식탁 자리 1', seat(-1)), ('식탁 자리 2', seat(+1))]
        # 주차 자리에서 뒤로 가구 옆면 끝까지 (앞 자리 계산용): 식기함은 면 가운데, 식탁 자리는 긴 면 가운데에서 -/+ q
        reach = {l: (SIZE['holder'][0] / 2 if s_[0].startswith('긴') else SIZE['holder'][1] / 2) for l, s_ in plan if l[0] in '①②③④'}
        reach.update({'식탁 자리 1': SIZE['table'][0] / 2 - q, '식탁 자리 2': SIZE['table'][0] / 2 + q})
        reach_far = dict(reach); reach_far.update({'식탁 자리 1': SIZE['table'][0] / 2 + q, '식탁 자리 2': SIZE['table'][0] / 2 - q})   # 주차 자리에서 앞쪽 가구 끝까지
        print('EP %s 시작: 식기함 (%.2f, %.2f, %.0f°) 식탁 (%.2f, %.2f, %.0f°)' % (ep, H[0], H[1], math.degrees(H[2]), TB[0], TB[1], math.degrees(TB[2])), flush=True)
        ok_all = True
        # 주차 자리에서 앞쪽 가구 끝까지 (앞으로 빠질 거리): 식기함은 면 가운데, 식탁 자리 1 = 가운데 - q (앞쪽 끝까지 + q), 자리 2 = 가운데 + q
        reach_far = {l: (SIZE['holder'][0] / 2 if s_[0].startswith('긴') else SIZE['holder'][1] / 2) for l, s_ in plan if l[0] in '①②③④'}
        reach_far.update({'식탁 자리 1': SIZE['table'][0] / 2 + q, '식탁 자리 2': SIZE['table'][0] / 2 - q})
        plan = [(l, s_) for l, s_ in plan if l.startswith(a.only)]
        prev_ok = None
        for label, spot in plan:
            f = H if label[0] in '①②③④' else TB
            if label == '식탁 자리 2' and prev_ok == '식탁 자리 1':
                # 식탁 자리 2 는 자리 1 과 같은 면·같은 방향으로 2q (32.5 cm) 앞: 빠졌다 돌아오지 않고 줄을 따라 곧게 앞으로 (후진 없음).
                # 11/25: 자리 1 에서 앞으로 빠진 뒤 자리 2 대기 자리로 돌아가려면 식탁 옆을 3~5 cm 로 1.4 m 지나야 해 MPPI 가 못 감
                ts = time.time(); okf = drive_forward(t, 2 * q, v=0.08)
                for _ in range(10):
                    rclpy.spin_once(t, timeout_sec=0.1)
                gap, along, dyaw = measure(t.truth['limo'], f, spot)
                ok = okf and abs(along) < 0.05 and 0.0 < gap < 0.06
                ok_all &= ok
                print('  %s: %s (자리 1 에서 줄 따라 앞으로 %.3f m) %.0f s | 간격 %.1f cm, 앞뒤 %+.1f cm, 방향 %+.1f° | 가구 최소 간격 %.3f m' % (
                    label, '성공' if ok else '실패', 2 * q, time.time() - ts, 100 * gap, 100 * along, dyaw, t.truth.get('clear_min', 9.0)), flush=True)
                fd = reach_far[label] + 0.161 + 0.10; tu = time.time(); fw = drive_forward(t, fd)
                print('    앞으로 빠짐 %s %.2f m %.0f s' % ('성공' if fw else '실패 (앞이 막힘, 멈춘 채)', fd, time.time() - tu), flush=True)
                prev_ok = label if ok else None
                continue
            _, x, y, h, _, _ = spot
            stx, sty = x - STAGE * math.cos(h), y - STAGE * math.sin(h)
            for _ in range(5):
                rclpy.spin_once(t, timeout_sec=0.1)
            c1, c2 = t.cost(x, y), t.cost(stx, sty)
            # 막힘 판정은 Nav2 에 맡김 (갈 수 없으면 NavigateToPose 가 실패). 11/25: 지도에 남은 흔적으로 갈 수 있는 자리를 건너뜀
            ts = time.time()
            if not to_staging(t, spot, 90.0):
                print('  %s: 실패 (대기 자리까지 못 감) %.0f s' % (label, time.time() - ts), flush=True); ok_all = False; continue
            wl = wait_localized(t)
            r = dock(t, spot, 60.0)
            for _ in range(10):
                rclpy.spin_once(t, timeout_sec=0.1)
            gap, along, dyaw = measure(t.truth['limo'], f, spot)
            ok = bool(r and r.success)
            ok_all &= ok
            print('  %s: %s (오류 %s) %.0f s, 위치 안정 %s | 간격 %.1f cm, 앞뒤 %+.1f cm, 방향 %+.1f° | 가구 최소 간격 %.3f m' % (
                label, '성공' if ok else '실패', r.error_code if r else '시간 초과', time.time() - ts, ('%.1f s' % wl) if wl is not None else '안 됨',
                100 * gap, 100 * along, dyaw, t.truth.get('clear_min', 9.0)), flush=True)
            # 빠지기 = 앞으로 곧게 (가구 끝 + 몸 반 0.161 + 10 cm). 후진 없음 (11/25 리드: LIMO 뒤엔 라이다·카메라가 없다)
            prev_ok = label if ok else None
            if ok and label == '식탁 자리 1' and any(l == '식탁 자리 2' for l, _ in plan):
                continue                                   # 앞으로 빠지지 않고 자리 2 로 줄 따라 감
            if r is not None:
                tu = time.time(); fd = reach_far[label] + 0.161 + 0.10
                fw = drive_forward(t, fd)
                print('    앞으로 빠짐 %s %.2f m %.0f s' % ('성공' if fw else '실패 (앞이 막힘, 멈춘 채)', fd, time.time() - tu), flush=True)
        print('EP %s 끝: %s' % (ep, '모두 성공' if ok_all else '실패 있음'), flush=True)
        done += 1
        end_episode()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
