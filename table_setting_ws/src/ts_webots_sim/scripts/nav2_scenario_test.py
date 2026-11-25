#!/usr/bin/env python3
"""[시뮬 전용] Nav2 도킹 시나리오 시험 (11/24~25): Nav2 도킹으로 식기함 네 면 -> 식탁 자리 1·2 를 차례로. 가구는 LIMO 왼편, 간격 3 cm.
설 수 없는 면 (주차 자리·대기 자리가 전역 지도에서 막힘) 은 건너뜀. 판이 끝나면 가짜 실행기를 끝내 다음 판으로.
  ROS_DOMAIN_ID=79 python3 nav2_scenario_test.py --log ~/webots_demo_i2.log [--now] [--n 1] [--only 식탁]
순서 (자리마다): 대기 자리까지 NavigateToPose (bt/navigate_staging.xml) -> 위치 안정 기다림 -> /ts/dock/expected 알림 -> DockRobot
(대기 자리 주행 없이) -> UndockRobot. 시뮬 참값 (/ts/sim/truth) 으로 주차 자리를 계산하고 결과를 잰다. 시뮬 진행 스크립트는 APPROACH_HOLD_S=900 으로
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
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import DockRobot, UndockRobot, NavigateToPose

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


def to_staging(t, spot, timeout):
    """대기 자리 (주차 자리에서 뒤로 STAGE) 까지 일반 주행. 도킹 전용 트리 (도착 기준 5 cm·6°)."""
    _, x, y, h, _, _ = spot
    g = NavigateToPose.Goal()
    g.pose = PoseStamped(); g.pose.header.frame_id = 'map'
    g.pose.pose.position.x, g.pose.pose.position.y = float(x - STAGE * math.cos(h)), float(y - STAGE * math.sin(h))
    g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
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
    return rf.result().status == 4    # SUCCEEDED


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
        print('EP %s 시작: 식기함 (%.2f, %.2f, %.0f°) 식탁 (%.2f, %.2f, %.0f°)' % (ep, H[0], H[1], math.degrees(H[2]), TB[0], TB[1], math.degrees(TB[2])), flush=True)
        ok_all = True
        plan = [(l, s_) for l, s_ in plan if l.startswith(a.only)]
        for label, spot in plan:
            f = H if label[0] in '①②③④' else TB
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
            # 빠지기 = 언도킹 (들어온 줄로 1.0 m 후진). 11/25: 앞으로 곧게 빠지기는 Nav2 로 안 됨 — DriveOnHeading 은 가구 옆 3 cm 에서
            # 지금 자리부터 충돌로 보고, 도킹 서버는 '이미 주차됨' 으로 바로 끝내고, MPPI 는 모든 길이 부딪힘 (지역 지도 2.5 cm 에서도).
            # 실물은 뒤에 라이다가 없으므로 BT 에서 곧게 가는 동작을 따로 만들어야 함 (상태 문서)
            if r is not None:
                tu = time.time(); u = undock(t)
                print('    언도킹 %s (오류 %s) %.0f s' % ('성공' if u and u.success else '실패', u.error_code if u else '시간 초과', time.time() - tu), flush=True)
        print('EP %s 끝: %s' % (ep, '모두 성공' if ok_all else '실패 있음'), flush=True)
        done += 1
        end_episode()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
