"""11/18 새 시나리오 실행기: Webots 감독(supervisor) + ROS 2 노드를 한 프로세스에서.

하는 일 (scripts/scenario_layout.py 의 배치·계획을 그대로 쓴다):
  - 순서 (item_first): 접시 -> 컵 -> 숟가락 -> 젓가락, 같은 물건을 자리 1, 2 에 먼저.
  - 물건마다: 식기함 서는 자리로 이동(웨이포인트, 돌기 -> 곧게) -> 평행 주차(판 옆으로 곧게 들어감) -> 집기(IK 고정 동작)
    -> 들고 이동 자세 -> 식탁 자리 앞으로 이동 (자리 2 는 식탁을 돌아 반대편) -> 놓기 -> 팔 접기.
  - 주행 명령 /diffdrive_controller/cmd_vel (TwistStamped), 팔 /arm_controller/joint_trajectory, 그리퍼 /gripper_controller/commands.
  - 위치: 시뮬 정답 위치(감독이 읽음)로 주행을 닫는다 (실물의 위치 추정·라이다 맞추기 대신. Nav2 안 씀).
  - 집기 보조: 그리퍼를 닫는 순간 물건을 손끝에 붙여(감독이 매 스텝 손끝 따라 옮김) 들고 다니고, 그리퍼를 열면 놓는다
    (그 뒤는 물리). 수저는 집기 전까지 통 안 제자리에 붙잡아 둔다 (통에 충돌 모양이 없음). 마찰로 쥐는 시험이 아니다.
  - 끝나면 물건마다 놓인 위치·오차·기울기를 판정해 출력 (SCEN_RESULT 파일에도).

환경 변수: SCEN_TASKS (예 "cup:1" = 컵을 자리 1 에만, 비우면 8개 전체), SCEN_TOPSHOT (시작 때 위에서 본 캡처 png),
  SCEN_SHOT_ONLY=1 (캡처만 하고 끝), SCEN_MOVIE (mp4 경로, 1280x720), SCEN_MOVIE_ACCEL (기본 1), SCEN_RESULT (결과 txt),
  SCEN_FOLLOW=1 (화면이 LIMO 를 따라감, 기본 1)
"""
import math
import os
import sys
import time

from controller import Supervisor

PKG = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..'))
sys.path.insert(0, os.path.join(PKG, 'scripts'))
import scenario_layout as L  # noqa: E402

import rclpy  # noqa: E402
from geometry_msgs.msg import TwistStamped  # noqa: E402
from std_msgs.msg import Float64MultiArray, String  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint  # noqa: E402

TOOL = (0.09193, -0.0016, 0.0)
ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
DEFS = {'plate': 'PLATE', 'cup': 'CUP', 'spoon': 'SPOON', 'chopsticks': 'CHOP'}
NAMES_KO = {'plate': '접시', 'cup': '컵', 'spoon': '숟가락', 'chopsticks': '젓가락'}
NAMES_EN = {'plate': 'plate', 'cup': 'cup', 'spoon': 'spoon', 'chopsticks': 'chopsticks'}

sup = Supervisor()
DT = int(sup.getBasicTimeStep())
limo = sup.getFromDef('LIMO')
view = sup.getFromDef('VIEW')
arm = limo.getField('armSlot').getMFNode(0)
link5 = arm.getFromProtoDef('LINK5')

rclpy.init()
node = rclpy.create_node('scenario_runner')
pub_vel = node.create_publisher(TwistStamped, '/diffdrive_controller/cmd_vel', 10)
pub_arm = node.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
pub_grip = node.create_publisher(Float64MultiArray, '/gripper_controller/commands', 10)
pub_status = node.create_publisher(String, '/ts/status', 10)
JS = {}
ORDER_MSG = []
if os.environ.get('SCEN_WAIT_ORDER') == '1':   # BT 의 order.py ("order.py 1 2") 가 보내는 /ts/order 를 받아 시작
    node.create_subscription(String, '/ts/order', lambda m: ORDER_MSG.append(m.data), 10)
node.create_subscription(JointState, '/joint_states', lambda m: JS.update(zip(m.name, m.position)), 10)

LOG_T0 = time.time()


def log(msg):
    s = '[%7.2f sim] %s' % (sup.getTime(), msg)
    print(s, flush=True)
    pub_status.publish(String(data=msg))


# ------------------------------------------------------------------ 기하
def mat(n):
    m = n.getOrientation()
    return [[m[0], m[1], m[2]], [m[3], m[4], m[5]], [m[6], m[7], m[8]]]


def mmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mT(a):
    return [[a[j][i] for j in range(3)] for i in range(3)]


def mv(a, v):
    return [sum(a[i][k] * v[k] for k in range(3)) for i in range(3)]


def tool_frame():
    R = mat(link5)
    p = link5.getPosition()
    t = mv(R, TOOL)
    return [p[i] + t[i] for i in range(3)], R


def rot_to_axis_angle(R):
    c = max(-1.0, min(1.0, (R[0][0] + R[1][1] + R[2][2] - 1) / 2))
    a = math.acos(c)
    if a < 1e-6:
        return [0, 0, 1, 0]
    if abs(a - math.pi) < 1e-3:
        xx, yy, zz = [math.sqrt(max(0.0, (R[i][i] + 1) / 2)) for i in range(3)]
        if xx >= yy and xx >= zz:
            v = [xx, R[0][1] / (2 * xx), R[0][2] / (2 * xx)]
        elif yy >= zz:
            v = [R[0][1] / (2 * yy), yy, R[1][2] / (2 * yy)]
        else:
            v = [R[0][2] / (2 * zz), R[1][2] / (2 * zz), zz]
        return v + [a]
    s = 2 * math.sin(a)
    return [(R[2][1] - R[1][2]) / s, (R[0][2] - R[2][0]) / s, (R[1][0] - R[0][1]) / s, a]


def limo_pose():
    p = limo.getPosition()
    R = mat(limo)
    return (p[0], p[1], math.degrees(math.atan2(R[1][0], R[0][0])))


wrap = lambda a: math.atan2(math.sin(a), math.cos(a))

# ------------------------------------------------------------------ 물건 상태
OBJ = {}
for item, d in DEFS.items():
    for k in range(2):
        n = sup.getFromDef('%s%d' % (d, k + 1))
        OBJ[(item, k)] = {'node': n, 'tr': n.getField('translation'), 'rot': n.getField('rotation'),
                          'p0': list(n.getField('translation').getSFVec3f()),
                          'r0': list(n.getField('rotation').getSFRotation()),
                          'pinned': item in ('spoon', 'chopsticks'), 'held': False, 'rel': None}
HELD = [None]


def obj_step():
    for key, o in OBJ.items():
        if o['pinned']:
            o['tr'].setSFVec3f(o['p0'])
            o['rot'].setSFRotation(o['r0'])
            o['node'].resetPhysics()
    if HELD[0]:
        o = OBJ[HELD[0]]
        tp, TR = tool_frame()
        rp, rR = o['rel']
        p = [tp[i] + mv(TR, rp)[i] for i in range(3)]
        R = mmul(TR, rR)
        o['tr'].setSFVec3f(p)
        o['rot'].setSFRotation(rot_to_axis_angle(R))
        o['node'].resetPhysics()


def attach(key):
    o = OBJ[key]
    tp, TR = tool_frame()
    op = o['node'].getPosition()
    OR = mat(o['node'])
    d = [op[i] - tp[i] for i in range(3)]
    rp = mv(mT(TR), d)
    rp[1] = 0.0     # 손가락은 닫히는 방향(link5 y)으로 물건을 가운데에 모은다 -> 그 방향 어긋남은 없앤다
    o['rel'] = (rp, mmul(mT(TR), OR))
    o['pinned'] = False
    # 든 동안은 충돌 모양을 뺀다 (손끝에 붙여 옮기는 물건이 LIMO·팔에 닿아 LIMO 를 밀지 않게). 놓을 때 되돌린다
    f_ = o['node'].getField('boundingObject')
    if f_.getSFNode() is not None:
        o['bo'] = f_.getSFNode().exportString()
        f_.removeSF()
    HELD[0] = key


def detach():
    if HELD[0]:
        o = OBJ[HELD[0]]
        if o.get('bo'):
            o['node'].getField('boundingObject').importSFNodeFromString(o['bo'])
            o['bo'] = None
        o['node'].resetPhysics()
    HELD[0] = None


# ------------------------------------------------------------------ 화면
FOLLOW = os.environ.get('SCEN_FOLLOW', '1') == '1'
VIEW_BACK = (-1.85, 0.0, 1.75)           # 바라보는 점에서 화면 위치까지: 벽 반대쪽 위에서 벽을 봄 -> 확정 그림처럼 벽이 화면 위, 판 왼쪽 줄이 화면 왼쪽
SCENE_C = (-0.35, -0.75)                # 식기함과 식탁 1 사이 가운데
cam = {'p': None}


def look_at(eye, tgt):
    f = [tgt[i] - eye[i] for i in range(3)]
    n = math.sqrt(sum(v * v for v in f))
    f = [v / n for v in f]
    l_ = [-f[1], f[0], 0.0]                  # z x f
    n = math.hypot(l_[0], l_[1])
    l_ = [v / n for v in l_]
    u = [f[1] * l_[2] - f[2] * l_[1], f[2] * l_[0] - f[0] * l_[2], f[0] * l_[1] - f[1] * l_[0]]
    R = [[f[0], l_[0], u[0]], [f[1], l_[1], u[1]], [f[2], l_[2], u[2]]]
    return rot_to_axis_angle(R)


def view_step():
    if not FOLLOW:
        return
    lp = limo.getPosition()
    tgt = [0.55 * lp[0] + 0.45 * SCENE_C[0], 0.55 * lp[1] + 0.45 * SCENE_C[1], 0.15]
    if cam['p'] is None:
        cam['p'] = tgt
    else:
        cam['p'] = [cam['p'][i] + 0.006 * (tgt[i] - cam['p'][i]) for i in range(3)]
    eye = [cam['p'][i] + VIEW_BACK[i] for i in range(3)]
    view.getField('position').setSFVec3f(eye)
    view.getField('orientation').setSFRotation(look_at(eye, cam['p']))


def label(text, line=0):
    sup.setLabel(line, text, 0.01, 0.01 + 0.045 * line, 0.08, 0x202020, 0.0, 'Arial')


# ------------------------------------------------------------------ 기본 동작 (제너레이터: 한 스텝마다 yield)
def wait(sec):
    t_end = sup.getTime() + sec
    while sup.getTime() < t_end:
        yield


def cmd(v, w):
    m = TwistStamped()
    m.twist.linear.x, m.twist.angular.z = float(v), float(w)
    pub_vel.publish(m)


def arm_go(T, qs):
    msg = JointTrajectory()
    msg.joint_names = ARM_JOINTS
    for i, q in enumerate(qs):
        p = JointTrajectoryPoint()
        p.positions = [float(v) for v in q]
        tt = T * (i + 1) / len(qs)
        p.time_from_start.sec = int(tt)
        p.time_from_start.nanosec = int(round((tt - int(tt)) * 1e9))
        msg.points.append(p)
    pub_arm.publish(msg)
    yield from wait(T + 0.3)


def grip(g, T):
    pub_grip.publish(Float64MultiArray(data=[float(g), -float(g)]))
    yield from wait(max(T, 0.3))


V_MAX, A_MAX, W_MAX = 0.16, 0.25, 0.9
DEBUG = os.environ.get('SCEN_DEBUG') == '1'
STOPS = []


def turn_to(yaw_deg):
    target = math.radians(yaw_deg)
    t_end = sup.getTime() + 25
    while sup.getTime() < t_end:
        err = wrap(target - math.radians(limo_pose()[2]))
        if abs(err) < math.radians(0.4):
            break
        w = max(-W_MAX, min(W_MAX, 2.2 * err))
        if abs(w) < 0.12:
            w = math.copysign(0.12, err)
        cmd(0, w)
        yield
    cmd(0, 0)
    yield from wait(0.3)


def straight(goal, backward, line=None):
    """goal 까지 곧게. line = 따라갈 직선의 방향 (라디안, goal 을 지남). 없으면 지금 위치 -> goal."""
    x0, y0, _ = limo_pose()
    if line is None:
        L_ = math.hypot(goal[0] - x0, goal[1] - y0)
        ux, uy = (goal[0] - x0) / max(L_, 1e-9), (goal[1] - y0) / max(L_, 1e-9)
    else:
        ux, uy = math.cos(line), math.sin(line)
        if backward:
            ux, uy = -ux, -uy
    # 진행 방향 u, 기준점 = goal
    hd = math.atan2(-uy, -ux) if backward else math.atan2(uy, ux)
    sgn = -1.0 if backward else 1.0
    v = 0.0
    t_end = sup.getTime() + math.hypot(goal[0] - x0, goal[1] - y0) / 0.05 + 20
    while sup.getTime() < t_end:
        x, y, yaw = limo_pose()
        rem = (goal[0] - x) * ux + (goal[1] - y) * uy
        if rem < 0.003:
            break
        # 가는 쪽(뒤로 갈 땐 뒤) 2 cm 앞의 몸 자리가 식기함·식탁·벽과 겹치면 멈춘다 (지도 기준 거리 확인)
        ahead = (x + 0.02 * ux, y + 0.02 * uy, yaw)
        hit = L.footprint_hit(ahead, margin=0.0)
        if hit and not L.footprint_hit((x, y, yaw), margin=0.0):
            cmd(0, 0)
            log('충돌 위험: %s 쪽 %s 2 cm 안 -> 정지' % ('뒤' if backward else '앞', hit))
            STOPS.append(hit)
            break
        cross = -(x - goal[0]) * uy + (y - goal[1]) * ux     # 진행 방향 기준 왼쪽 +
        herr = wrap(hd - math.radians(yaw))
        v = min(V_MAX, v + A_MAX * DT / 1000.0, max(0.02, math.sqrt(2 * A_MAX * 0.8 * rem)))
        w = 2.5 * herr - 6.0 * cross          # 뒤로 갈 때도 같은 부호 (진행 방향이 머리와 같이 돈다)
        cmd(sgn * v, max(-0.6, min(0.6, w)))
        if DEBUG and int(sup.getTime() * 100) % 50 == 0:
            log('  drive pose (%.3f, %.3f, %.1f) cross %.3f herr %.1f v %.2f w %.2f' % (x, y, yaw, cross, math.degrees(herr), sgn * v, w))
        yield
    cmd(0, 0)
    yield from wait(0.4)


PRE = 0.35     # 마지막 구간: 도착 방향으로 이만큼 앞에서부터 곧게 들어간다 (제자리 돌기로 생긴 옆 오차를 주행으로 지움)


TOL_POS, TOL_YAW = 0.015, 2.0    # 도착 허용 오차 (m, 도). 팔 계획은 실제 선 자세로 다시 계산하므로 이 정도면 충분
ALIGN_TRIES, ALIGN_TIME = 2, 60.0   # 맞추기 다시 시도 횟수, 맞추기 전체 시간 제한 (시뮬 s)


def go(wps, final_yaw):
    """웨이포인트를 돌기 -> 곧게로 따라간 뒤, 마지막 점은 도착 방향 직선으로 곧게 들어간다.
    도착 오차가 TOL 을 넘으면 같은 직선 위에서 뒤로 빠졌다 다시 들어가기를 ALIGN_TRIES 번까지, ALIGN_TIME 안에서만.
    넘으면 멈추고 보고한다 (반복하지 않음). 반환: 'ok' / 'tolerance' / 'blocked'."""
    g = wps[-1]
    fy = math.radians(final_yaw)
    pre = (g[0] - PRE * math.cos(fy), g[1] - PRE * math.sin(fy))
    prev = wps[-2] if len(wps) > 1 else limo_pose()[:2]
    along = (prev[0] - g[0]) * math.cos(fy) + (prev[1] - g[1]) * math.sin(fy)
    cross = -(prev[0] - g[0]) * math.sin(fy) + (prev[1] - g[1]) * math.cos(fy)
    path = list(wps[:-1])
    if not (along < -PRE + 0.02 and abs(cross) < 0.02):
        path.append(pre)
    n0 = len(STOPS)
    for wp in path:
        x, y, yaw = limo_pose()
        if math.hypot(wp[0] - x, wp[1] - y) < 0.01:
            continue
        b = math.atan2(wp[1] - y, wp[0] - x)
        backward = abs(wrap(b - math.radians(yaw))) > math.radians(100)
        yield from turn_to(math.degrees(wrap(b + math.pi)) if backward else math.degrees(b))
        yield from straight(wp, backward)
        if len(STOPS) > n0:
            return 'blocked'
    yield from turn_to(final_yaw)
    yield from straight(g, False, line=fy)
    t0 = sup.getTime()
    for i in range(ALIGN_TRIES + 1):
        x, y, yaw = limo_pose()
        e = math.hypot(g[0] - x, g[1] - y)
        ey = abs(math.degrees(wrap(fy - math.radians(yaw))))
        if e <= TOL_POS and ey <= TOL_YAW:
            return 'ok'
        if len(STOPS) > n0 or i == ALIGN_TRIES or sup.getTime() - t0 > ALIGN_TIME:
            log('맞추기 멈춤: 오차 %.1f cm, %.1f 도 (시도 %d, %.0f s) -> 이 자세로 계속' % (100 * e, ey, i, sup.getTime() - t0))
            return 'blocked' if len(STOPS) > n0 else 'tolerance'
        log('도착 오차 %.1f cm, %.1f 도 -> 같은 줄에서 뒤로 빠졌다 다시 들어감 (%d/%d)' % (100 * e, ey, i + 1, ALIGN_TRIES))
        yield from straight(pre, True, line=fy)
        yield from turn_to(final_yaw)
        yield from straight(g, False, line=fy)
    return 'ok'


def run_steps(steps, key, expect_tool=None):
    """계획 단계 실행. 반환: 집기 확인 결과 문자열 (attach 때)."""
    note = []
    for st in steps:
        if st[0] == 'arm':
            yield from arm_go(st[1], st[2])
        elif st[0] == 'grip':
            yield from grip(st[1], st[2])
        elif st[0] == 'attach':
            tp, _ = tool_frame()
            o = OBJ[key]
            moved = math.dist(o['node'].getPosition()[:2], o['p0'][:2])
            err = math.dist(tp[:2], expect_tool[:2]) if expect_tool else 0.0
            note.append('손끝 오차 %.1f cm, 물건 밀림 %.1f cm' % (err * 100, moved * 100))
            if err > 0.03 or moved > 0.03:
                note.append('집기 실패')
                log('PICK FAIL %s: tool err %.3f moved %.3f' % (key, err, moved))
                return note
            attach(key)
        elif st[0] == 'detach':
            detach()
    return note


# ------------------------------------------------------------------ 시나리오
RESULT = []


def order_from_env():
    """주문: /ts/order 로 받은 문장(SCEN_WAIT_ORDER=1) 또는 SCEN_ORDER_TEXT ("1번 테이블 2명", "1 2") -> 식탁·인원.
    SCEN_TABLE / SCEN_PEOPLE / SCEN_ORDER 가 있으면 그 값이 우선."""
    text = ORDER_MSG[0] if ORDER_MSG else os.environ.get('SCEN_ORDER_TEXT', '')
    table, people = L.parse_order(text)
    table = int(os.environ.get('SCEN_TABLE') or table or L.SC.get('table_no', 1))
    people = int(os.environ.get('SCEN_PEOPLE') or people or L.SC.get('people', 2))
    order = os.environ.get('SCEN_ORDER') or L.SC.get('order', 'seat_first')
    return table, people, order


def setting_task():
    table, people, order = order_from_env()
    tasks = L.tasks(order, people, table)
    only = os.environ.get('SCEN_TASKS', '').strip()
    if only:
        keep = []
        for tok in only.split(','):
            it, _, seat = tok.partition(':')
            keep.append((it.strip(), int(seat)))
        tasks = [t for t in tasks if (t[0], t[3]) in keep]
    log('주문: %d번 테이블 %d명 (%s) -> 작업 %d개 (%s)' % (table, people, order, len(tasks),
                                                     ', '.join('%s>자리%d' % (NAMES_KO[t[0]], t[3]) for t in tasks)))
    yield from arm_go(3.0, [L.FOLD])
    yield from grip(0.0, 0.3)
    T0 = sup.getTime()
    for n, (item, k, t, seat) in enumerate(tasks):
        key = (item, k)
        head = '%d/%d table %d seat %d: %s' % (n + 1, len(tasks), t, seat, NAMES_EN[item])
        st_name = L.ITEM_STATION[item]
        st = L.STATIONS[st_name]
        label(head + ' - go to ' + st_name)
        log('%s: %s 로 이동' % (head, st_name))
        t_a = sup.getTime()
        wps, yaw = L.route(limo_pose(), st)
        r = yield from go(wps, yaw)
        pose = limo_pose()
        log('%s: 주차 %s (%.3f, %.3f, %.1f) 목표 (%.3f, %.3f, %.1f)' % (head, r, *pose, *st))
        label(head + ' - pick (demo grasp pose)')
        try:
            pk = L.plan_pick(item, k, pose)
        except ValueError as e:
            log('PICK PLAN REFUSED %s: %s' % (key, e))
            RESULT.append((item, t, seat, 'FAIL', 'pick plan: %s' % e))
            continue
        note = yield from run_steps(pk['steps'], key, expect_tool=pk['tool'])
        if HELD[0] != key:
            yield from grip(L.GRIP[item][0], 0.3)
            yield from arm_go(3.0, [L.FOLD])
            RESULT.append((item, t, seat, 'FAIL', '; '.join(note)))
            continue
        t_b = sup.getTime()
        goal = L.seat_pose(item, k, t, seat)
        label(head + ' - carry to table %d seat %d' % (t, seat))
        log('%s: %d번 식탁 자리 %d 옆으로 (%s)' % (head, t, seat, '식기함 쪽 긴 변' if seat == 1 else '식탁을 돌아 반대쪽 긴 변'))
        wps, yaw = L.route(limo_pose(), goal)
        r = yield from go(wps, yaw)
        pose = limo_pose()
        log('%s: 자리 옆 %s (%.3f, %.3f, %.1f) 목표 (%.3f, %.3f, %.1f)' % (head, r, *pose, *goal))
        label(head + ' - place')
        try:
            pl = L.plan_place(item, k, t, seat, pose, pk)
        except ValueError as e:
            log('PLACE PLAN REFUSED %s: %s -> 그 자리에서 놓지 않고 팔을 접은 채 다음으로' % (key, e))
            RESULT.append((item, t, seat, 'FAIL', 'place plan: %s' % e))
            continue
        if pl.get('tilt'):
            note.append('놓기 기울기 시범보다 %d도 덜 숙임' % pl['tilt'])
        yield from run_steps(pl['steps'], key)
        yield from wait(1.0)
        t_c = sup.getTime()
        RESULT.append((item, t, seat, 'DONE', '; '.join(note) + '; 이동+집기 %.0f s, 운반+놓기 %.0f s' % (t_b - t_a, t_c - t_b)))
    label('done - go home')
    log('홈으로')
    wps, yaw = L.route(limo_pose(), L.HOME)
    yield from go(wps, yaw)
    log('전체 %.0f s (시뮬)' % (sup.getTime() - T0))
    yield from wait(2.0)
    judge(tasks)
    label('done: %s' % SUMMARY[0])


SUMMARY = ['']


def judge(tasks):
    lines = []
    ok_n = 0
    for (item, k, t, seat) in tasks:
        o = OBJ[(item, k)]
        p = o['node'].getPosition()
        R = mat(o['node'])
        tgt = L.spot(item, t, seat)
        if item in ('plate', 'cup'):
            c = p[:2]
            tilt = math.degrees(math.acos(max(-1, min(1, R[2][2]))))
            z_ok = abs(p[2] - L.T['top']) < 0.01
        else:
            ax = [R[0][2], R[1][2], R[2][2]]          # 수저 길이 방향 (로컬 z)
            Ln = L.I['chop_len'] if item == 'chopsticks' else L.I['spoon_len']
            c = [p[0] + ax[0] * Ln / 2, p[1] + ax[1] * Ln / 2]
            tilt = math.degrees(math.asin(max(-1, min(1, abs(ax[2])))))     # 수평에서 기운 각도
            z_ok = abs(p[2] + ax[2] * Ln / 2 - L.T['top']) < 0.02
            s = L.seat_frame(t, seat)
            # 손잡이(로컬 z +) 가 손님 쪽(-v) 을 보는지
            handle_ok = (ax[0] * s['v'][0] + ax[1] * s['v'][1]) < -0.7
        err = math.dist(c, tgt)
        ok = z_ok and err < 0.03 and tilt < 15
        if item in ('spoon', 'chopsticks'):
            ok = ok and handle_ok
        ok_n += ok
        lines.append('table %d %-10s -> seat %d: %s  center (%.3f, %.3f) target (%.3f, %.3f) error %.1f cm, tilt %.1f deg, on table %s%s' % (
            t, item, seat, 'PASS' if ok else 'FAIL', c[0], c[1], tgt[0], tgt[1], err * 100, tilt, z_ok,
            ('' if item in ('plate', 'cup') else ', handle to guest %s' % handle_ok)))
    for r in RESULT:
        lines.append('task %s -> table %d seat %d: %s %s' % r)
    SUMMARY[0] = '%d/%d PASS' % (ok_n, len(tasks))
    lines.append('SUMMARY: %s' % SUMMARY[0])
    for l_ in lines:
        log(l_)
    out = os.environ.get('SCEN_RESULT')
    if out:
        open(out, 'w').write('\n'.join(lines) + '\n')


def top_shot(path):
    view.getField('position').setSFVec3f([float(os.environ.get('SCEN_TOP_X', '-0.02')), float(os.environ.get('SCEN_TOP_Y', '-0.55')),
                                          float(os.environ.get('SCEN_TOP_H', '3.6'))])
    view.getField('orientation').setSFRotation([0, 1, 0, math.pi / 2])
    view.getField('fieldOfView').setSFFloat(0.785)
    for _ in range(30):
        sup.step(DT)
    sup.exportImage(path, 95)
    for _ in range(10):
        sup.step(DT)
    log('top-down capture: %s' % path)


def main():
    # ROS 쪽 준비 (컨트롤러가 켜질 때까지)
    t0 = time.time()
    while sup.step(DT) != -1:
        rclpy.spin_once(node, timeout_sec=0)
        obj_step()
        if 'joint1' in JS and pub_arm.get_subscription_count() > 0 and pub_vel.get_subscription_count() > 0 \
                and pub_grip.get_subscription_count() > 0:
            break
        if time.time() - t0 > 180:
            log('FAIL: controllers not ready')
            return
    log('controllers ready')
    shot = os.environ.get('SCEN_TOPSHOT')
    if shot:
        top_shot(shot)
        if os.environ.get('SCEN_SHOT_ONLY') == '1':
            while sup.step(DT) != -1:
                rclpy.spin_once(node, timeout_sec=0)
                obj_step()
            return
    movie = os.environ.get('SCEN_MOVIE')
    if movie:
        sup.movieStartRecording(movie, 1280, 720, 0, int(os.environ.get('SCEN_MOVIE_Q', '80')),
                                int(os.environ.get('SCEN_MOVIE_ACCEL', '1')), False)
        log('movie recording -> %s' % movie)
    if os.environ.get('SCEN_WAIT_ORDER') == '1':
        log('/ts/order 기다리는 중 (예: order.py 1 2)')
        label('waiting for order (/ts/order)')
        while sup.step(DT) != -1 and not ORDER_MSG:
            rclpy.spin_once(node, timeout_sec=0)
            obj_step()
            view_step()
        log('주문 받음: "%s"' % (ORDER_MSG[0] if ORDER_MSG else ''))
    task = setting_task()
    done = False
    while sup.step(DT) != -1:
        rclpy.spin_once(node, timeout_sec=0)
        obj_step()
        view_step()
        if not done:
            try:
                next(task)
            except StopIteration:
                done = True
                log('SCENARIO END')
                if movie:
                    sup.movieStopRecording()
                    t1 = time.time()
                    while not sup.movieIsReady() and time.time() - t1 < 600:
                        sup.step(DT)
                    log('movie ready: %s (failed=%s)' % (movie, sup.movieFailed()))
                if os.environ.get('SCEN_EXIT_AT_END') == '1':
                    break


main()
