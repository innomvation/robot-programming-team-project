"""11/18 새 시나리오 실행기: Webots 감독(supervisor) + ROS 2 노드를 한 프로세스에서.

하는 일 (scripts/scenario_layout.py 의 배치·계획을 그대로 쓴다):
  - 순서: 기본 1명 = 자리 1 에 접시 -> 컵 -> 숟가락 -> 젓가락. 2명이면 seat_first(자리 1 다 차린 뒤 자리 2) 또는 item_first.
  - 물건마다: 식기함 서는 자리로 이동(곡선, 빠르게) -> 주차(30 cm 앞에서 곧게, 1 cm·2도, 다시 맞추기 2번·30 s 제한)
    -> 집기(시범 쥔 순간 관절값) -> 운반 자세는 이동과 동시에 -> 식탁 자리 옆으로 (자리 2 는 식탁을 돌아 반대편) -> 놓기
    -> 팔 접기는 다음 이동과 동시에. 물건마다 시간(이동·주차·집기·운반·놓기·접기)을 재서 끝에 표로 출력.
  - 주행 명령 /diffdrive_controller/cmd_vel (TwistStamped), 팔 /arm_controller/joint_trajectory, 그리퍼 /gripper_controller/commands.
  - 위치: 시뮬 정답 위치(감독이 읽음)로 주행을 닫는다 (실물의 위치 추정·라이다 맞추기 대신. Nav2 안 씀).
  - 집기 보조: 그리퍼를 닫는 순간 물건을 손끝에 붙여(감독이 매 스텝 손끝 따라 옮김) 들고 다니고, 그리퍼를 열면 놓는다
    (그 뒤는 물리). 수저는 집기 전까지 통 안 제자리에 붙잡아 둔다 (통에 충돌 모양이 없음). 마찰로 쥐는 시험이 아니다.
  - 끝나면 물건마다 놓인 위치·오차·기울기를 판정해 출력 (SCEN_RESULT 파일에도).

환경 변수: SCEN_TASKS (예 "cup:1" = 컵을 자리 1 에만, 비우면 8개 전체), SCEN_TOPSHOT (시작 때 위에서 본 캡처 png),
  SCEN_SHOT_ONLY=1 (캡처만 하고 끝), SCEN_MOVIE (mp4 경로, 1280x720), SCEN_MOVIE_ACCEL (기본 1), SCEN_RESULT (결과 txt),
  SCEN_FOLLOW=1 (화면이 LIMO 를 따라감, 기본 1), SCEN_VIEW (고정 화면 "ex,ey,ez,tx,ty,tz")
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
import rclpy.parameter  # noqa: E402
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
SEMMAP = os.environ.get('SCEN_SEMMAP') == '1'   # 11/18 물체 지도 모드: 위치 찾기 + 식탁·식기함 자세 갱신 (scripts/semantic_map/semmap_hook.py)
if SEMMAP:
    sys.path.insert(0, os.path.join(PKG, 'scripts', 'semantic_map'))
    import semmap_hook as SMH  # noqa: E402
    SMH.setup_world(sup)

rclpy.init()
REAL = os.environ.get('SCEN_REAL') == '1'
node = rclpy.create_node('scenario_runner', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)] if REAL else [])
if REAL:
    import tf2_ros  # noqa: E402
    TF_BUF = tf2_ros.Buffer()
    TF_LIS = tf2_ros.TransformListener(TF_BUF, node)
pub_vel = node.create_publisher(TwistStamped, '/diffdrive_controller/cmd_vel', 10)
pub_arm = node.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
pub_grip = node.create_publisher(Float64MultiArray, '/gripper_controller/commands', 10)
pub_status = node.create_publisher(String, '/ts/status', 10)
JS = {}
ORDER_MSG = []
if os.environ.get('SCEN_WAIT_ORDER') == '1':   # BT 의 order.py ("order.py 1 2") 가 보내는 /ts/order 를 받아 시작
    node.create_subscription(String, '/ts/order', lambda m: ORDER_MSG.append(m.data), 10)
node.create_subscription(JointState, '/joint_states', lambda m: JS.update(zip(m.name, m.position)), 10)
if SEMMAP:
    SMH.attach(node, L, lambda s_: log(s_), globals())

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


def gt_pose():
    """감독이 읽는 정답 위치 (실물형 모드에서는 오차 기록용으로만)."""
    p = limo.getPosition()
    R = mat(limo)
    return (p[0], p[1], math.degrees(math.atan2(R[1][0], R[0][0])))


EST = {'pose': None, 't': -1.0, 'max_err': 0.0, 'n': 0, 'sum_err': 0.0}


def est_pose():
    """실물형: TF map -> base_link (AMCL + 바퀴·IMU 오도메트리). 한 스텝에 한 번만 읽는다."""
    t = sup.getTime()
    if EST['t'] == t and EST['pose'] is not None:
        return EST['pose']
    try:
        if SEMMAP:
            # map->odom(최근) x odom->base_link(최근) 을 따로: AMCL 이 잠깐 스캔을 못 받아도(접시 운반 중) 바퀴·IMU 로 계속 따라감.
            # 한 번에 찾으면 tf2 가 '공통 최근 시각'(AMCL 마지막 갱신 때)으로 가서 자세가 멈춰 보인다.
            a_ = TF_BUF.lookup_transform('map', 'odom', rclpy.time.Time())
            b_ = TF_BUF.lookup_transform('odom', 'base_link', rclpy.time.Time())
            ya = 2 * math.atan2(a_.transform.rotation.z, a_.transform.rotation.w)
            yb = 2 * math.atan2(b_.transform.rotation.z, b_.transform.rotation.w)
            bx, by = b_.transform.translation.x, b_.transform.translation.y
            EST['pose'] = (a_.transform.translation.x + math.cos(ya) * bx - math.sin(ya) * by,
                           a_.transform.translation.y + math.sin(ya) * bx + math.cos(ya) * by, math.degrees(wrap(ya + yb)))
        else:
            tr = TF_BUF.lookup_transform('map', 'base_link', rclpy.time.Time())
            q = tr.transform.rotation
            yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            EST['pose'] = (tr.transform.translation.x, tr.transform.translation.y, yaw)
    except Exception:
        pass
    EST['t'] = t
    if EST['pose'] is not None and (not SEMMAP or SMH.ST.get('t_loc') is not None):    # 위치를 찾은 뒤부터
        g = gt_pose()
        ep = SMH.to_truth_frame(EST['pose']) if SEMMAP else EST['pose']      # 벽 없음(가구 기준): 식기함 기준 상대 오차
        e = math.hypot(g[0] - ep[0], g[1] - ep[1])
        EST['max_err'] = max(EST['max_err'], e)
        EST['n'] += 1
        EST['sum_err'] += e
    return EST['pose'] if EST['pose'] is not None else gt_pose()


def limo_pose():
    return est_pose() if REAL else gt_pose()


def pose_err_text():
    if not REAL:
        return ''
    g, e = gt_pose(), est_pose()
    return ' | 위치 추정 오차 %.1f cm %.1f도 (정답 대비)' % (100 * math.hypot(g[0] - e[0], g[1] - e[1]), abs(L.wrap_deg(g[2] - e[2])))


# 11/18 (3) 물체 지도 모드: ROS 받기를 따로 스레드(단일 실행기)로. 매 스텝 spin_once 60 번이 실행기 CPU 를 다 써서
# Webots 가 실시간의 0.35 배로 느려졌다 (시험 2개 동시). 콜백은 dict 갱신·TF 버퍼뿐이라 스레드로 돌려도 된다.
SPIN_THREAD = REAL and SEMMAP and os.environ.get('SCEN_SPIN_THREAD', '1') == '1'
if SPIN_THREAD:
    import threading  # noqa: E402
    from rclpy.executors import SingleThreadedExecutor  # noqa: E402
    _EXEC = SingleThreadedExecutor()
    _EXEC.add_node(node)
    threading.Thread(target=_EXEC.spin, daemon=True).start()


def spin_some():
    if SPIN_THREAD:
        return
    for _ in range(60):
        rclpy.spin_once(node, timeout_sec=0)
        if not REAL:
            break


wrap = lambda a: math.atan2(math.sin(a), math.cos(a))

# ------------------------------------------------------------------ 물건 상태
OBJ = {}
for item, d in DEFS.items():
    for k in range(2):
        n = sup.getFromDef('%s%d' % (d, k + 1))
        OBJ[(item, k)] = {'node': n, 'tr': n.getField('translation'), 'rot': n.getField('rotation'),
                          'p0': list(n.getField('translation').getSFVec3f()),
                          'r0': list(n.getField('rotation').getSFRotation()),
                          'pinned': item in ('spoon', 'chopsticks') and not REAL, 'held': False, 'rel': None}
HELD = [None]


# 11/18 (5) 벽 없는 강의실 월드: 지나가는 사람 (gen_scenario_world SCEN_WALKERS). 정해진 길을 0.5 m/s 로 오가고, LIMO 0.8 m 안이면 멈춰 비켜 준다
WALK_PATHS = [((-3.65, 2.0), (-3.65, -4.6)), ((1.95, 2.0), (1.95, -4.6)), ((-3.65, 2.0), (1.95, 2.0)), ((-3.65, -4.6), (1.95, -4.6))]   # 가구 구역(4 x 5 m) 둘레 0.8 m 밖
WALKERS = []
for _k in range(8):
    _n = sup.getFromDef('WALKER%d' % (_k + 1))
    if _n is None:
        break
    WALKERS.append({'node': _n, 'path': WALK_PATHS[_k % len(WALK_PATHS)], 's': (0.37 * (_k + 1)) % 1.0, 'dir': 1})


def walkers_step():
    if not WALKERS:
        return
    lp = limo.getPosition()
    for w_ in WALKERS:
        a, b = w_['path']
        L_ = math.dist(a, b)
        x = a[0] + (b[0] - a[0]) * w_['s']
        y = a[1] + (b[1] - a[1]) * w_['s']
        if math.hypot(x - lp[0], y - lp[1]) > 0.8:
            w_['s'] += w_['dir'] * 0.5 * DT / 1000.0 / L_
            if w_['s'] > 1.0 or w_['s'] < 0.0:
                w_['dir'] *= -1
                w_['s'] = min(1.0, max(0.0, w_['s']))
        yaw = math.atan2((b[1] - a[1]) * w_['dir'], (b[0] - a[0]) * w_['dir'])
        w_['node'].getField('translation').setSFVec3f([x, y, 0.0])
        w_['node'].getField('rotation').setSFRotation([0, 0, 1, yaw])


_TILT_T = [-1.0]


def gt_w():
    try:
        return limo.getVelocity()[5]
    except Exception:
        return float('nan')


def obj_step():
    walkers_step()
    if os.environ.get('SCEN_GRASP_DBG') == '1' and REAL:
        h_ = HELD[0]
        carrying = h_ is not None and h_[0] in ('spoon', 'chopsticks')
        if sup.getTime() - _TILT_T[0] >= (0.25 if carrying else 2.0):
            _TILT_T[0] = sup.getTime()
            if carrying:
                log('  [쥔 수저] %s, 그리퍼 %.3f, 팔 %s, LIMO w %.2f' % (grasp_rel(h_), JS.get('gripper_joint_1', 0.0),
                    ' '.join('%.2f' % JS.get('joint%d' % i, 0.0) for i in range(1, 5)), gt_w()))
            else:
                log('  [수저 기울기] %s' % stick_tilts())
    for key, o in OBJ.items():
        if o['pinned']:
            o['tr'].setSFVec3f(o['p0'])
            o['rot'].setSFRotation(o['r0'])
            o['node'].resetPhysics()
    if HELD[0] and OBJ[HELD[0]]['rel'] is not None:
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
    if REAL:            # 실물형: 붙이지 않는다 (마찰로 쥠). 들고 있다는 표시만
        o['rel'] = None
        HELD[0] = key
        return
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


FIXED_VIEW = os.environ.get('SCEN_VIEW', '')   # "눈x,눈y,눈z,보는x,보는y,보는z": 고정 화면 (영상용 전체 보기). 비우면 LIMO 를 따라감


def view_step():
    if FIXED_VIEW:
        if cam['p'] is None:
            v = [float(a) for a in FIXED_VIEW.split(',')]
            cam['p'] = v[3:]
            view.getField('position').setSFVec3f(v[:3])
            view.getField('orientation').setSFRotation(look_at(v[:3], v[3:]))
        return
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


ARM_BUSY = [0.0]      # 팔 궤적이 끝나는 시뮬 시각 (이동과 동시에 팔을 움직일 때 다음 팔 명령 전에 기다린다)
ARM_SETTLE = 0.15     # 궤적 끝난 뒤 더 기다림 (s)


FAST = os.environ.get('SCEN_FAST') == '1'   # 11/18 빠른 실물형: 팔 데몬 속도 한계 1.5 rad/s 안에서 계획 시간 절반, 인식 집기면 식기함 라이다 맞추기 생략 (아래)
ARM_SPEED = float(os.environ.get('SCEN_ARM_SPEED', '2.0' if FAST or not REAL else '1.0'))   # 팔 동작 속도 배율 (빠른 버전 2.0 = 실물 시범보다 빠름, 실물형 1.0)
# 실물형: 다이나믹셀 Profile Velocity 50 (x 0.229 rpm = 1.2 rad/s), omx_ws open_manipulator_description/ros2_control/omx_f.ros2_control.xacro
JOINT_VMAX = (1.5 if FAST else 1.2) if REAL else 99.0   # 빠른 실물형 1.5 rad/s (리드: 데몬 속도 한계 1.2~1.5 안). 실물 Profile Velocity 를 올려야 함 (확인 필요)


def arm_send(T, qs):
    T = T / ARM_SPEED
    prev = [JS.get(j, 0.0) for j in ARM_JOINTS]
    need = 0.0
    for q in qs:
        need += max(abs(a - b) for a, b in zip(q, prev)) / JOINT_VMAX
        prev = q
    T = max(T, need)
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
    ARM_BUSY[0] = sup.getTime() + T


def arm_wait():
    while sup.getTime() < ARM_BUSY[0] + ARM_SETTLE:
        yield


def arm_go(T, qs):
    """팔 동작 (시간 = 계획 값 / ARM_SPEED). 앞 동작이 아직이면 끝날 때까지 기다린 뒤."""
    yield from arm_wait()
    arm_send(T, qs)
    yield from arm_wait()


def arm_async(T, qs):
    """팔 동작을 보내고 바로 돌아온다 (접기·운반 자세를 이동과 동시에)."""
    yield from arm_wait()
    arm_send(T, qs)


def grip(g, T):
    pub_grip.publish(Float64MultiArray(data=[float(g), -float(g)]))
    yield from wait(max(T / ARM_SPEED, 0.3))


# ------------------------------------------------------------------ 주행 (11/18: 빠르게 + 주차 맞추기 횟수·시간 제한)
# 경로는 scenario_layout.plan_leg (곡선, 앞/뒤, 속도 계획). 여기서는 경로 곡률 앞먹임 + 방향·옆 오차 되먹임으로 따라가고
# 매 스텝 가는 쪽(뒤로 갈 땐 뒤) 3 cm 앞의 몸 자리가 식기함·식탁·벽·바닥 끝과 겹치는지 본다.
DEBUG = os.environ.get('SCEN_DEBUG') == '1'
STOPS = []
TOL_POS, TOL_YAW = 0.010, 2.0      # 주차 허용 오차 (m, 도) — 팀장 11/18 "약 1 cm·2도"
ALIGN_TRIES, ALIGN_TIME = 2, 30.0  # 다시 맞추기 최대 횟수, 맞추기 전체 시간 제한 (시뮬 s). 넘으면 멈추고 보고
DOCK_T = [None]
MAXDEV = [0.0]                     # 따라가기 최대 벗어남 (m, 경로 점까지 거리)
REPLAN_TRIES = 2                   # 충돌 위험으로 멈췄을 때 지금 자리에서 경로를 다시 짜는 횟수 (넘으면 멈추고 보고)


def follow(seg, t_limit, dock_s=None):
    pts, S, VP, VL, d = seg['pts'], seg['S'], seg['v'], seg['vlim'], seg['dir']
    n = len(pts)
    end = pts[-1]
    te = math.radians(end[2]) + (0.0 if d > 0 else math.pi)
    ue = (math.cos(te), math.sin(te))
    dt = DT / 1000.0
    i, v = 0, 0.0
    KAP = []
    for k in range(n):
        j0, j1 = max(0, k - 3), min(n - 1, k + 3)
        KAP.append(math.radians(L.wrap_deg(pts[j1][2] - pts[j0][2])) / max(S[j1] - S[j0], 1e-6))
    t_end = sup.getTime() + t_limit
    while True:
        x, y, yaw = limo_pose()
        bj, bd = i, 1e9
        for j in range(i, min(n, i + 80)):
            dd = (pts[j][0] - x) ** 2 + (pts[j][1] - y) ** 2
            if dd < bd:
                bd, bj = dd, j
        i = bj
        MAXDEV[0] = max(MAXDEV[0], math.sqrt(bd))
        if dock_s is not None and DOCK_T[0] is None and S[i] >= dock_s:
            DOCK_T[0] = sup.getTime()
        rem_end = (end[0] - x) * ue[0] + (end[1] - y) * ue[1]
        rem = S[-1] - S[i] if S[-1] - S[i] > 0.05 else rem_end
        if rem < 0.002:
            break
        if sup.getTime() > t_end:
            cmd(0, 0)
            log('주행 시간 초과 (%.0f s) -> 멈춤' % t_limit)
            return 'timeout'
        vt = min(VL[i], max(VP[i], 0.03), math.sqrt(2 * A_DEC * max(rem, 0.0)) + 0.008)
        v = min(vt, v + A_ACC * dt) if vt > v else max(vt, v - 2 * A_DEC * dt)
        hv = math.radians(yaw) + (0.0 if d > 0 else math.pi)
        if seg['kind'][i] in ('dock', 'appr'):
            # 마지막 곧게 들어가기 (식탁·식기함 옆을 지나는 곧은 길 전체): 끝 직선에 대한 옆 오차·방향 오차로 (순수 추종보다 빨리 1 cm·2도 안으로 모인다)
            cross = -(x - end[0]) * ue[1] + (y - end[1]) * ue[0]
            herr = math.atan2(math.sin(te - hv), math.cos(te - hv))
            w = max(-1.0, min(1.0, 3.0 * herr - 10.0 * cross))
        else:
            # 곡선: 경로 곡률로 미리 돌리고(앞먹임) + 가까운 경로 점 기준 방향·옆 오차로 고친다.
            # (순수 추종만 쓰면 굽은 곳 안쪽으로 4~5 cm 파고들어 식탁 옆 충돌 확인에 걸렸다)
            jp = i
            while jp < n - 1 and S[jp] - S[i] < v * 0.08:     # 명령 지연(제어 25 Hz) 만큼 앞 점
                jp += 1
            th = math.radians(pts[jp][2]) + (0.0 if d > 0 else math.pi)
            cross = -(x - pts[i][0]) * math.sin(th) + (y - pts[i][1]) * math.cos(th)
            herr = math.atan2(math.sin(th - hv), math.cos(th - hv))
            w = KAP[jp] * v + 2.5 * herr - 6.0 * cross
            w = max(-L.W_MAX, min(L.W_MAX, w))
        ahead = (x + 0.03 * math.cos(hv), y + 0.03 * math.sin(hv), yaw)
        hit = L.blocked(ahead, 0.0)
        if hit and not L.blocked((x, y, yaw), 0.0):
            cmd(0, 0)
            log('충돌 위험: %s 쪽 3 cm 안에 %s -> 정지' % ('앞' if d > 0 else '뒤', hit))
            STOPS.append(hit)
            return 'blocked'
        cmd(d * v, w)
        if DEBUG and int(sup.getTime() * 100) % 50 == 0:
            log('  pose (%.3f, %.3f, %.1f) i %d/%d rem %.3f v %.2f w %.2f' % (x, y, yaw, i, n, rem, d * v, w))
        yield
    cmd(0, 0)
    return 'ok'


A_ACC, A_DEC = L.A_MAX, L.A_MAX


W_MIN_TURN = 0.12   # 제자리 회전 최소 명령 (rad/s). 11/18 실물: 0.12 rad/s 아래는 반응이 늦어 27도 명령에 25.6도 (rpt-demo min_angular)


def turn_small(yaw_deg, t_lim=6.0):
    """제자리에서 몇 도만 (주차 끝 방향 맞추기). 돌린 몸 자리가 장애물에 닿으면 하지 않는다."""
    x, y, _ = limo_pose()
    if L.blocked((x, y, yaw_deg), 0.0):
        log('방향 맞추기 생략: 돌리면 닿음')
        return
    t_end = sup.getTime() + t_lim
    while sup.getTime() < t_end:
        err = math.radians(L.wrap_deg(yaw_deg - limo_pose()[2]))
        if abs(err) < math.radians(0.3):
            break
        w = max(-0.5, min(0.5, 2.0 * err))
        if abs(w) < W_MIN_TURN:      # 실물: 느린 제자리 회전은 반응이 없음 (11/18, 0.12 rad/s 미만) -> 최소 속도로 명령하고 IMU 방향으로 닫음
            w = math.copysign(W_MIN_TURN, err)
        cmd(0, w)
        yield
    cmd(0, 0)
    yield from wait(0.1)


def turn_fast(yaw_deg, t_lim=8.0):
    """넓은 곳 제자리 돌기 (계획이 돌 자리 몸 쓸림을 확인함). 최대 L.W_ROT rad/s, 가감속 4 rad/s^2."""
    t_end = sup.getTime() + t_lim
    w = 0.0
    dt = DT / 1000.0
    while sup.getTime() < t_end:
        err = math.radians(L.wrap_deg(yaw_deg - limo_pose()[2]))
        if abs(err) < math.radians(1.0):
            break
        wt = min(L.W_ROT, math.sqrt(2 * 3.0 * abs(err)), max(0.15, 2.5 * abs(err)))
        w = min(wt, w + 4.0 * dt) if wt > w else wt
        cmd(0, math.copysign(w, err))
        yield
    cmd(0, 0)
    yield from wait(0.1)
    return 'ok'


def line_seg(p0, p1, yaw, d, kind):
    n = max(2, int(math.ceil(math.dist(p0[:2], p1[:2]) / 0.01)) + 1)
    s = {'dir': d, 'kind': [kind] * n,
         'pts': [(p0[0] + (p1[0] - p0[0]) * i / (n - 1), p0[1] + (p1[1] - p0[1]) * i / (n - 1), yaw) for i in range(n)]}
    return L.profile(s)


def drive_to(goals, what, tol=None):
    """goals 중 하나로 (계획이 고름). 반환 dict: status ok|tolerance|blocked|timeout|nopath, goal, t_move, t_park, err."""
    t0 = sup.getTime()
    for replan in range(REPLAN_TRIES + 1):
        plan = L.plan_leg(limo_pose(), goals)
        if plan is None and replan > 0:
            # 막혀서 멈춘 자리가 장애물에 너무 가까워 경로가 없을 때: 곧게 15 cm 물러난 뒤 한 번 더 (빠른 주행에서 생김)
            log('경로 없음 -> 15 cm 물러나서 다시 계획')
            t_b = sup.getTime() + 1.5
            while sup.getTime() < t_b:
                cmd(-0.1, 0.0)
                yield
            cmd(0.0, 0.0)
            yield from wait(0.3)
            plan = L.plan_leg(limo_pose(), goals)
        if plan is None:
            log('경로 없음: %s -> 멈춤' % what)
            return {'status': 'nopath', 'goal': None, 't_move': sup.getTime() - t0, 't_park': 0.0, 'err': (0, 0)}
        g = plan['goal']
        log('%s: 경로 %s, 예상 %.1f s, 목표 (%.3f, %.3f, %.0f)%s' % (
            what, ' -> '.join({1: '앞', -1: '뒤', 0: '돌기'}[s['dir']] + ('%.2fm' % s['S'][-1] if s['dir'] else '') for s in plan['segs']), plan['time'], *g,
            '' if replan == 0 else ' (다시 계획 %d/%d)' % (replan, REPLAN_TRIES)))
        DOCK_T[0] = None
        MAXDEV[0] = 0.0
        segs = plan['segs']
        r = 'ok'
        for si, seg in enumerate(segs):
            last = si == len(segs) - 1
            if seg['dir'] == 0:
                r = yield from turn_fast(seg['to'])
                continue
            r = yield from follow(seg, 3.0 * seg['time'] + 10.0, plan['dock_s'] if last else None)
            if r != 'ok':
                break
            if not last:
                yield from wait(0.1)
        log('  경로 따라가기 최대 벗어남 %.1f cm (%s)' % (100 * MAXDEV[0], r))
        if r == 'ok':
            break
        if r != 'blocked' or replan == REPLAN_TRIES:
            return {'status': r, 'goal': g, 't_move': sup.getTime() - t0, 't_park': 0.0, 'err': (0, 0)}
        yield from wait(0.3)
    td = DOCK_T[0] if DOCK_T[0] is not None else sup.getTime()
    tA = sup.getTime()
    status = 'ok'
    dd = segs[-1]['dir']
    hx, hy = math.cos(math.radians(g[2])) * dd, math.sin(math.radians(g[2])) * dd
    for attempt in range(ALIGN_TRIES + 1):
        yield from wait(0.15)
        x, y, yaw = limo_pose()
        e, ey = math.hypot(g[0] - x, g[1] - y), abs(L.wrap_deg(g[2] - yaw))
        tp_, ty_ = tol or (TOL_POS, TOL_YAW)
        if e <= tp_ and ey <= ty_:
            break
        if attempt == ALIGN_TRIES or sup.getTime() - tA > ALIGN_TIME:
            status = 'tolerance'
            log('주차 맞추기 멈춤: 오차 %.1f cm, %.1f 도 (다시 %d 번, %.0f s) -> 더 하지 않고 보고, 팔 계획은 실제 자세로 다시 계산' % (
                100 * e, ey, attempt, sup.getTime() - tA))
            break
        if e <= tp_:
            log('주차: 방향만 %.1f 도 -> 제자리에서 맞춤' % ey)
            yield from turn_small(g[2])
            continue
        log('주차 오차 %.1f cm, %.1f 도 -> 같은 줄에서 25 cm 빠졌다 다시 (%d/%d)' % (100 * e, ey, attempt + 1, ALIGN_TRIES))
        pre = (g[0] - 0.25 * hx, g[1] - 0.25 * hy)
        r = yield from follow(line_seg((x, y), pre, g[2], -dd, 'dock'), 15.0)
        if r != 'ok':
            status = r
            break
        x, y, _ = limo_pose()
        r = yield from follow(line_seg((x, y), g, g[2], dd, 'dock'), 15.0)
        if r != 'ok':
            status = r
            break
    x, y, yaw = limo_pose()
    err = (math.hypot(g[0] - x, g[1] - y), abs(L.wrap_deg(g[2] - yaw)))
    return {'status': status, 'goal': g, 't_move': td - t0, 't_park': sup.getTime() - td, 'err': err}


# ------------------------------------------------------------------ 실물형: 라이다로 다리를 보고 마지막 맞추기
# 계산은 ~/rpt-aruco lidar_align.py 와 같다 (scripts/lidar_legs.py 로 옮김). "가르친 다리" = 서는 자리에서 보일 다리 위치를
# 월드 기하로 계산 (실물은 그 자리에 세워 teach 로 저장). 움직임은 실물 설정 값: 0.03 m/s, 0.15 rad/s, 옆으로 옮길 때 비스듬히 최대 14도,
# 판정 1 cm·1도, 최대 3번·45 s. 상대 움직임은 오도메트리(odom -> base_link) 로 잰다.
SCAN = {'msg': None, 'seq': 0}
if REAL:
    import lidar_legs as LL  # noqa: E402
    import numpy as np  # noqa: E402
    from rclpy.qos import qos_profile_sensor_data  # noqa: E402
    from sensor_msgs.msg import LaserScan  # noqa: E402

    def _on_scan(m):
        SCAN['msg'] = m
        SCAN['seq'] += 1
    node.create_subscription(LaserScan, '/scan', _on_scan, qos_profile_sensor_data)
    LCFG = dict(LL.CFG)
    LCFG['leg_radius_m'] = L.LEG_R_LIDAR
ALIGN_LOG = []


def gt_err(goal):
    """정답 위치로 잰 주차 오차 (m, 도)."""
    g = gt_pose()
    return (math.hypot(g[0] - goal[0], g[1] - goal[1]), abs(L.wrap_deg(g[2] - goal[2])))


def odom_pose():
    try:
        tr = TF_BUF.lookup_transform('odom', 'base_link', rclpy.time.Time())
        q = tr.transform.rotation
        return (tr.transform.translation.x, tr.transform.translation.y,
                math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
    except Exception:
        return None


def taught_legs(goal):
    """서는 자리 goal 에서 라이다(앞 0.103 m)로 보일 다리 (LIMO 기준 x, y). 1 m 안, 시야 ±110도, 더 가까운 다리에 가린 것 뺌."""
    cand = []
    for _, w in L.leg_points():
        b = L.to_base(w, goal)
        rx, ry = b[0] - LCFG['lidar_offset_x_m'], b[1]
        r, a = math.hypot(rx, ry), math.degrees(math.atan2(ry, rx))
        if r <= LCFG['teach_range_m'] and abs(a) <= 108:
            cand.append((r, a, b))
    cand.sort()
    out = []
    for r, a, b in cand:
        if all(abs(a - a2) > math.degrees(2.2 * L.LEG_R_LIDAR / r2) for r2, a2, _ in [(c[0], c[1], None) for c in out]):
            out.append((r, a, b))
    return [c[2] for c in out]


def lidar_measure(taught, n=5, t_lim=3.0):
    """새 스캔 n 장에서 정합한 (앞 m, 왼쪽 m, 회전 도) 의 중앙값. 안 보이면 None."""
    got, seq0, t_end = [], SCAN['seq'], sup.getTime() + t_lim
    while len(got) < n and sup.getTime() < t_end:
        yield
        if SCAN['seq'] != seq0 and SCAN['msg'] is not None:
            seq0 = SCAN['seq']
            m = SCAN['msg']
            legs, _ = LL.detect_legs(m.ranges, m.angle_min, m.angle_increment, LCFG)
            est = LL.estimate_pose(np.array(taught), legs, LCFG)
            if est is not None:
                got.append(est['pose'])
    if len(got) < max(2, n // 2):
        return None
    p = np.median(np.array(got), axis=0)
    return (float(p[0]), float(p[1]), math.degrees(float(p[2])))


def odom_turn(dyaw_deg, t_lim=12.0):
    o0 = odom_pose()
    t_end = sup.getTime() + t_lim
    while o0 is not None and sup.getTime() < t_end:
        o = odom_pose()
        err = math.radians(dyaw_deg - L.wrap_deg(o[2] - o0[2]))
        if abs(err) < math.radians(0.3):
            break
        w = max(W_MIN_TURN, min(LCFG['max_angular'], 1.5 * abs(err)))
        cmd(0, math.copysign(w, err))
        yield
    cmd(0, 0)
    yield from wait(0.3)


def odom_drive(s, t_lim=12.0):
    o0 = odom_pose()
    t_end = sup.getTime() + t_lim
    while o0 is not None and sup.getTime() < t_end:
        o = odom_pose()
        h = math.radians(o0[2])
        done = (o[0] - o0[0]) * math.cos(h) + (o[1] - o0[1]) * math.sin(h)
        rem = s - done
        if abs(rem) < 0.002:
            break
        x, y, yaw = limo_pose()
        hv = math.radians(yaw) + (0 if rem > 0 else math.pi)
        if L.blocked((x + 0.01 * math.cos(hv), y + 0.01 * math.sin(hv), yaw), 0.0) and not L.blocked((x, y, yaw), 0.0):
            log('라이다 맞추기: 움직이면 닿음 -> 멈춤')
            break
        v = max(0.006, min(LCFG['max_linear'], 1.5 * abs(rem)))
        cmd(math.copysign(v, rem), 2.0 * math.radians(L.wrap_deg(o0[2] - o[2])))
        yield
    cmd(0, 0)
    yield from wait(0.3)


def lidar_align(goal, what):
    """반환 (상태, 라이다로 본 월드 자세 또는 None)."""
    taught = taught_legs(goal)
    t0 = sup.getTime()
    if len(taught) < 2:
        log('%s 라이다 맞추기: 보일 다리가 %d 개뿐 -> 건너뜀' % (what, len(taught)))
        return 'few_legs', None
    tol, toly = LCFG['tol_xy_m'], LCFG['tol_yaw_deg']
    m = None
    for rnd in range(LCFG['max_rounds'] + 1):
        m = yield from lidar_measure(taught)
        if m is None:
            log('%s 라이다 맞추기: 다리 안 보임 (가르친 다리 %d 개) -> 멈추고 보고' % (what, len(taught)))
            return 'lost', None
        x, y, th = m
        g = gt_pose()
        gt_e = L.to_base((g[0], g[1]), goal)
        log('  라이다 %d: 앞 %+.1f cm 왼쪽 %+.1f cm 회전 %+.1f도 (정답: %+.1f, %+.1f, %+.1f)' % (
            rnd, 100 * x, 100 * y, th, 100 * gt_e[0], 100 * gt_e[1], L.wrap_deg(g[2] - goal[2])))
        if abs(x) <= tol and abs(y) <= tol and abs(th) <= toly:
            ALIGN_LOG.append((what, rnd, sup.getTime() - t0, 'ok'))
            return 'ok', (L.to_world((x, y), goal) + (goal[2] + th,))
        if rnd == LCFG['max_rounds'] or sup.getTime() - t0 > LCFG['time_limit_s']:
            break
        if abs(y) > tol:
            done = False
            for beta in (14.0, 10.0, 6.0, 3.0):
                sgn = 1.0 if x <= 0 else -1.0            # 앞뒤 오차도 줄이는 쪽으로
                b = beta * (1 if (-y) * sgn > 0 else -1)
                s = -y / math.sin(math.radians(b))
                if abs(s) > LCFG['max_fwd_m'] + 0.04:
                    continue
                p = L.to_world((x, y), goal) + (goal[2] + th,)
                if not L.sweep_free(p, goal[2] + b, margin=0.003):
                    continue
                yield from odom_turn(b - th)
                yield from odom_drive(s)
                yield from odom_turn(-b)
                done = True
                break
            if not done:
                log('%s 라이다 맞추기: 옆 %.1f cm 를 고칠 수 없음 (돌면 닿음) -> 멈춤' % (what, 100 * y))
                break
        elif abs(x) > tol:
            yield from odom_drive(-x)
        else:
            yield from odom_turn(-th)
    ALIGN_LOG.append((what, LCFG['max_rounds'], sup.getTime() - t0, 'tolerance'))
    log('%s 라이다 맞추기: 허용 오차 밖에서 멈춤 (%.1f, %.1f cm, %.1f도) -> 보고하고 이 자세로 계속' % (what, 100 * m[0], 100 * m[1], m[2]))
    return 'tolerance', (L.to_world((m[0], m[1]), goal) + (goal[2] + m[2],))


GRIP_HELD_MARGIN = 0.03   # 실물형: 그리퍼가 닫기 명령보다 이만큼(rad) 덜 닫혔으면 잡음 (실물: 컵 0.40~0.46 vs 빈손 -0.06)
PICK_RETRY = 2            # 실물형: 빈손이면 다시 시도 최대 2번

# 인식 + 계산 집기 (SCEN_GRASP=percep, 11/18): 컵·접시·숟가락·젓가락을 손목 카메라로 재서 IK 로 쥔다 (scripts/percep/percep_core.py).
# 인식 실패·빈손이면 ACT 로 넘길 자리 (모든 물건 공통, 아직 연결 안 함 -> 건너뜀).
# 실물형(SCEN_REAL=1) + 실물 겉모습 월드(SCEN_LOOK=real) 에서만 켜진다. 카메라 값 SCEN_PERCEP_CAM=sim(기본, 정답) | real(실물 추정값).
PERCEP = os.environ.get('SCEN_GRASP') == 'percep' and REAL and os.environ.get('SCEN_LOOK') == 'real'
if os.environ.get('SCEN_GRASP') == 'percep' and not PERCEP:
    print('[scenario_runner] SCEN_GRASP=percep 는 SCEN_REAL=1 SCEN_LOOK=real 와 같이 써야 함 -> 기존 집기로', flush=True)
if PERCEP:
    import numpy as np  # noqa: E402
    from sensor_msgs.msg import Image  # noqa: E402
    sys.path.insert(0, os.path.join(PKG, 'scripts', 'percep'))
    sys.path.insert(0, os.path.join(PKG, 'scripts', 'real_look'))
    import percep_core as PC  # noqa: E402
    import postproc  # noqa: E402
    IMG = {'n': 0, 'msg': None}

    def _on_img(m):
        IMG['msg'] = m
        IMG['n'] += 1
    node.create_subscription(Image, '/camera1/image_raw', _on_img, 2)
    PC_RNG = np.random.RandomState(0)
    PC_CAM = PC.CAMS[os.environ.get('SCEN_PERCEP_CAM', 'sim')]


def percep_image():
    n0 = IMG['n']
    t_end = sup.getTime() + 3.0
    while IMG['n'] < n0 + 2 and sup.getTime() < t_end:    # 팔이 멈춘 뒤 새 화면 2장
        yield
    m = IMG['msg']
    ch = len(m.data) // (m.width * m.height)
    a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, ch)[..., :3].copy()
    if m.encoding.lower().startswith('rgb'):
        a = a[..., ::-1].copy()
    return postproc.realize(a, rng=PC_RNG, jpeg=True), [JS.get(j, 0.0) for j in ARM_JOINTS]


PHASES = {}


def percep_pick(item, k, pose, head):
    """percep_core.pick 생성기를 이 실행기의 팔·그리퍼·ROS 화면으로 돌린다. 반환 = pick 결과 dict."""
    gen = PC.pick(item, k, pose, PC_CAM)
    reply = None
    ph = {'name': 'look1', 't': sup.getTime()}
    PHASES.clear()
    while True:
        try:
            c = gen.send(reply)
        except StopIteration as e:
            PHASES[ph['name']] = PHASES.get(ph['name'], 0.0) + sup.getTime() - ph['t']
            return e.value
        reply = None
        if c[0] == 'phase':      # 단계별 시간 (넓게 보기 look1 / 가까이 보기 look2 / 쥐기 grasp / 확인·들기 check)
            PHASES[ph['name']] = PHASES.get(ph['name'], 0.0) + sup.getTime() - ph['t']
            ph = {'name': c[1], 't': sup.getTime()}
            continue
        if c[0] == 'arm':
            yield from arm_go(c[1], c[2])
        elif c[0] == 'grip':
            yield from grip(c[1], c[2])
        elif c[0] == 'image':
            reply = yield from percep_image()
        elif c[0] == 'gripper':
            yield from wait(0.3)
            reply = JS.get('gripper_joint_1', 0.0)
        elif c[0] == 'log':
            log('%s:%s' % (head, c[1]))
PICKSTAT = []             # (물건, 시도 횟수, 그리퍼 판정, 정답(든 뒤 물건 높이))
GRASP_DBG = os.environ.get('SCEN_GRASP_DBG') == '1'


def stick_tilts():
    """디버그(정답 값): 수저 4개 기울기(도)와 아래 끝 밀림(mm)."""
    out = []
    for key, o in OBJ.items():
        if key[0] in ('spoon', 'chopsticks'):
            R = mat(o['node'])
            out.append('%s%d %.0f도/%.0fmm' % (key[0][:4], key[1], math.degrees(math.acos(max(-1, min(1, R[2][2])))),
                                              1000 * math.dist(o['node'].getPosition()[:2], o['p0'][:2])))
    return ', '.join(out)


def snap_near(tag, views=(('a', (-0.25, 0.25, 0.12)), ('b', (0.0, -0.3, 0.05)))):
    """디버그: 손끝 가까이에서 찍기 (SCEN_SNAP_DIR)."""
    d_ = os.environ.get('SCEN_SNAP_DIR')
    if not d_:
        return
    tp, _ = tool_frame()
    vp, vo = view.getField('position').getSFVec3f(), view.getField('orientation').getSFRotation()
    for nm, off in views:
        eye = [tp[0] + off[0], tp[1] + off[1], tp[2] + off[2]]
        view.getField('position').setSFVec3f(eye)
        view.getField('orientation').setSFRotation(look_at(eye, tp))
        sup.step(DT)
        sup.step(DT)
        sup.exportImage(os.path.join(d_, '%s_%.0f_%s.jpg' % (tag, sup.getTime() * 10, nm)), 85)
    view.getField('position').setSFVec3f(vp)
    view.getField('orientation').setSFRotation(vo)


def grasp_rel(key):
    """디버그(정답 값): 수저의 손끝 높이 점이 손끝 좌표계(link5)에서 어디 있나 + 수저 기울기."""
    tp, TR = tool_frame()
    n = OBJ[key]['node']
    R = mat(n)
    h = tp[2] - n.getPosition()[2]
    ax = [R[0][2], R[1][2], R[2][2]]
    s = h / max(0.2, ax[2])
    pt = [n.getPosition()[i] + ax[i] * s for i in range(3)]
    rel = mv(mT(TR), [pt[i] - tp[i] for i in range(3)])
    wy = mv(mT(TR), [R[0][1], R[1][1], R[2][1]])     # 수저 넓은 쪽(로컬 y) 이 손끝 좌표계에서
    return '손끝 기준 수저 (%+.1f, %+.1f, %+.1f) mm, 기울기 %.1f도, 넓은 쪽 방향 (%+.2f, %+.2f, %+.2f)' % (
        1000 * rel[0], 1000 * rel[1], 1000 * rel[2], math.degrees(math.acos(max(-1, min(1, ax[2])))), *wy)


def run_steps(steps, key, expect_tool=None):
    """계획 단계 실행. 반환: 집기 확인 결과 문자열 (attach 때)."""
    note = []
    for st in steps:
        if st[0] == 'arm':
            yield from arm_go(st[1], st[2])
            if GRASP_DBG and REAL and key[0] == 'chopsticks' and HELD[0] is None:
                log('  [쥐기 디버그] 팔 단계 뒤 %s | %s' % (grasp_rel(key), stick_tilts()))
                snap_near('%s%d_arm' % key)
        elif st[0] == 'grip':
            dbg = GRASP_DBG and REAL and key[0] in ('spoon', 'chopsticks') and st[1] == L.GRIP[key[0]][1]
            if dbg:
                log('  [쥐기 디버그] 닫기 전 %s' % grasp_rel(key))
            yield from grip(st[1], st[2])
            if dbg:
                log('  [쥐기 디버그] 닫은 뒤 %s, 그리퍼 %.3f' % (grasp_rel(key), JS.get('gripper_joint_1', 0.0)))
        elif st[0] == 'attach' and REAL:
            # 실물처럼 그리퍼 위치로 잡음 판정: 빈손이면 명령 값까지 닫히고, 물건이 있으면 그 폭에서 멈춘다
            item = key[0]
            yield from wait(0.3)
            g = JS.get('gripper_joint_1', 0.0)
            c = L.GRIP[item][1]
            held = g > c + GRIP_HELD_MARGIN
            if os.environ.get('SCEN_SNAP_DIR'):   # 디버그: 손끝 가까이에서 찍기 (정답 위치 정보 포함 로그)
                tp, _ = tool_frame()
                op = OBJ[key]['node'].getPosition()
                log('  [디버그] 손끝 (%.3f, %.3f, %.3f) 물건 (%.3f, %.3f, %.3f) 처음 (%.3f, %.3f, %.3f)' % (*tp, *op, *OBJ[key]['p0']))
                vp, vo = view.getField('position').getSFVec3f(), view.getField('orientation').getSFRotation()
                for nm, off in (('a', (-0.25, 0.25, 0.12)), ('b', (0.0, -0.3, 0.05))):
                    eye = [tp[0] + off[0], tp[1] + off[1], tp[2] + off[2]]
                    view.getField('position').setSFVec3f(eye)
                    view.getField('orientation').setSFRotation(look_at(eye, tp))
                    sup.step(DT)
                    sup.step(DT)
                    sup.exportImage(os.path.join(os.environ['SCEN_SNAP_DIR'], '%s%d_%.0f_%s.jpg' % (key[0], key[1], sup.getTime(), nm)), 90)
                view.getField('position').setSFVec3f(vp)
                view.getField('orientation').setSFRotation(vo)
            note.append('그리퍼 %.3f (명령 %.3f) -> %s' % (g, c, '잡음' if held else '빈손'))
            log('  그리퍼 판정 %s: 위치 %.3f, 닫기 명령 %.3f -> %s' % (key, g, c, '잡음' if held else '빈손'))
            if held:
                attach(key)
            return note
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


TIMES = []
ABORT = [None]
REPICKED = set()
DROPPED_IDX = []
FINAL_TASKS = []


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
    T0 = sup.getTime()
    pub_grip.publish(Float64MultiArray(data=[0.0, -0.0]))
    yield from arm_async(2.0, [L.FOLD])          # 처음 팔 접기도 이동과 동시에
    for n, (item, k, t, seat) in enumerate(tasks):
        key = (item, k)
        rec = {'item': item, 'table': t, 'seat': seat, 't0': sup.getTime()}
        head = '%d/%d table %d seat %d: %s' % (n + 1, len(tasks), t, seat, NAMES_EN[item])
        st_name = L.ITEM_STATION[item]
        label(head + ' - go to ' + st_name)
        r = yield from drive_to([L.STATIONS[st_name]], '%s: %s 로' % (head, st_name),
                                tol=(0.025, 3.0) if FAST and PERCEP else None)   # 인식 집기: 식기함 앞은 2.5 cm·3도면 됨 (카메라가 상대 위치를 잼)
        rec['move'], rec['park1'], rec['err1'] = r['t_move'], r['t_park'], r['err']
        if r['status'] not in ('ok', 'tolerance'):
            ABORT[0] = '%s: 식기함으로 가다 %s' % (head, r['status'])
            break
        pose = limo_pose()
        if REAL and not (FAST and PERCEP):     # 인식 집기는 손목 카메라가 몸 기준으로 재므로 식기함 앞 라이다 맞추기를 건너뜀 (빠른 실물형)
            t_la = sup.getTime()
            la, lp = yield from lidar_align(r['goal'], '%s 식기함' % head)
            rec['park1'] += sup.getTime() - t_la
            rec['lidar1'] = la
            if lp is not None:
                pose = lp
            rec['err1'] = gt_err(r['goal'])
        log('%s: 주차 %s (%.3f, %.3f, %.1f) 오차 %.1f cm %.1f 도%s' % (head, r['status'], *pose, 100 * r['err'][0], r['err'][1], pose_err_text()))
        tp = sup.getTime()
        if PERCEP:
            label(head + ' - pick (perception + IK)')
            out = yield from percep_pick(item, k, pose, head)
            truth = OBJ[key]['node'].getPosition()
            if out.get('est') and item in ('cup', 'plate'):
                log('%s: 잰 위치 오차 %.1f cm (정답 대비)' % (head, 100 * math.dist(out['est'], truth[:2])))
            if out['ok'] and item in ('spoon', 'chopsticks'):
                # 통 안 같은 수저 2개 중 실제로 든 것이 다른 하나면, 그 하나를 이 작업의 물건으로 바꿔 기록 (실물에선 상관없음)
                k2 = 1 - k
                if OBJ[(item, k2)]['node'].getPosition()[2] > OBJ[(item, k2)]['p0'][2] + 0.02 and \
                        OBJ[key]['node'].getPosition()[2] < OBJ[key]['p0'][2] + 0.02:
                    OBJ[key], OBJ[(item, k2)] = OBJ[(item, k2)], OBJ[key]
                    log('%s: 통 안 다른 %s 를 집음 -> 그것을 이 작업 물건으로' % (head, NAMES_KO[item]))
            if not out['ok']:
                # 인식 실패 / 빈손 / 안 닿음: 보고하고 다음 물건으로. 여기가 ACT 정책으로 넘길 자리 (out['handoff'] == 'ACT', 아직 연결 안 함)
                log('%s: 인식+계산 집기 실패 - %s -> ACT 로 넘길 자리, 지금은 건너뜀' % (head, out['reason']))
                PICKSTAT.append((item, out['tries'], False, False))
                RESULT.append((item, t, seat, 'FAIL', out['reason']))
                yield from grip(L.GRIP[item][0], 0.3)
                continue
            attach(key)
            pk = out['plan']
            steps = pk['steps']
            ia = [k_ for k_, st_ in enumerate(steps) if st_[0] == 'attach'][0]
            yield from run_steps(steps[ia + 2:-1], key)      # 들기 첫 구간은 pick 안에서 함
            z = OBJ[key]['node'].getPosition()[2]
            lifted = z > OBJ[key]['p0'][2] + 0.02
            PICKSTAT.append((item, out['tries'], True, lifted))
            log('%s: 든 뒤 정답 확인: 물건 높이 %+.1f cm -> %s' % (head, 100 * (z - OBJ[key]['p0'][2]), '들림' if lifted else '안 들림(놓침)'))
            note = ['인식 %d번 봄, 시도 %d번' % (out['looks'], out['tries'])]
            rec['phases'] = dict(PHASES)
            yield from arm_async(steps[-1][1], steps[-1][2])
            rec['pick'] = sup.getTime() - tp
            label(head + ' - carry to table %d seat %d' % (t, seat))
        else:
            label(head + ' - pick (demo grasp pose)')
            try:
                pk = L.plan_pick(item, k, pose)
            except ValueError as e0:
                pk, e = None, str(e0)
                if REAL:
                    # 11/18 (4): 식기함을 돌려 놓으면(±20도) 컵 집기가 joint1 한계(149도)를 1~10도 넘거나 손이 2~3 cm 안 닿았다.
                    # 계획이 되는 가까운 자리(앞뒤 ±6 cm, 방향 ±12도)를 찾아 그 자리로 라이다 맞추기를 다시 하고 계획을 다시 짠다 (한 번)
                    nudge = None
                    for dyaw in (0, 4, -4, 8, -8, 12, -12):
                        for dx in (0, 0.02, -0.02, 0.04, -0.04, 0.06, -0.06):
                            c_, s_ = math.cos(math.radians(pose[2])), math.sin(math.radians(pose[2]))
                            cand = (pose[0] + c_ * dx, pose[1] + s_ * dx, pose[2] + dyaw)
                            if (dyaw or dx) and not L.blocked(cand):
                                try:
                                    L.plan_pick(item, k, cand)
                                    nudge = (dx, dyaw)
                                    break
                                except ValueError:
                                    pass
                        if nudge:
                            break
                    if nudge:
                        gl = tuple(r['goal'])
                        cg, sg = math.cos(math.radians(gl[2])), math.sin(math.radians(gl[2]))
                        g2 = (gl[0] + cg * nudge[0], gl[1] + sg * nudge[0], gl[2] + nudge[1])
                        log('%s: 집기 계획 안 됨 (%s) -> 앞 %+.0f cm, 회전 %+.0f도 옮겨 다시 맞추고 계획' % (head, e, 100 * nudge[0], nudge[1]))
                        if abs(nudge[1]) > 0.1:
                            yield from odom_turn(nudge[1])
                        la, lp = yield from lidar_align(g2, '%s 식기함(옮김)' % head)
                        pose = lp if lp is not None else limo_pose()
                        try:
                            pk = L.plan_pick(item, k, pose)
                        except ValueError as e2:
                            e = str(e2)
            if pk is None:
                log('PICK PLAN REFUSED %s: %s' % (key, e))
                RESULT.append((item, t, seat, 'FAIL', 'pick plan: %s' % e))
                ABORT[0] = '%s: 집기 계획 실패' % head
                break
            steps = pk['steps']
            assert steps[-1][0] == 'arm'
            if REAL:
                ia = [k_ for k_, st_ in enumerate(steps) if st_[0] == 'attach'][0]
                note = []
                tries = 0
                for attempt in range(1 + PICK_RETRY):
                    tries += 1
                    note = yield from run_steps(steps[:ia + 1] if attempt == 0 else steps[2:ia + 1], key)
                    if HELD[0] == key:
                        break
                    log('%s: 빈손 -> 벌리고 물러났다 다시 (%d/%d)' % (head, attempt + 1, PICK_RETRY))
                    yield from grip(L.GRIP[item][0], 0.4)
                    yield from arm_go(1.5, steps[1][2])
                if HELD[0] == key:
                    note += (yield from run_steps(steps[ia + 1:-1], key))
                    z = OBJ[key]['node'].getPosition()[2]
                    lifted = z > OBJ[key]['p0'][2] + 0.02
                    PICKSTAT.append((item, tries, True, lifted))
                    log('%s: 든 뒤 정답 확인: 물건 높이 %+.1f cm -> %s' % (head, 100 * (z - OBJ[key]['p0'][2]), '들림' if lifted else '안 들림(놓침)'))
                else:
                    PICKSTAT.append((item, tries, False, False))
            else:
                note = yield from run_steps(steps[:-1], key, expect_tool=pk['tool'])
            if HELD[0] != key:
                yield from grip(L.GRIP[item][0], 0.3)
                yield from arm_go(3.0, [L.FOLD])
                RESULT.append((item, t, seat, 'FAIL', '; '.join(note)))
                if REAL:      # 실물형: 다시 시도까지 실패하면 보고하고 다음 물건으로 (성공률을 재려고)
                    log('%s: 집기 %d번 모두 빈손 -> 이 물건은 건너뜀' % (head, 1 + PICK_RETRY))
                    continue
                ABORT[0] = '%s: 집기 실패' % head
                break
            yield from arm_async(steps[-1][1], steps[-1][2])     # 운반 자세는 이동과 동시에
            rec['pick'] = sup.getTime() - tp
            label(head + ' - carry to table %d seat %d' % (t, seat))
        r = yield from drive_to(L.seat_goals(item, k, t, seat), '%s: %d번 식탁 자리 %d 옆으로' % (head, t, seat))
        if r['status'] == 'dropped':
            # 물체 지도 모드(semmap_hook 운반 확인): 운반 중 손에서 빠짐 -> 팔 접고, 식기함의 같은 물건 다른 하나로 다시 (한 번)
            RESULT.append((item, t, seat, 'FAIL', '운반 중 떨어뜨림 (%s)' % r.get('why', '')))
            yield from grip(L.GRIP[item][0], 0.3)
            yield from arm_async(2.0, [L.FOLD])
            if (item, t, seat) not in REPICKED:
                REPICKED.add((item, t, seat))
                tasks.insert(n + 1, (item, 1 - k, t, seat))
                DROPPED_IDX.append(n)
                log('%s: 운반 중 떨어뜨림 -> 식기함에서 다른 %s 로 다시' % (head, NAMES_KO[item]))
            continue
        rec['carry'], rec['park2'], rec['err2'] = r['t_move'], r['t_park'], r['err']
        if r['status'] not in ('ok', 'tolerance'):
            ABORT[0] = '%s: 자리로 가다 %s' % (head, r['status'])
            break
        pose = limo_pose()
        if REAL:
            t_la = sup.getTime()
            la, lp = yield from lidar_align(r['goal'], '%s 자리' % head)
            rec['park2'] += sup.getTime() - t_la
            rec['lidar2'] = la
            if lp is not None:
                pose = lp
            rec['err2'] = gt_err(r['goal'])
        log('%s: 자리 옆 %s (%.3f, %.3f, %.1f) 오차 %.1f cm %.1f 도%s' % (head, r['status'], *pose, 100 * r['err'][0], r['err'][1], pose_err_text()))
        label(head + ' - place')
        tq = sup.getTime()
        try:
            pl = L.plan_place(item, k, t, seat, pose, pk)
        except ValueError as e:
            log('PLACE PLAN REFUSED %s: %s' % (key, e))
            RESULT.append((item, t, seat, 'FAIL', 'place plan: %s' % e))
            ABORT[0] = '%s: 놓기 계획 실패' % head
            break
        if pl.get('tilt'):
            note.append('놓기 기울기 시범보다 %d도 덜 숙임' % pl['tilt'])
        steps = pl['steps']
        yield from run_steps(steps[:-1], key)
        rec['place'] = sup.getTime() - tq
        rec['fold'] = steps[-1][1] / ARM_SPEED
        yield from arm_async(steps[-1][1], steps[-1][2])     # 팔 접기는 다음 이동과 동시에 (팔은 이미 식탁 위로 들려 있음)
        rec['t1'] = sup.getTime()
        TIMES.append(rec)
        RESULT.append((item, t, seat, 'DONE', '; '.join(note)))
    T_SET = sup.getTime() - T0
    tasks[:] = [t_ for i_, t_ in enumerate(tasks) if i_ not in DROPPED_IDX]   # 떨어뜨려 다시 집은 작업은 다시 한 것으로 판정
    FINAL_TASKS[:] = tasks
    if ABORT[0]:
        log('중단: %s (반복하지 않고 멈춤)' % ABORT[0])
        label('STOPPED: %s' % ABORT[0])
        yield from wait(1.0)
        judge(tasks, T_SET, None)
        return
    label('done - go home')
    r = yield from drive_to([L.HOME], '홈으로')
    yield from arm_wait()
    T_HOME = sup.getTime() - T0
    log('세팅 %.1f s, 홈까지 %.1f s (시뮬)' % (T_SET, T_HOME))
    yield from wait(1.0)
    judge(tasks, T_SET, T_HOME)
    label('done: %s, %.0f s' % (SUMMARY[0], T_SET))


SUMMARY = ['']


def time_table(T_SET, T_HOME):
    cols = ('move', 'park1', 'pick', 'carry', 'park2', 'place', 'fold')
    lines = ['TIME (sim s)  item        move  park(holder)  pick  carry  park(seat)  place  fold(동시)  item total  park err holder/seat']
    for r in TIMES:
        tot = r['t1'] - r['t0']
        lines.append('TIME  t%d seat%d %-10s %5.1f  %5.1f  %5.1f  %5.1f  %5.1f  %5.1f  %5.1f   %5.1f   %.1fcm/%.1fdeg  %.1fcm/%.1fdeg' % (
            r['table'], r['seat'], r['item'], *[r.get(c, 0.0) for c in cols], tot,
            100 * r['err1'][0], r['err1'][1], 100 * r['err2'][0], r['err2'][1]))
    if TIMES:
        s = {c: sum(r.get(c, 0.0) for r in TIMES) for c in cols}
        lines.append('TIME  sum              %5.1f  %5.1f  %5.1f  %5.1f  %5.1f  %5.1f  (%5.1f)' % tuple(s[c] for c in cols))
    if any('phases' in r for r in TIMES):   # 인식 집기 안의 단계 (pick 을 나눔)
        lines.append('TIME  pick 나눔 (sim s)  item        넓게보기  가까이보기  쥐기  확인·들기  들기·운반자세')
        for r in TIMES:
            ph = r.get('phases', {})
            rest = r.get('pick', 0.0) - sum(ph.values())
            lines.append('TIME  pick 나눔  %-10s %6.1f  %6.1f  %6.1f  %6.1f  %6.1f' % (
                r['item'], ph.get('look1', 0.0), ph.get('look2', 0.0), ph.get('grasp', 0.0), ph.get('check', 0.0), rest))
    lines.append('TIME  setting total (start -> last place) %.1f s%s' % (T_SET, '' if T_HOME is None else ', with return home %.1f s' % T_HOME))
    return lines


def judge(tasks, T_SET=0.0, T_HOME=None):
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
    lines += time_table(T_SET, T_HOME)
    if REAL:
        for it in ('plate', 'cup', 'spoon', 'chopsticks'):
            rows = [r_ for r_ in PICKSTAT if r_[0] == it]
            if rows:
                lines.append('PICK %-10s 집기 %d번: 그리퍼 판정 잡음 %d, 실제로 들림 %d, 시도 합 %d' % (
                    it, len(rows), sum(r_[2] for r_ in rows), sum(r_[3] for r_ in rows), sum(r_[1] for r_ in rows)))
        for a_ in ALIGN_LOG:
            lines.append('ALIGN %s: 라이다 맞추기 %d번째에 %s (%.1f s)' % (a_[0], a_[1], a_[3], a_[2]))
    if REAL and EST['n']:
        lines.append('LOC  위치 추정 오차 정답 대비: 평균 %.1f cm, 최대 %.1f cm (%d 스텝)' % (
            100 * EST['sum_err'] / EST['n'], 100 * EST['max_err'], EST['n']))
    if ABORT[0]:
        lines.append('STOPPED: %s' % ABORT[0])
    lines += SMH.summary_lines() if SEMMAP else []
    lines.append('SUMMARY: %s' % SUMMARY[0])
    for l_ in lines:
        log(l_)
    out = os.environ.get('SCEN_RESULT')
    if out:
        open(out, 'w').write('\n'.join(lines) + '\n')


def top_shot(path):
    # 식기함(위)부터 식탁 2(오른쪽 끝)까지 다 보이게: 가로 약 3.7 m, 세로 약 2 m
    view.getField('position').setSFVec3f([float(os.environ.get('SCEN_TOP_X', '-0.22')), float(os.environ.get('SCEN_TOP_Y', '-1.22')),
                                          float(os.environ.get('SCEN_TOP_H', '4.7'))])
    view.getField('orientation').setSFRotation([0, 1, 0, math.pi / 2])
    view.getField('fieldOfView').setSFFloat(0.785)
    for _ in range(30):
        sup.step(DT)
    sup.exportImage(path, 95)
    for _ in range(10):
        sup.step(DT)
    log('top-down capture: %s' % path)


WAIT_ORDER = os.environ.get('SCEN_WAIT_ORDER') == '1'


def restock():
    """다음 주문 전: 물건을 모두 처음 자리로 (식기함 다시 채우기), 결과 기록 비우기."""
    if HELD[0]:
        detach()
    for key, o in OBJ.items():
        o['tr'].setSFVec3f(o['p0'])
        o['rot'].setSFRotation(o['r0'])
        o['node'].resetPhysics()
    for lst in (RESULT, PICKSTAT, FINAL_TASKS, DROPPED_IDX, ALIGN_LOG, STOPS):
        del lst[:]
    PHASES.clear()
    SUMMARY[0] = ''
    ABORT[0] = None


def main():
    # ROS 쪽 준비 (컨트롤러가 켜질 때까지)
    t0 = time.time()
    while sup.step(DT) != -1:
        spin_some()
        obj_step()
        if 'joint1' in JS and pub_arm.get_subscription_count() > 0 and pub_vel.get_subscription_count() > 0 \
                and pub_grip.get_subscription_count() > 0 and (not REAL or SEMMAP or TF_BUF.can_transform('map', 'base_link', rclpy.time.Time())):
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
                spin_some()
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
            spin_some()
            obj_step()
            view_step()
        log('주문 받음: "%s"' % (ORDER_MSG[0] if ORDER_MSG else ''))
    task = setting_task() if not SEMMAP else SMH.then(SMH.startup(sup, cmd, limo_pose, log, wait), setting_task, log)
    done = False
    while sup.step(DT) != -1:
        spin_some()
        obj_step()
        view_step()
        if done and WAIT_ORDER and len(ORDER_MSG) > 1:          # 앞 주문이 중간에 멈췄어도 다음 주문은 받는다 (restock 이 멈춤 상태를 지움)
            # 11/18 (5) 다음 주문: 식기함을 다시 채우고(쓴 물건을 처음 자리로 = 사람이 채운 것으로 봄) 위치 찾기 없이 이어서
            ORDER_MSG.pop(0)
            log('다음 주문 받음: "%s" -> 식기함 다시 채움 (시뮬 감독이 쓴 물건을 처음 자리로)' % ORDER_MSG[0])
            restock()
            task = setting_task()
            done = False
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
                if os.environ.get('SCEN_EXIT_AT_END') == '1' and not WAIT_ORDER:
                    break
                if WAIT_ORDER:
                    log('다음 주문 기다리는 중 (/ts/order). 끝내려면 Webots 창을 닫거나 Ctrl+C')
                    label('waiting for next order (/ts/order)')


main()
