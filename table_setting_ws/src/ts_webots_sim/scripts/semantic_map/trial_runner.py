"""물체 지도 모드 시험 (Webots 감독 controller, scenario_sup 에 붙음). 한 번 띄운 시뮬에서 여러 번 시험한다 (11/18).

TRIAL=loc : 무작위 출발(방 안, 방향 무작위) N 번. LIMO 를 순간 이동 -> /localize/start (TRIAL_METHOD=scan|amcl) -> 끝날 때까지
            -> 정답(감독) 과 TF map->base_link 비교. 성공 = 10 cm·5도 안.
TRIAL=obj : 조건마다 (TRIAL_CONDS="table1:0.1,0,0|table1:0,0,10|holder:0.2,0,0|none"): 물체 지도 처음 값으로 되돌림 -> 물체를 옮김
            -> 물체에서 1~2.3 m 떨어진 무작위 자리로 LIMO 이동 -> 위치 찾기 -> 물체 쪽으로 돌아봄 -> 25 s 동안 기다리며
            갱신 시각·갱신 자세·다른 물체 잘못 갱신을 기록.
결과: TRIAL_OUT (json 줄). 정답 기록용으로만 감독 위치를 읽는다 (위치 찾기·물체 지도 노드는 정답을 모른다).
"""
import json
import math
import os
import sys
import time

from controller import Supervisor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..'))
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
import rclpy.parameter  # noqa: E402
from rclpy.qos import QoSDurabilityPolicy, QoSProfile  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from geometry_msgs.msg import TwistStamped  # noqa: E402
import tf2_ros  # noqa: E402
import sim_setup as SS  # noqa: E402
import semmap_core as C  # noqa: E402

sup = Supervisor()
DT = int(sup.getBasicTimeStep())
limo = sup.getFromDef('LIMO')
rclpy.init()
node = rclpy.create_node('semmap_trials', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
LATCH = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
TFB = tf2_ros.Buffer()
TFL = tf2_ros.TransformListener(TFB, node)
pub_start = node.create_publisher(String, '/localize/start', 10)
pub_reset = node.create_publisher(String, '/semantic_map/reset', 10)
pub_vel = node.create_publisher(TwistStamped, '/diffdrive_controller/cmd_vel', 10)
ST = {'loc': None, 'obj': None, 'obs': []}
node.create_subscription(String, '/localize/state', lambda m: ST.__setitem__('loc', json.loads(m.data)), LATCH)
node.create_subscription(String, '/semantic_map/objects', lambda m: ST.__setitem__('obj', json.loads(m.data)), LATCH)
node.create_subscription(String, '/semantic_map/observations', lambda m: ST['obs'].append(json.loads(m.data)), 100)
OUT = os.environ.get('TRIAL_OUT', '/tmp/semmap_trials.jsonl')
MOVER = SS.Mover(sup)


def step(n=1):
    for _ in range(n):
        if sup.step(DT) == -1:
            sys.exit(0)
        for _ in range(4):
            rclpy.spin_once(node, timeout_sec=0)


def wait(sec):
    t_end = sup.getTime() + sec
    while sup.getTime() < t_end:
        step()


def gt():
    p = limo.getPosition()
    R = limo.getOrientation()
    return (p[0], p[1], math.degrees(math.atan2(R[3], R[0])))


def est():
    try:
        t = TFB.lookup_transform('map', 'base_link', rclpy.time.Time())
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
    except Exception:
        return None


def err(e, g):
    if e is None:
        return (9.9, 180.0)
    return (math.hypot(e[0] - g[0], e[1] - g[1]), abs(C.wrap_deg(e[2] - g[2])))


def cmd(v, w):
    m = TwistStamped()
    m.header.stamp = node.get_clock().now().to_msg()
    m.header.frame_id = 'base_link'
    m.twist.linear.x, m.twist.angular.z = float(v), float(w)
    pub_vel.publish(m)


def write(rec):
    with open(OUT, 'a') as f:
        f.write(json.dumps(rec) + '\n')
    print('TRIAL ' + json.dumps(rec), flush=True)


def localize(method, t_lim=150.0):
    """위치 찾기 한 번. 반환 (상태 dict, 걸린 시뮬 s)."""
    t0 = sup.getTime()
    w0 = time.time()
    pub_start.publish(String(data=method))
    while sup.getTime() - t0 < t_lim or time.time() - w0 < 120:   # 스캔 맞추기 계산(벽시계 1~5 s) 동안 fast 모드 시뮬 시간이 많이 흐를 수 있음
        step()
        s = ST['loc']
        if s and s.get('t_start', -1) >= t0 - 0.5 and s.get('state') in ('converged', 'failed'):
            return s, sup.getTime() - t0
    return {'state': 'timeout'}, sup.getTime() - t0


def teleport(pose):
    cmd(0, 0)
    SS.place_robot(sup, pose)
    step(3)
    SS.place_robot(sup, pose)
    wait(1.0)


def trial_loc():
    rng = np.random.default_rng(int(os.environ.get('TRIAL_SEED', '1')))
    method = os.environ.get('TRIAL_METHOD', 'scan')
    moves = SS.parse_moves(os.environ.get('TRIAL_MOVES', ''))
    MOVER.move(moves)
    wait(2.0)
    for i in range(int(os.environ.get('TRIAL_N', '20'))):
        start = SS.free_start(rng, moves)
        teleport(start)
        s, dt = localize(method)
        g, e = gt(), est()
        ep, ey = err(e, g)
        wait(2.0)                                         # 수렴 뒤 2 s 유지되는가
        ep2, ey2 = err(est(), gt())
        ok = s.get('state') == 'converged' and ep < 0.10 and ey < 5.0
        write({'trial': 'loc', 'method': method, 'i': i, 'start': [round(v, 3) for v in start], 'state': s.get('state'),
               'ok': bool(ok), 'time': round(dt, 2), 'err_cm': round(100 * ep, 2), 'err_deg': round(ey, 2),
               'err2_cm': round(100 * ep2, 2), 'err2_deg': round(ey2, 2), 'attempt': s.get('attempt'),
               'match': s.get('match'), 'spread': s.get('spread'), 'inlier': s.get('inlier'),
               'false_converged': bool(s.get('state') == 'converged' and not ok)})


def face(target, t_lim=12.0):
    """TF 자세로 target (x, y) 쪽을 보게 제자리 돌기."""
    t_end = sup.getTime() + t_lim
    while sup.getTime() < t_end:
        e = est()
        if e is None:
            step()
            continue
        want = math.degrees(math.atan2(target[1] - e[1], target[0] - e[0]))
        d = C.wrap_deg(want - e[2])
        if abs(d) < 3:
            break
        cmd(0, math.copysign(max(0.12, min(0.3, abs(math.radians(d)) * 1.5)), d))
        step()
    cmd(0, 0)
    wait(0.3)


def trial_obj():
    rng = np.random.default_rng(int(os.environ.get('TRIAL_SEED', '1')))
    conds = os.environ.get('TRIAL_CONDS', 'none').split('|')
    reps = int(os.environ.get('TRIAL_REPS', '2'))
    hold = float(os.environ.get('TRIAL_HOLD', '25'))
    for cond in conds:
        moves = {} if cond == 'none' else SS.parse_moves(cond)
        target = list(moves)[0] if moves else os.environ.get('TRIAL_LOOK', 'table1')
        for rep in range(reps):
            cmd(0, 0)
            MOVER.move(moves)
            truth = SS.actual_pose(target, moves.get(target, (0, 0, 0)))
            # LIMO: 물체에서 1~2.3 m
            while True:
                st = SS.free_start(rng, moves)
                dd = math.hypot(st[0] - truth[0], st[1] - truth[1])
                if 1.0 <= dd <= 2.3:
                    break
            teleport(st)
            pub_reset.publish(String(data=''))
            wait(1.0)
            ST['obs'] = []
            s, tl = localize('scan')
            loc_err = err(est(), gt())
            t_loc = sup.getTime()
            ev0 = len((ST['obj'] or {}).get('events', []))
            face(truth[:2])
            t_face = sup.getTime()
            upd_t, upd_pose = None, None
            false_upd = []
            t_end = sup.getTime() + hold
            while sup.getTime() < t_end:
                step()
                evs = (ST['obj'] or {}).get('events', [])
                for ev in evs[ev0:]:
                    if ev[1] == target and upd_t is None and ev[2] == 'update':
                        upd_t, upd_pose = sup.getTime() - t_loc, ev[4]
                    elif ev[1] != target or not moves:
                        false_upd.append(ev[1])
                ev0 = len(evs)
                if upd_t is not None and moves and sup.getTime() - t_face > 3:
                    break
            cur = (ST['obj'] or {}).get('objects', {}).get(target, {}).get('pose')
            goods = [o for o in ST['obs'] if o['name'] == target and o.get('good')]
            meas_err = [math.hypot(o['pose'][0] - truth[0], o['pose'][1] - truth[1]) for o in goods]
            meas_yaw = [abs(C.wrap_deg(o['pose'][2] - truth[2])) for o in goods]
            # 옮기지 않은 물체 중 갱신된 것 (이번 시험에서)
            rec = {'trial': 'obj', 'tag': os.environ.get('TRIAL_TAG', ''), 'cond': cond, 'rep': rep, 'target': target, 'truth': [round(v, 3) for v in truth],
                   'start': [round(v, 3) for v in st], 'loc': s.get('state'), 'loc_err_cm': round(100 * loc_err[0], 2),
                   'loc_err_deg': round(loc_err[1], 2), 't_loc': round(tl, 1),
                   'updated': upd_t is not None, 't_update': None if upd_t is None else round(upd_t, 2),
                   'map_pose': cur, 'map_err_cm': None if cur is None else round(100 * math.hypot(cur[0] - truth[0], cur[1] - truth[1]), 2),
                   'map_err_deg': None if cur is None else round(abs(C.wrap_deg(cur[2] - truth[2])), 2),
                   'n_good_obs': len(goods), 'meas_err_cm_med': None if not meas_err else round(100 * float(np.median(meas_err)), 2),
                   'meas_err_cm_max': None if not meas_err else round(100 * max(meas_err), 2),
                   'meas_yaw_max': None if not meas_yaw else round(max(meas_yaw), 2),
                   'false_updates': false_upd,
                   'srcs': sorted({s_ for o in goods for s_ in o.get('src', [])}),
                   'n_legs_med': None if not goods else float(np.median([o['n_legs'] for o in goods]))}
            write(rec)


def trial_map():
    """slam_toolbox 지도 만들기 (비교 시험용): 식탁·식기함을 방 밖으로 치우고 (실물: 치운 방에서 한 번), 방 가운데에서 돌고 움직인 뒤 저장."""
    MOVER.move({n: (30.0, 0.0, 0.0) for n in SS.NOMINAL})
    teleport((-1.1, -1.3, 0.0))
    wait(3.0)
    def drive(v, w, sec):
        t_end = sup.getTime() + sec
        while sup.getTime() < t_end:
            cmd(v, w)
            step()
        cmd(0, 0)
        wait(1.0)
    drive(0, 0.4, 2 * math.pi / 0.4)
    drive(0.15, 0, 5.0)
    drive(0, 0.4, 2 * math.pi / 0.4)
    drive(0, 0.4, math.pi / 0.4)
    drive(0.15, 0, 10.0)
    drive(0, 0.4, 2 * math.pi / 0.4)
    from slam_toolbox.srv import SerializePoseGraph
    cl = node.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
    while not cl.wait_for_service(timeout_sec=0.1):
        step()
    fut = cl.call_async(SerializePoseGraph.Request(filename=os.environ.get('SEMMAP_SLAM_MAP', '/tmp/ts_semmap_slam')))
    while not fut.done():
        step()
    print('SERIALIZED', fut.result(), flush=True)
    MOVER.move({})
    wait(1.0)


def ready(t_wall=240.0):
    """주행 컨트롤러가 켜지고(odom 이 나오고) TF odom->base_link 가 있을 때까지. 안 되면 종료 코드 3 (실행 스크립트가 다시 띄움)."""
    t0 = time.time()
    while time.time() - t0 < t_wall:
        step()
        if pub_vel.get_subscription_count() > 0 and TFB.can_transform('odom', 'base_link', rclpy.time.Time()) and \
                node.count_publishers('/joint_states') > 0:
            # /clock 이 이 시뮬 시간과 맞는가 (Ros2Supervisor 가 다른 Webots 에 붙으면 남의 시계가 나옴 -> 다시 띄움)
            wait(1.0)
            t_ck = time.time()
            while node.get_clock().now().nanoseconds == 0 and time.time() - t_ck < 90:   # /clock 이 아직 안 옴 (Ros2Supervisor 가 늦게 붙음)
                step()
            ck = node.get_clock().now().nanoseconds * 1e-9
            if abs(ck - sup.getTime()) > 2.0:
                print('CLOCK MISMATCH ros %.1f vs webots %.1f -> 종료' % (ck, sup.getTime()), flush=True)
                sys.exit(3)
            return True
    print('NOT READY (주행 컨트롤러·TF 없음) -> 종료', flush=True)
    sys.exit(3)


def main():
    ready()
    wait(float(os.environ.get('TRIAL_WARMUP', '5')))
    mode = os.environ.get('TRIAL', 'loc')
    if mode == 'loc':
        trial_loc()
    elif mode == 'map':
        trial_map()
    else:
        trial_obj()
    cmd(0, 0)
    print('TRIALS DONE', flush=True)
    if os.environ.get('TRIAL_QUIT', '1') == '1':
        sup.simulationQuit(0)


main()
