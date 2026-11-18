"""시나리오 실행기(controllers/scenario_runner) 와 물체 지도를 잇는 곳 (SCEN_SEMMAP=1 일 때만, 11/18).

실행기 쪽 연결은 몇 줄뿐이다: setup_world(sup) / attach(node, L) / startup(...) 생성기 / 준비 확인 조건.
하는 일:
  1. setup_world: 시험용으로 LIMO 를 출발 자세(SEMMAP_START 또는 무작위 SEMMAP_SEED)로, 식탁·식기함을 SEMMAP_MOVES 만큼 옮김 (sim_setup.py).
  2. attach: scenario_layout(L) 의 배치 계산을 "물체 지도 자세" 로 옮겨 계산하게 바꾼다 (강체 변환 T = 지도 자세 ∘ 배치 자세⁻¹).
     로봇·팔과 물체 사이 관계는 물체가 옮겨져도 같다. 그래서 계획은 배치 좌표에서 그대로 하고, 들어오고 나가는 자세만 바꾼다:
       - 서는 자리 (STATIONS, seat_goals) : 배치 좌표 -> 지도 좌표 (T)
       - plan_pick / plan_place 에 주는 로봇 자세 : 지도 -> 배치 좌표 (T⁻¹), 결과 손끝 위치는 다시 지도 좌표로
       - seat_frame / spot (판정·자리 위치), leg_points (라이다 다리 맞추기) : 지도 좌표
       - blocked / clearance (경로 충돌 확인) : 돌아간 사각형(물체 지도 자세)으로
     물체 지도 메시지가 올 때마다 T 를 다시 계산한다 (주차 목표·자리 위치가 새 자세로 다시 계산됨).
  3. startup: 시작 -> 위치 찾기(/localize/start scan) -> 식기함 찾기(물체 지도가 식기함을 이번 실행에서 확인·갱신할 때까지,
     못 보면 식기함 쪽으로 돌아보기 -> 그래도 못 보면 한 바퀴) -> 기존 흐름.
"""
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import semmap_core as C  # noqa: E402
import sim_setup as SS  # noqa: E402
import s2r as S2R  # noqa: E402
import numpy as np  # noqa: E402

NOMINAL = SS.NOMINAL
DROP_WATCH = os.environ.get('SEMMAP_DROP_WATCH', '1') == '1'
CAM_DECIDES = os.environ.get('SEMMAP_CAM_DROP', '0') == '1'    # 손목 카메라 판정으로도 멈출지 (기본 끔: 시험에서 잘못 판정이 나와 기록만)
ST = {'objects': None, 'loc': None, 'obs_holder': 0, 't_loc': None, 'T': {}, 'log': None, 'ver': 0, 'conf': {}, 'pend': {}}
VIEW_FAR, VIEW_DIST = 2.2, 1.3      # 이보다 멀면 보러 감, 보는 자리 거리 (m)
_DEPTH = [0]


def setup_world(sup):
    """시험용: 출발 자세·물체 옮기기 (실행기 OBJ 가 처음 위치를 읽기 전에)."""
    moves = SS.parse_moves(os.environ.get('SEMMAP_MOVES', ''))
    if os.environ.get('SEMMAP_RANDOM'):     # 무작위 시험 (11/18 (3)): 식탁 1·2, 식기함을 ±0.3 m·±20도 (지나갈 틈·벽 확인)
        import numpy as np
        rng_ = np.random.default_rng(int(os.environ['SEMMAP_RANDOM']))
        only = None
        if os.environ.get('SEMMAP_RANDOM_ONE') == '1':
            # 11/18 (5) 리드: 가구 하나가 옮겨지면 다른 가구와의 상대 배치로 어느 것이 옮겨졌는지 판단 -> 무작위로 하나만 옮김
            only = sorted(NOMINAL)[int(rng_.integers(len(NOMINAL)))]
        if os.environ.get('SEMMAP_LAYOUT') == 'random':      # 11/19 리드: 완전 무작위 배치 (4 x 5 m, 0~360도)
            moves, ST['impossible'] = SS.random_layout(rng_)
        else:
            moves = SS.random_moves(rng_, only=only)
    if moves:
        SS.Mover(sup).move(moves)
    st = os.environ.get('SEMMAP_START', '')
    if st:
        pose = tuple(float(v) for v in st.split(','))
    elif os.environ.get('SEMMAP_SEED'):
        import numpy as np
        pose = SS.free_start(np.random.default_rng(int(os.environ['SEMMAP_SEED'])), moves)
    else:
        pose = None
    if pose is not None:
        SS.place_robot(sup, pose)
    ST['moves'] = moves
    print('[semmap] 출발 %s, 옮김 %s' % (pose, moves), flush=True)
    return pose, moves


# ---------------------------------------------------------------- 배치 계산 옮기기
def _T(name):
    return ST['T'].get(name, (1.0, 0.0, 0.0, 0.0, 0.0))


def _recompute():
    objs = (ST['objects'] or {}).get('objects', {})
    T = {}
    for name, nom in NOMINAL.items():
        if name in objs:
            T[name] = C.delta(nom, objs[name]['pose'])
    ST['T'] = T


class _Nominal:
    def __enter__(self):
        _DEPTH[0] += 1

    def __exit__(self, *a):
        _DEPTH[0] -= 1


class _Stations(dict):
    def __getitem__(self, k):
        v = dict.__getitem__(self, k)
        if _DEPTH[0] > 0:
            return v
        return C.apply_delta(_T('holder'), v)


def attach(node, L, log=print, G=None):
    """G = 실행기 globals(): drive_to 를 감싸 '가는 동안 목표 물체 자세가 갱신되면 새 목표로 한 번 더' 를 넣는다."""
    from rclpy.qos import QoSDurabilityPolicy, QoSProfile
    from std_msgs.msg import String
    latch = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
    ST['log'] = log
    ST['node'] = node
    ST['pub_start'] = node.create_publisher(String, '/localize/start', 10)
    ST['pub_held'] = node.create_publisher(String, '/ts/sim/held', 10)          # 시뮬 라이다 가림 (limo_sensors_ekf)
    ST['pub_search'] = node.create_publisher(String, '/semantic_map/search', 10)
    ST['pub_reset'] = node.create_publisher(String, '/semantic_map/reset', 10)

    def on_obj(m):
        ST['objects'] = json.loads(m.data)
        old = dict(ST['T'])
        _recompute()
        for k, v in ST['T'].items():
            if k not in old or max(abs(a - b) for a, b in zip(v, old[k])) > 1e-6:
                p = ST['objects']['objects'][k]['pose']
                log('[물체 지도] %s 자세 (%.3f, %.3f, %.1f도) -> 주차 목표·자리 위치를 이 자세로 다시 계산' % (k, p[0], p[1], p[2]))

    def on_loc(m):
        ST['loc'] = json.loads(m.data)

    def on_obs(m):
        o = json.loads(m.data)
        if o['name'] == 'holder' and o.get('result') in ('confirm', 'update', 'pending'):
            ST['obs_holder'] += 1
        if o.get('result') in ('confirm', 'update'):
            ST['conf'][o['name']] = ST['conf'].get(o['name'], 0) + 1
        ST['pend'][o['name']] = o.get('result') == 'pending'
    node.create_subscription(String, '/semantic_map/objects', on_obj, latch)
    node.create_subscription(String, '/localize/state', on_loc, latch)
    node.create_subscription(String, '/semantic_map/observations', on_obs, 50)
    _patch(L)
    ST['L'] = L
    ST['G'] = G      # drive_to 는 실행기에서 이 뒤에 정의된다 -> startup() 때 감싼다


def _wrap_drive_to():
    G, L = ST.get('G'), ST['L']
    if G is not None and 'drive_to' in G and not ST.get('drive_to'):
        ST['drive_to_orig'] = G['drive_to']
        G['drive_to'] = _drive_to_wrapper(G['drive_to'], L, ST['log'])
        ST['drive_to'] = True


def _nearest_object(goal):
    best, bn = 9e9, None
    objs = (ST['objects'] or {}).get('objects', {})
    for n, o in objs.items():
        d = math.hypot(o['pose'][0] - goal[0], o['pose'][1] - goal[1])
        if d < best:
            best, bn = d, n
    return bn if best < 1.0 else None


def _snap_placed(what):
    """놓은 물건이 그 뒤에 밀렸는지 보려고 (정답 위치, 기록용): 주행을 시작할 때마다 놓은 물건 위치를 적어 둔다."""
    G = ST.get('G') or {}
    # 집기 전에 밀린 물건 (식기함 위에서 처음 자리 기준 2 cm 넘게): 처음 한 번만 기록
    for key, o in (G.get('OBJ') or {}).items():
        if key in ST.setdefault('moved_before', {}) or key in ST.get('picked', set()):
            continue
        p = o['node'].getPosition()
        dd = math.hypot(p[0] - o['p0'][0], p[1] - o['p0'][1])
        if dd > 0.02:
            ST['moved_before'][key] = (what[:40], round(100 * dd, 1))
    for key in ST.get('placed', []):
        try:
            p = G['OBJ'][key]['node'].getPosition()
        except Exception:  # noqa: BLE001
            continue
        tr = ST.setdefault('trace', {}).setdefault(key[0], [])
        tr.append((what[:40], round(p[0], 3), round(p[1], 3)))


def _drive_to_wrapper(orig, L, log):
    """가는 동안 목표 옆 물체(식기함·식탁)의 자세가 바뀌면 (물체 지도 갱신) 그 변화만큼 목표를 옮겨 한 번 더 간다.
    라이다 다리 맞추기는 지금 물체 지도의 다리로 하므로, 목표도 같은 지도 기준이어야 한다."""
    def drive_to(goals, what, tol=None):
        _snap_placed(what)
        n0 = _nearest_object(goals[0]) if goals else None
        if n0 and ST['conf'].get(n0, 0) == 0:
            # 이번 실행에서 아직 확인 못 한 물체면 먼저 보러 간다 (옮겨졌을 수 있음) -> 그 사이 바뀐 만큼 목표도 옮김
            T0 = ST['T'].get(n0)
            yield from ensure_seen(n0)
            if T0 is not None and ST['T'].get(n0) is not None and ST['T'][n0] != T0:
                goals = [C.apply_delta(ST['T'][n0], C.apply_delta(C.invert_delta(T0), tuple(g))) for g in goals]
                log('[물체 지도] %s 를 보고 자세가 바뀜 -> 목표를 새 자세 기준으로' % n0)
        Ts = {}
        for g in goals:
            n = _nearest_object(g)
            if n:
                Ts[n] = ST['T'].get(n)
        h = (ST.get('G') or {}).get('HELD', [None])[0]
        if h is not None and DROP_WATCH:
            r = yield from watch_drive(orig(goals, what, tol), h)
            if r.get('status') == 'dropped':
                return r
        else:
            r = yield from orig(goals, what, tol)
        if r.get('status') == 'timeout' and not ST.get('retried_' + what):
            # 실행기 주행이 끝점 몇 cm 앞에서 아주 느린 속도로 멈춰 시간 초과가 나는 일이 있었다 (무거운 PC, 막힘 없음) -> 지금 자리에서 한 번 더 계획
            G = ST.get('G') or {}
            ST['retried_' + what] = True
            log('[물체 지도] 주행 시간 초과 (막힘 %s) -> 15 cm 물러나 지금 자리에서 한 번 더' % L.blocked(G['limo_pose'](), 0.0))
            yield from _straight(-0.15)
            r2 = yield from orig(goals, what + ' (시간 초과 뒤 다시)', tol)
            r2['t_move'] += r['t_move'] + r['t_park']
            r = r2
        if r.get('status') in ('blocked', 'nopath') and not ST.get('retried_b_' + what):
            # 위치 추정이 몇 cm 틀려 3 cm 틈 자리 앞에서 '충돌 위험' 으로 멈추는 일 (돌린 식기함, 시험 26번) -> 20 cm 물러나 처음부터 한 번 더
            ST['retried_b_' + what] = True
            log('[물체 지도] 주행 %s -> 20 cm 물러나 처음부터 한 번 더' % r.get('status'))
            yield from _straight(-0.20)
            r2 = yield from orig(goals, what + ' (막힘 뒤 다시)', tol)
            r2['t_move'] += r['t_move'] + r['t_park']
            r = r2
        if r.get('status') not in ('ok', 'tolerance') or r.get('goal') is None:
            G = ST.get('G') or {}
            if 'gt_pose' in G:
                log('[물체 지도] 주행 %s: 정답 자세 %s, 믿는 자세 %s, 막힘 %s' % (r.get('status'), tuple(round(v, 3) for v in G['gt_pose']()),
                                                               tuple(round(v, 3) for v in G['limo_pose']()), L.blocked(G['gt_pose'](), 0.0)))
            return r
        n = _nearest_object(r['goal'])
        if n and Ts.get(n) is not None and ST['T'].get(n) is not None:
            Tnew, Told = ST['T'][n], Ts[n]
            step = C.apply_delta(Tnew, C.apply_delta(C.invert_delta(Told), tuple(r['goal'])))
            dd = math.hypot(step[0] - r['goal'][0], step[1] - r['goal'][1])
            if dd > 0.01 or abs(C.wrap_deg(step[2] - r['goal'][2])) > 1.0:
                log('[물체 지도] 가는 동안 %s 자세가 갱신됨 -> 목표를 %.1f cm 옮겨 다시 주차' % (n, 100 * dd))
                r2 = yield from orig([step], what + ' (물체 지도 갱신 뒤)', tol)
                r2['t_move'] += r['t_move'] + r['t_park']
                return r2
        return r
    return drive_to


# 실물 자리 배치 (rpt-demo demo_runner.yaml items.uv, 11/18): 팔이 LIMO 중심에서 약 0.25 m 까지 닿고 간격 3 cm 라 접시 가운데가 가장자리 안 0.11
REAL_UV = {'plate': [0.0, 0.11], 'cup': [-0.115, 0.11], 'spoon': [0.09, 0.10], 'chopsticks': [0.125, 0.115]}


def _patch(L):
    if S2R.ON and os.environ.get('SEMMAP_REAL_UV', '1') == '1':
        for k_, v_ in REAL_UV.items():
            L.S[k_] = list(v_)
    orig = {n: getattr(L, n) for n in ('seat_frame', 'leg_points', 'plan_pick', 'plan_place', 'seat_goals', 'blocked', 'clearance', 'tasks')}

    def tasks(order=None, people=None, table=None):
        """11/19 붙인 식탁: 1번(작은 번호) 식탁 2명이면 두 번째 사람은 붙은 반쪽(2번)의 자리 1 — 같은 긴 변, 가운데에서 대칭,
        이음새 위가 아니라 각 반쪽 가운데. 붙지 않았으면 그대로."""
        out = orig['tasks'](order, people, table)
        o = ((ST['objects'] or {}).get('objects') or {}).get('table%d' % (table or 1)) or {}
        mate = o.get('pair')
        if not mate:
            return out
        mt = int(mate.replace('table', ''))
        return [(it, k, (mt if seat == 2 else t), (1 if seat == 2 else seat)) for (it, k, t, seat) in out]
    L.tasks = tasks
    L.STATIONS = _Stations(L.STATIONS)

    def seat_frame(t, seat):
        f = orig['seat_frame'](t, seat)
        if _DEPTH[0] > 0:
            return f
        T = _T('table%d' % t)
        c, s = T[0], T[1]
        return {'edge': C.apply_delta(T, f['edge']), 'v': (c * f['v'][0] - s * f['v'][1], s * f['v'][0] + c * f['v'][1]),
                'u': (c * f['u'][0] - s * f['u'][1], s * f['u'][0] + c * f['u'][1])}

    def leg_points():
        out = orig['leg_points']()
        if _DEPTH[0] > 0:
            return out
        return [(n, C.apply_delta(_T(n), p)) for n, p in out]

    def _tool_back(r, T):
        if isinstance(r, dict) and r.get('tool') is not None:
            r = dict(r)
            tl = r['tool']
            xy = C.apply_delta(T, tl[:2])
            r['tool'] = tuple(xy) + tuple(tl[2:])
        return r

    def plan_pick(item, k, pose):
        if _DEPTH[0] > 0:
            return orig['plan_pick'](item, k, pose)
        T = _T('holder')
        with _Nominal():
            r = orig['plan_pick'](item, k, C.apply_delta(C.invert_delta(T), tuple(pose)))
        return _tool_back(r, T)

    def plan_place(item, k, t, seat, pose, pk):
        if _DEPTH[0] > 0:
            return orig['plan_place'](item, k, t, seat, pose, pk)
        T = _T('table%d' % t)
        with _Nominal():
            r = orig['plan_place'](item, k, t, seat, C.apply_delta(C.invert_delta(T), tuple(pose)), pk)
        r = _tool_back(r, T)
        if isinstance(r, dict) and r.get('tool') is not None:     # 팔 닿는 거리 (LIMO 중심 -> 놓는 손끝, 실물 약 0.25 m)
            b = L.to_base(r['tool'][:2], pose)
            ST.setdefault('reach', []).append((item, round(math.hypot(b[0], b[1]), 3), round(abs(b[1]), 3)))
        return r

    def seat_goals(item, k, t, seat):
        if _DEPTH[0] > 0:
            return orig['seat_goals'](item, k, t, seat)
        with _Nominal():
            g = orig['seat_goals'](item, k, t, seat)
        T = _T('table%d' % t)
        return [C.apply_delta(T, p) for p in g]

    def _boxes():
        out = []
        for name, nom in NOMINAL.items():
            T = _T(name)
            p = C.apply_delta(T, nom)
            size = (L.H['size_x'], L.H['size_y']) if name == 'holder' else (L.T['size_x'], L.T['size_y'])
            out.append((name, p, size))
        return out

    def _inside(pts, box, margin=0.0):
        name, p, size = box
        th = math.radians(p[2])
        c, s = math.cos(th), math.sin(th)
        for q in pts:
            dx, dy = q[0] - p[0], q[1] - p[1]
            lx, ly = c * dx + s * dy, -s * dx + c * dy
            if abs(lx) < size[0] / 2 + margin and abs(ly) < size[1] / 2 + margin:
                return True
        return False

    def blocked(pose, margin=L.PATH_MARGIN):
        pts = L._fp_pts(pose, margin)
        for b in _boxes():
            if _inside(pts, b):
                return b[0]
        if 'wall' in L.OBSTACLES:          # 벽 없는 시연장(SCEN_NOWALLS)에는 벽 장애물이 없다
            x0, x1, y0, y1 = L.OBSTACLES['wall']
            for p in pts:
                if x0 < p[0] < x1 and y0 < p[1] < y1:
                    return 'wall'
        for p in pts:
            if not (L.ROOM[0] < p[0] < L.ROOM[1] and L.ROOM[2] < p[1] < L.ROOM[3]):
                return 'room'
        return None

    def clearance(pose):
        best = 9.0
        pts = L._fp_pts(pose)
        for name, p, size in _boxes():
            th = math.radians(p[2])
            c, s = math.cos(th), math.sin(th)
            for q in pts:
                dx, dy = q[0] - p[0], q[1] - p[1]
                lx, ly = c * dx + s * dy, -s * dx + c * dy
                best = min(best, math.hypot(max(abs(lx) - size[0] / 2, 0.0), max(abs(ly) - size[1] / 2, 0.0)))
        return best

    L.seat_frame, L.leg_points, L.plan_pick, L.plan_place, L.seat_goals = seat_frame, leg_points, plan_pick, plan_place, seat_goals
    L.blocked, L.clearance = blocked, clearance
    L.SEMMAP_ORIG = orig


# ---------------------------------------------------------------- 시작 흐름
def startup(sup, cmd, limo_pose, log, wait):
    """생성기 (실행기 main 이 한 스텝마다 next). 위치 찾기 -> 식기함 찾기."""
    from std_msgs.msg import String
    _wrap_drive_to()
    _wrap_s2r()
    t0 = sup.getTime()
    t_w = sup.getTime()
    while ST['node'].get_clock().now().nanoseconds == 0 and sup.getTime() - t_w < 30.0:   # /clock 이 아직 안 왔으면 기다림
        yield
    t0 = sup.getTime()
    ck = ST['node'].get_clock().now().nanoseconds * 1e-9
    if abs(ck - t0) > 2.0:     # Ros2Supervisor 가 다른 Webots 에 붙으면 남의 /clock 이 나온다 (무거울 때 봄)
        log('[물체 지도] /clock %.1f s 와 Webots %.1f s 가 다름 -> 중단 (다시 띄울 것)' % (ck, t0))
        ST['abort'] = 'clock mismatch'
        return
    w0 = time.time()
    log('[물체 지도] 위치 찾기 시작 (제자리 돌며 라이다로 %s)' % ('가구(식기함·식탁 치마)를 찾음' if os.environ.get('SEMMAP_BACKEND') == 'furniture' else '벽 지도에 맞춤'))
    ST['pub_start'].publish(String(data=os.environ.get('SEMMAP_LOC_METHOD', 'scan')))
    t_pub = sup.getTime()
    while True:
        s = ST['loc']
        if s and s.get('t_start', -1) >= t0 - 0.5 and s.get('state') in ('converged', 'failed'):
            break
        if (not s or s.get('state') == 'idle') and sup.getTime() - t_pub > 3.0:   # 위치 찾기 노드가 늦게 켜져 시작 명령을 놓친 경우 다시
            ST['pub_start'].publish(String(data=os.environ.get('SEMMAP_LOC_METHOD', 'scan')))
            t_pub = sup.getTime()
        # 안전 시간: 벽 지도(AMCL)는 180 s. 가구 찾기는 한 바퀴(약 25 s) + 계산 + 옮기기를 최대 7 번 하므로 그 횟수에 맞춰 420 s
        # (위치 노드가 스스로 횟수를 다 쓰면 failed 로 먼저 끝난다. 이것은 노드가 멈췄을 때만 걸리는 안전장치)
        lim = 420 if os.environ.get('SEMMAP_DISCOVER') == '1' else 180
        if sup.getTime() - t0 > lim and time.time() - w0 > lim:    # 시뮬·벽시계 둘 다 (계산 중 fast 모드 시뮬 시간이 빨리 흐름)
            s = {'state': 'timeout'}
            break
        yield
    ST['t_loc'] = sup.getTime() - t0
    log('[물체 지도] 위치 찾기 %s (%.1f s), 자세 %s, 퍼짐 %s, 맞춤 %s' % (s.get('state'), ST['t_loc'], s.get('pose'), s.get('spread'),
                                                           json.dumps(s.get('match'), ensure_ascii=False)))
    ST['loc_match'] = s.get('match')
    if s.get('state') != 'converged':
        ST['abort'] = '위치 찾기 실패'
        return
    # 식기함 찾기
    t1 = sup.getTime()
    yield from ensure_seen('holder')
    ST['t_find'] = sup.getTime() - t1
    hp = ST['objects']['objects']['holder']['pose'] if ST['objects'] else None
    log('[물체 지도] 식기함 찾기 %.1f s, 확인 %d번, 지도 자세 %s' % (ST['t_find'], ST['conf'].get('holder', 0), hp))
    # 차릴 식탁도 물건을 들기 전에 확인한다 (든 접시가 라이다 앞을 가리기 전에, 11/18 (3))
    t1 = sup.getTime()
    table = ST['G']['order_from_env']()[0]
    yield from ensure_seen('table%d' % table)
    ST['t_find_table'] = sup.getTime() - t1
    log('[물체 지도] 식탁 %d 찾기 %.1f s, 확인 %d번' % (table, ST['t_find_table'], ST['conf'].get('table%d' % table, 0)))


def ensure_seen(name):
    """물체가 이번 실행에서 '확인' 또는 '갱신' 될 때까지: 그 자리에서 2 s -> (2.2 m 안이면) 그쪽으로 돌아보기 ->
    저장된 자세에서 1.3 m 떨어진 보는 자리들 (로봇 쪽 방향, ±40도, ±80도) 로 차례로 가서 본다.
    다리가 2개만 보이는 방향(긴 변 쪽에서 일렬)이 있어 한 방향에서 못 볼 수 있다. 끝까지 못 보면 저장된 자세로 계속 (보고)."""
    G, L, log = ST['G'], ST['L'], ST['log']
    limo_pose, cmd, wait = G['limo_pose'], G['cmd'], G['wait']
    sup = G['sup']
    t0 = sup.getTime()

    def ok():
        return ST['conf'].get(name, 0) > 0

    def settle(sec):
        t_end = sup.getTime() + sec
        while sup.getTime() < t_end and not ok():
            yield
        t_end = sup.getTime() + 3.0          # '바뀜 의심(pending)' 이면 3번 연속까지 조금 더
        while sup.getTime() < t_end and ST['pend'].get(name) and not ok():
            yield
        if ok():                             # 측정 메시지가 물체 지도 메시지보다 먼저 올 수 있다 -> 지도 갱신이 닿을 때까지 조금
            t_end = sup.getTime() + 1.0
            while sup.getTime() < t_end:
                yield
    yield from settle(2.0)
    if ok():
        return
    p = ST['objects']['objects'][name]['pose']
    x, y, yaw = limo_pose()
    d = math.hypot(p[0] - x, p[1] - y)
    if d < VIEW_FAR:
        want = math.degrees(math.atan2(p[1] - y, p[0] - x))
        h = G['HELD'][0]
        if h is not None and h[0] == 'plate':      # 쥔 접시가 앞을 가림 -> 옆으로 보기
            want = want + 60.0 if abs(C.wrap_deg(want + 60.0 - yaw)) < abs(C.wrap_deg(want - 60.0 - yaw)) else want - 60.0
        if L.sweep_free((x, y, yaw), want):
            log('[물체 지도] %s 확인 전 -> 그쪽으로 돌아보기' % name)
            t_end = sup.getTime() + 15
            while sup.getTime() < t_end:
                e = C.wrap_deg(want - limo_pose()[2])
                if abs(e) < 4:
                    break
                cmd(0.0, math.copysign(max(0.15, min(0.4, abs(math.radians(e)) * 1.2)), e))
                yield
            cmd(0.0, 0.0)
            yield from settle(3.0)
            if ok():
                return
    base = math.atan2(y - p[1], x - p[0])
    for da in (0, 50, -50):
        a = base + math.radians(da)
        vx, vy = p[0] + VIEW_DIST * math.cos(a), p[1] + VIEW_DIST * math.sin(a)
        vp = (vx, vy, math.degrees(math.atan2(p[1] - vy, p[0] - vx)))
        h = G['HELD'][0]
        if h is not None and h[0] == 'plate':
            # 쥔 접시가 라이다 앞 ±35도를 가린다 -> 물체가 옆(60도)에 오게 비스듬히 선다
            vp = (vx, vy, vp[2] + 60.0)
        if L.blocked(vp, 0.08):
            continue
        log('[물체 지도] %s 확인 전 -> 보는 자리 (%.2f, %.2f, %.0f) 로' % (name, *vp))
        r = yield from ST['drive_to_orig']([vp], '%s 보러' % name, tol=(0.10, 8.0))
        if r.get('status') not in ('ok', 'tolerance'):
            continue
        yield from settle(3.0)
        if ok():
            log('[물체 지도] %s 확인 (%.1f s)' % (name, sup.getTime() - t0))
            return
    found = yield from search(name)
    if not found:
        log('[물체 지도] %s 를 끝내 확인 못 함 (%.1f s) -> 저장된 자세로 계속' % (name, sup.getTime() - t0))
    else:
        yield from settle(1.0)


FURNITURE = os.environ.get('SEMMAP_BACKEND') == 'furniture'


def to_truth_frame(pose):
    """벽 없는 시연장(가구 기준 위치)에서는 지도 원점이 정답 세계와 같다는 보장이 없다 (가구가 다 옮겨지면 식기함 기준 상대 위치만 의미 있음).
    그래서 오차를 잴 때는 지도 자세를 '지도 식기함 -> 정답 식기함' 변환으로 옮겨 비교한다. 벽 있음(AMCL)은 그대로."""
    if not FURNITURE:
        return pose
    o = ((ST['objects'] or {}).get('objects') or {}).get('holder')
    if not o:
        return pose
    tr = SS.actual_pose('holder', ST.get('moves', {}).get('holder', (0, 0, 0)))
    return C.apply_delta(C.delta(tuple(o['pose']), tr), tuple(pose))


def truth_pose(name):
    """정답(실제) 자세. 식탁은 180도 대칭이라 로봇 지도가 반대 방향으로 잡아도 같은 식탁이다 -> 지도 방향에 가까운 쪽으로 (자리 1 이 어느 긴 변인지는
    로봇이 정한 것을 따른다). 식기함은 물건 배치가 비대칭이라 그대로."""
    tr = SS.actual_pose(name, ST.get('moves', {}).get(name, (0, 0, 0)))
    if name.startswith('table'):
        o = ((ST['objects'] or {}).get('objects') or {}).get(name)
        if o:
            mp = to_truth_frame(o['pose'])
            if abs(C.wrap_deg(mp[2] - tr[2])) > 90:
                tr = (tr[0], tr[1], C.wrap_deg(tr[2] + 180.0))
    return tr


def summary_lines():
    out = []
    objs = (ST['objects'] or {}).get('objects', {})
    for n, o in objs.items():
        out.append('SEMMAP object %s pose %s conf %s updated %s' % (n, o['pose'], o.get('confidence'), o.get('updated_at')))
    for e in (ST['objects'] or {}).get('events', []):
        out.append('SEMMAP event %s' % (e,))
    out.append('SEMMAP localize %.1f s, holder find %s s, table find %s s' % (ST.get('t_loc') or -1, ST.get('t_find'), ST.get('t_find_table')))
    out.append('SEMMAP impossible_draws %d' % ST.get('impossible', 0))
    out.append('SEMMAP locmatch %s truth_moved %s' % (json.dumps(ST.get('loc_match'), ensure_ascii=False),
                                                     json.dumps(sorted(n for n, v in ST.get('moves', {}).items() if any(abs(x) > 1e-6 for x in v)))))
    out.append('SEMMAP locstate %s' % json.dumps({k: v for k, v in (ST.get('loc') or {}).items() if k in ('track', 'track_lines')}, ensure_ascii=False))
    for n, o in objs.items():                       # 지도 오차 = 물체 지도 마지막 자세 ↔ 실제(옮긴) 자세
        if n in NOMINAL:
            tr = truth_pose(n)
            op = to_truth_frame(o['pose'])
            out.append('SEMMAP maperr %s %.1f cm %.1f deg moved %.1f cm %.1f deg seen %d' % (
                n, 100 * math.hypot(op[0] - tr[0], op[1] - tr[1]), abs(C.wrap_deg(op[2] - tr[2])),
                100 * math.hypot(tr[0] - NOMINAL[n][0], tr[1] - NOMINAL[n][1]), abs(C.wrap_deg(tr[2] - NOMINAL[n][2])), ST['conf'].get(n, 0)))
    for pk in PARKS:
        out.append('SEMMAP park %s | %s | %.1f cm %.1f deg lat %.1f cm' % pk)
    out.append('SEMMAP edge src %s' % ','.join(EDGE_STAT))
    out.append('SEMMAP edge line %s' % LINE_STAT)
    out.append('SEMMAP reach %s' % ST.get('reach', []))
    _snap_placed('끝')
    out.append('SEMMAP moved_before_pick %s' % ST.get('moved_before', {}))
    out.append('SEMMAP carry watch %s' % ST.get('watch_log', []))
    for it, tr in ST.get('trace', {}).items():
        mv = max((math.hypot(b[1] - a[1], b[2] - a[2]), b[0]) for a, b in zip(tr, tr[1:])) if len(tr) > 1 else (0.0, '')
        out.append('SEMMAP placed %s first %s moved_after_place %.1f cm (%s)' % (it, tr[0][1:], 100 * mv[0], mv[1]))
    out.append('SEMMAP searched %s %s' % (ST.get('searched', []), ST.get('search_t', {})))
    out.append('SEMMAP s2r w_scale %.3f sag_true %.3f comp %s' % (S2R.W_SCALE, S2R.SAG_TRUE, S2R.SAG_COMP))
    # 정답 기준 판정 (위 PASS/FAIL 은 물체 지도 자세로 계산한 자리 기준 -> 지도가 틀리면 판정도 틀림). 정답 = 실제로 옮긴 자세
    G, L = ST.get('G'), ST.get('L')
    try:
        table, people, order = G['order_from_env']()
        ok_n, tasks = 0, (list(G.get('FINAL_TASKS') or []) or L.tasks(order, people, table))
        def _eval(item, kk, t, seat):
            o = G['OBJ'][(item, kk)]
            p = o['node'].getPosition()
            R = G['mat'](o['node'])
            if item in ('plate', 'cup'):
                c = p[:2]
                z_ok = abs(p[2] - L.T['top']) < 0.01
            else:
                ax = [R[0][2], R[1][2], R[2][2]]
                Ln = L.I['chop_len'] if item == 'chopsticks' else L.I['spoon_len']
                c = [p[0] + ax[0] * Ln / 2, p[1] + ax[1] * Ln / 2]
                z_ok = abs(p[2] + ax[2] * Ln / 2 - L.T['top']) < 0.02
            name = 'table%d' % t
            Tt = C.delta(NOMINAL[name], truth_pose(name))
            with _Nominal():
                tgt = C.apply_delta(Tt, L.spot(item, t, seat))
            return math.dist(c, tgt), z_ok
        used = {(it_, k_) for it_, k_, _, _ in tasks}
        for (item, k, t, seat) in tasks:
            e, z_ok = _eval(item, k, t, seat)
            if not (z_ok and e < 0.03) and (item, 1 - k) not in used:
                # 식기함의 같은 물건 두 개 중 옆의 것을 집어 놓은 경우 (마찰 집기, 접시 두 장이 13 cm 사이) -> 그 물건으로 판정
                e2, z2 = _eval(item, 1 - k, t, seat)
                if z2 and e2 < e:
                    e, z_ok = e2, z2
            ok = z_ok and e < 0.03
            ok_n += ok
            out.append('SEMMAP truth %-10s error %.1f cm on table %s -> %s' % (item, 100 * e, z_ok, 'PASS' if ok else 'FAIL'))
        out.append('SEMMAP truth SUMMARY %d/%d (정답 식탁 자세 기준, 위치 오차 3 cm 미만 + 식탁 위)' % (ok_n, len(tasks)))
    except Exception as ex:  # noqa: BLE001
        out.append('SEMMAP truth 판정 실패 %r' % ex)
    return out


def then(first, make_second, log):
    """first 생성기가 끝나면 (실패가 아니면) make_second() 를 이어서."""
    yield from first
    if ST.get('abort'):
        log('중단: %s' % ST['abort'])
        G = ST.get('G') or {}
        if 'judge' in G and ST['abort'] != 'clock mismatch':      # 위치 찾기 실패도 결과(시험 한 번)로 남긴다: 판정·요약을 쓴다
            G['ABORT'][0] = '시작: %s' % ST['abort']
            table, people, order = G['order_from_env']()
            G['judge'](ST['L'].tasks(order, people, table), 0.0, None)
        return
    yield from make_second()


# ---------------------------------------------------------------- 11/18 (3): 실물과의 차이 + 치마 식탁 옆면 주차 + 찾기
def _wrap_s2r():
    """실행기 함수 감싸기 (실행기 파일은 거의 그대로): 바퀴 명령 모델, 접시 쥔 동안 어깨 처짐, 쥔 물건 알림, 식탁 옆면 맞추기, 정답 기준 주차 오차."""
    G, L = ST['G'], ST['L']
    if G is None or ST.get('s2r_wrapped'):
        return
    ST['s2r_wrapped'] = True
    from std_msgs.msg import String
    cmd0 = G['cmd']
    G['cmd'] = lambda v, w: cmd0(*S2R.cmd_model(v, w))
    send0 = G['arm_send']

    def arm_send(T, qs):
        h = G['HELD'][0]
        off = S2R.joint2_offset(h is not None and h[0] == 'plate')
        if off:
            qs = [list(q[:1]) + [q[1] + off] + list(q[2:]) for q in qs]
        return send0(T, qs)
    G['arm_send'] = arm_send
    att0, det0 = G['attach'], G['detach']

    def attach(key):
        ST.setdefault('picked', set()).add(key)
        att0(key)
        ST['pub_held'].publish(String(data=key[0] if G['HELD'][0] else ''))
        if G['HELD'][0]:
            _carry_mode(key[0])

    def detach():
        h = G['HELD'][0]
        _carry_mode(None)
        ST['corr'] = None
        det0()
        ST['pub_held'].publish(String(data=''))
        if h is not None and not ST.pop('dropping', False):
            ST.setdefault('placed', []).append(h)
    G['attach'], G['detach'] = attach, detach
    est0 = G['est_pose']
    ST['est0'] = est0          # 위치 노드 값 그대로 (접시 운반 중 옆면 고침 전)

    def est_pose():
        p_ = est0()
        c_ = ST.get('corr')
        return _compose(c_, p_) if c_ is not None else p_
    G['est_pose'] = est_pose
    if CUTLERY_SQUEEZE > 0:   # 수저: 더 꽉 쥔다 (11/18 화면 시뮬: 운반 중 손에서 빠짐)
        for it, w in (('spoon', 0.012), ('chopsticks', L.I['chop_w'])):
            L.GRIP[it] = (L.GRIP[it][0], L.cmd_for_gap(w - CUTLERY_SQUEEZE))
    ST['carry0'] = {'V_FAST': L.V_FAST, 'W_ROT': L.W_ROT, 'W_PLAN': L.W_PLAN, 'W_MAX': L.W_MAX, 'JOINT_VMAX': G['JOINT_VMAX']}
    if 'taught_legs' in G:
        tl0, lm0, la0 = G['taught_legs'], G['lidar_measure'], G['lidar_align']

        def taught_legs(goal):
            n = _nearest_object(goal)
            if n and _model(n).get('skirt'):
                return _EdgeTask(goal, n)
            return tl0(goal)

        def lidar_measure(taught, n=5, t_lim=3.0):
            if isinstance(taught, _EdgeTask):
                return (yield from edge_measure(taught, n, t_lim))
            return (yield from lm0(taught, n, t_lim))

        def lidar_align(goal, what):
            n = _nearest_object(goal)
            # 물러나 모서리 재기는 식탁만 (식기함에서는 손이 비어 라이다 앞이 안 가려지고 모서리가 그대로 보임)
            if n and n.startswith('table') and _model(n).get('skirt') and EDGE_BACK > 0:
                yield from edge_pre(goal, n, what)
            r = yield from la0(goal, what)
            ST['edge_ref'] = None
            _record_park(goal, what)
            if n and n.startswith('table') and isinstance(r, tuple) and r[1] is not None:
                _table_from_face(n, r[1])
            return r
        G['taught_legs'], G['lidar_measure'], G['lidar_align'] = taught_legs, lidar_measure, lidar_align


def _table_from_face(name, lp):
    """식탁 옆 자리에서 옆면 직선·모서리로 맞춘 뒤: lp = '식탁이 지도 자리에 있다면' 로봇 자세, est = 위치 노드가 말하는 로봇 자세.
    둘이 다르면 지도의 식탁 자세가 실제와 다른 것 (라이다로 15~60 cm 거리에서 잰 옆면이 가장 정확) -> 식탁을 그만큼 옮겨 지도에 넣는다.
    안 하면 지도 속 식탁이 실제 자리에 선 로봇 몸과 겹쳐(무작위 배치 시험: 지도 식탁 5.6 cm 틀림) 그 자리에서 나가는 경로가 없었다."""
    from std_msgs.msg import String
    G = ST['G']
    est = ST.get('est0', G['est_pose'])()     # 접시 운반 중 고침(corr)이 아니라 위치 노드 값과 비교 (놓은 뒤 고침이 풀리면 다시 겹치므로)
    objs = (ST['objects'] or {}).get('objects') or {}
    if name not in objs or est is None:
        return
    D = _compose(tuple(est), _inv(tuple(lp)))          # 지도 식탁 기준 로봇 -> 실제 로봇
    # 옆면 직선으로 믿을 만한 것은 옆면까지 거리(옆면에 수직)와 방향뿐. 옆면을 따라가는 앞뒤는 모서리 판정에 달려 있고
    # 붙인 식탁에서는 직선이 이음새 너머로 이어져 틀릴 수 있다 (검증 시험: 앞뒤로 9.7 cm 잘못 옮겨 접시가 9 cm 빗나감) -> 수직 성분만
    th_ = math.radians(objs[name]['pose'][2])
    n_ = (-math.sin(th_), math.cos(th_))                 # 식탁 긴 변(로컬 x)에 수직
    # 회전은 로봇 자리 둘레로 일어난 것이므로 그 성분은 그대로 두고 평행이동만 수직으로
    c_, s_ = math.cos(math.radians(D[2])), math.sin(math.radians(D[2]))
    px, py = est[0], est[1]
    tx_rot = px - (c_ * px - s_ * py)
    ty_rot = py - (s_ * px + c_ * py)
    rest = (D[0] - tx_rot, D[1] - ty_rot)
    rn = rest[0] * n_[0] + rest[1] * n_[1]
    D = (tx_rot + rn * n_[0], ty_rot + rn * n_[1], D[2])
    if abs(rn) < 0.01 and abs(D[2]) < 0.5:
        return
    if abs(rn) > 0.15 or abs(D[2]) > 8.0:   # 이만큼 다르면 측정이나 위치가 틀린 것 -> 지도는 그대로
        ST['log']('  [식탁 지도] %s 옆면과 지도 차 %.1f cm %.1f도 -> 너무 커서 안 고침' % (name, 100 * rn, D[2]))
        return
    new = json.loads(json.dumps(objs))
    names = [name] + ([objs[name]['pair']] if objs[name].get('pair') in objs else [])   # 붙인 식탁은 두 반쪽을 같이
    for nm in names:
        q = _compose(D, tuple(new[nm]['pose']))
        new[nm]['pose'] = [round(q[0], 4), round(q[1], 4), round(q[2], 2)]
    ST['pub_reset'].publish(String(data=json.dumps(new)))
    ST['log']('  [식탁 지도] %s 를 옆면으로 잰 자리로 (옆면에 수직 %.1f cm, %.1f도) 고침' % ('+'.join(names), 100 * rn, D[2]))


def _model(name):
    o = ((ST['objects'] or {}).get('objects') or {}).get(name)
    return ((ST['objects'] or {}).get('models') or {}).get(o['model'], {}) if o else {}


class _EdgeTask(list):
    """lidar_align 이 '가르친 다리 2개 이상' 으로 보도록 길이 2 인 목록 + 식탁 옆면 정보."""
    def __init__(self, goal, name, need_end=False):
        super().__init__([None, None])
        self.goal, self.name, self.need_end = tuple(goal), name, need_end


def _expected_face(goal, name):
    """goal 자세(지도)에서 본 식탁 옆면 (goal 기준 좌표): 가장 가까운 나란한 변의 두 끝 (x 작은 것, 큰 것)."""
    o = ST['objects']['objects'][name]
    m = _model(name)
    pose = (o['pose'][0], o['pose'][1], math.radians(o['pose'][2]))
    hx, hy = m['size'][0] / 2, m['size'][1] / 2
    cs = C.to_world(np.array([[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]]), pose)
    best = None
    L = ST['L']
    for i in range(4):
        a, b = L.to_base(cs[i], goal), L.to_base(cs[(i + 1) % 4], goal)
        if abs(b[0] - a[0]) < 1e-6:
            continue
        ang = math.atan2(b[1] - a[1], b[0] - a[0])
        if abs(math.cos(ang)) < 0.8:
            continue
        dmin = min(abs(a[1]), abs(b[1]))
        if best is None or dmin < best[0]:
            best = (dmin, a, b) if a[0] < b[0] else (dmin, b, a)
    _, a, b = best
    u = np.array(b) - np.array(a)
    u /= np.linalg.norm(u)
    phi = math.atan2(u[1], u[0])
    d = float(-u[1] * a[0] + u[0] * a[1])          # 원점에서 선까지 (왼쪽 +)
    return {'phi': phi, 'd': d, 'back': np.array(a), 'front': np.array(b)}


def fit_edge(P, side, d_range, tol=0.012, rng=None):
    """rpt-demo demo_runner.fit_edge 와 같은 계산 (RANSAC 직선 + 끊긴 곳 나누기), LIMO 옆(side -1 = 오른쪽)의 곧은 면 하나."""
    P = P[(P[:, 1] * side > 0.05) & (np.abs(P[:, 1]) < 0.6) & (P[:, 0] > -0.3) & (P[:, 0] < 1.5)]
    if len(P) < 8:
        return None
    rng = rng or np.random.default_rng(0)
    best = None
    for _ in range(150):
        i, j = rng.choice(len(P), 2, replace=False)
        v = P[j] - P[i]
        Ln = np.linalg.norm(v)
        if Ln < 0.05:
            continue
        u = v / Ln
        if abs(u[1]) > math.sin(math.radians(40)):
            continue
        if u[0] < 0:
            u = -u
        nrm = np.array([-u[1], u[0]])
        if not (d_range[0] <= abs(float(P[i] @ nrm)) <= d_range[1]):
            continue
        inl = np.abs((P - P[i]) @ nrm) < tol
        if best is None or inl.sum() > best.sum():
            best = inl
    if best is None or best.sum() < 8:
        return None
    Q = P[best]
    c = Q.mean(axis=0)
    w, V = np.linalg.eigh(np.cov((Q - c).T))
    u = V[:, 1]
    if u[0] < 0:
        u = -u
    t = (Q - c) @ u
    o = np.argsort(t)
    t, Q = t[o], Q[o]
    segs = np.split(np.arange(len(t)), np.where(np.diff(t) > 0.15)[0] + 1)
    seg = max(segs, key=len)
    if len(seg) < 8:
        return None
    Qs = Q[seg]
    c = Qs.mean(axis=0)
    w, V = np.linalg.eigh(np.cov((Qs - c).T))
    u = V[:, 1]
    if u[0] < 0:
        u = -u
    nrm = np.array([-u[1], u[0]])
    proj = np.sort((Qs - c) @ u)
    hf = 0.5 * float(proj[-1] - proj[-2])
    res = (Qs - c) @ nrm
    return {'phi': math.atan2(u[1], u[0]), 'd': float(c @ nrm), 'front': c + u * (proj[-1] + hf), 'back': c + u * proj[0], 'n': len(Qs),
            'len': float(proj[-1] - proj[0]), 'rms': float(np.sqrt(np.mean(res ** 2)))}


EDGE_STAT = []
EDGE_DBG = os.environ.get('SEMMAP_EDGE_DBG') == '1'
LINE_STAT = []                  # (보인 옆면 길이 m, 직선 잔차 m)
EDGE_MIN_LEN = 0.35
EDGE_MIN_SEEN = 0.15            # 이보다 짧게 보인 직선은 옆면으로 안 씀             # 이보다 짧게 보이면 직선 방향을 믿지 않음


def _near_wall(P, pose, tol=0.04):
    """LIMO 기준 점 -> 지도 벽(방 둘레 직선) tol 안이면 True."""
    L = ST['L']
    if L.NOWALLS:                        # 벽 없는 시연장: 뺄 벽이 없다 (있지도 않은 벽 선 근처의 가구 점을 지우면 안 됨)
        return np.zeros(len(P), bool)
    c, s_ = math.cos(math.radians(pose[2])), math.sin(math.radians(pose[2]))
    X = pose[0] + c * P[:, 0] - s_ * P[:, 1]
    Y = pose[1] + s_ * P[:, 0] + c * P[:, 1]
    W = L.ROOM_WALLS
    return (np.abs(X - L.WALL_X) < tol) | (np.abs(X - W['x0']) < tol) | (np.abs(Y - W['y0']) < tol) | (np.abs(Y - W['y1']) < tol)


def edge_measure(task, n=5, t_lim=3.0):
    """식탁 옆면(치마) 직선으로 goal 기준 지금 자세 (앞 m, 왼쪽 m, 회전 도). 방향·옆은 직선, 앞뒤는 앞 모서리가 실제 끝으로 보일 때만
    (쥔 접시가 라이다 앞을 가리면 앞 모서리가 안 보임 -> 앞뒤는 위치 추정(AMCL) 값)."""
    G, L = ST['G'], ST['L']
    SCAN = G['SCAN']
    exp = _expected_face(task.goal, task.name)
    side = 1.0 if exp['d'] > 0 else -1.0
    lx = 0.103
    got, fx, seq0, t_end = [], [], SCAN['seq'], G['sup'].getTime() + t_lim
    while len(got) < n and G['sup'].getTime() < t_end:
        yield
        if SCAN['seq'] == seq0 or SCAN['msg'] is None:
            continue
        seq0 = SCAN['seq']
        m = SCAN['msg']
        r = np.asarray(m.ranges, float)
        a = m.angle_min + m.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > 0.05) & (r < 1.6)
        if G['HELD'][0] is not None:     # 앞 0.25 m 안 = 쥔 물건 (빈손일 때도 빼면 식기함 옆면 앞쪽이 지워져 18 cm 만 보였다 -> 앞뒤를 위치 추정 값으로, 숟가락 9 mm 빗나감)
            ok &= ~((r < 0.25) & (np.abs(a) < math.radians(45)))
        P = np.stack([lx + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)
        P = P[~_near_wall(P, G['limo_pose']())]   # 벽 점 빼기: 식기함 옆면 직선이 뒤 벽(10 cm)까지 이어져 앞 모서리가 '가림' 으로 나왔다
        f = fit_edge(P, side, (max(0.05, abs(exp['d']) - 0.12), abs(exp['d']) + 0.12))
        if f is None or f['len'] < EDGE_MIN_SEEN:
            # 61~65 cm 옆면이면 적어도 15 cm 는 보여야 한다. 5 cm '직선'(사람 다리·작은 물체)을 옆면으로 써서 자세를 11.6 cm 틀리게
            # 고치고 접시를 식탁 밖에 놓았다 (11/19 시험 B1)
            continue
        th = L.wrap_deg(math.degrees(exp['phi'] - f['phi']))
        # 빈손이면 20 cm 부터 직선 방향을 믿는다 (식기함 옆에서는 라이다 시야 안에 옆면이 25 cm 쯤만 들어와 늘 IMU 값을 써서 숟가락이 1 cm 빗나감)
        if f['len'] < (EDGE_MIN_LEN if G['HELD'][0] is not None else 0.20):
            # 보이는 옆면이 짧으면(쥔 접시가 앞을 가려 옆 20 cm 정도만 보임) 직선 방향이 2~4도 틀림 -> 방향은 위치 추정(IMU·AMCL) 값
            th = L.wrap_deg(G['limo_pose']()[2] - task.goal[2])
        got.append((f['d'], th, f['len'], f['rms']))
        # 모서리(끝)가 진짜 끝인가: 끝 바깥 빔 3개를 직선 연장과 비교. 직선보다 3 cm 넘게 멀거나 비면 진짜 끝,
        # 3 cm 넘게 가까우면 무엇이 가린 것 (쥔 물건 등) -> 안 씀. 직선 위면(모서리가 빔 사이) 지도 기대 끝과 3 cm 안일 때만.
        # 그리고 지도 기대 끝과 6 cm 넘게 다르면 안 씀 (지도 오차 2 cm + 위치 추정 오차 몇 cm 안).
        c, s_ = math.cos(math.radians(th)), math.sin(math.radians(th))
        u_ = np.array([math.cos(f['phi']), math.sin(f['phi'])])
        n_ = np.array([-u_[1], u_[0]])
        for key in ('front', 'back'):
            e = np.asarray(f[key], float)
            ae = math.atan2(e[1], e[0] - lx)
            other = f['back' if key == 'front' else 'front']
            ao = math.atan2(other[1], other[0] - lx)
            if abs(ae) > math.radians(106):
                continue
            dx_e = exp[key][0] - (c * e[0] - s_ * e[1])
            k = int(round((ae - m.angle_min) / m.angle_increment))
            step = 1 if ae > ao else -1
            verdict = 'line'
            for j in range(1, 4):
                kk = k + step * j
                if not (0 <= kk < len(r)):
                    verdict = 'fov'
                    break
                ray = np.array([math.cos(a[kk]), math.sin(a[kk])])
                den = float(ray @ n_)
                r_line = (f['d'] - lx * n_[0]) / den if abs(den) > 1e-3 else 9.0
                rk = r[kk]
                if not (np.isfinite(rk) and rk > 0.05) or (r_line > 0 and rk > r_line + 0.03):
                    verdict = 'end'
                    break
                if r_line > 0 and rk < r_line - 0.03:
                    verdict = 'occluded'
                    break
            if (task.need_end or EDGE_DBG) and len(got) == 1:
                ST['log']('    [끝 확인] %s 끝 (%.3f, %.3f) %.0f도, 판정 %s, 지도 기대와 앞뒤 차 %.1f cm, 보인 길이 %.2f' % (
                    key, e[0], e[1], math.degrees(ae), verdict, 100 * dx_e, f['len']))
            # 진짜 끝(end)이면 12 cm 까지 믿는다 (접시 운반 중엔 AMCL 없이 바퀴·IMU 로 와서 앞뒤 7 cm 까지 틀렸음, 시험 1번)
            if abs(dx_e) > 0.12 or verdict in ('occluded', 'fov') or (verdict == 'line' and abs(dx_e) > 0.03):
                continue
            fx.append(dx_e)
    if len(got) < max(2, n // 2):
        return None
    d = float(np.median([g[0] for g in got]))
    th = float(np.median([g[1] for g in got]))
    LINE_STAT.append((round(float(np.median([g[2] for g in got])), 3), round(float(np.median([g[3] for g in got])), 4)))
    y = exp['d'] - d            # goal 기준 선 거리 - 지금 선 거리 = 옆으로 벗어난 양 (왼쪽 +)
    ref = ST.get('edge_ref')
    if task.need_end:
        if len(fx) >= max(2, n // 2):
            return (float(np.median(fx)), y, th, 'corner')
        return None
    if ref and ref[0] == task.goal:
        # 앞뒤는 들어가기 전에 잰 모서리 + 그 뒤 오도메트리 (0.5 m 에 1~2 cm)
        o = G['odom_pose']()
        rel = _compose(_inv(ref[1]), o)
        now = _compose(ref[2], rel)
        x, src = now[0], 'corner+odom'
        if got[0][2] < EDGE_MIN_LEN:
            th = now[2]
    elif len(fx) >= max(2, n // 2) and abs(float(np.median(fx))) < 0.08:
        x, src = float(np.median(fx)), 'corner'
    else:
        x, src = L.to_base(G['limo_pose']()[:2], task.goal)[0], 'amcl'
    EDGE_STAT.append(src)
    return (x, y, th)


def _compose(a, b):
    c, s_ = math.cos(math.radians(a[2])), math.sin(math.radians(a[2]))
    return (a[0] + c * b[0] - s_ * b[1], a[1] + s_ * b[0] + c * b[1], C.wrap_deg(a[2] + b[2]))


def _inv(a):
    c, s_ = math.cos(math.radians(a[2])), math.sin(math.radians(a[2]))
    return (-c * a[0] - s_ * a[1], s_ * a[0] - c * a[1], -a[2])


EDGE_BACK = float(os.environ.get('SEMMAP_EDGE_BACK', '0.5'))    # 0 이면 물러나 재기를 끔
EDGE_BACK_AT = 0.15
EDGE_CORR = os.environ.get('SEMMAP_EDGE_CORR', '1') == '1'


def edge_pre(goal, name, what):
    """식탁 자리: 0.5 m 곧게 물러나 옆면 직선 + 가까운 모서리로 자세를 재고 (든 접시가 앞을 가려도 옆·뒤쪽 모서리는 보임),
    그 값으로 비스듬히 곧게 다시 들어간다 (rpt-demo 의 '자리 뒤 같은 줄에서 맞추고 곧게 들어가기' 와 같은 생각)."""
    G, L, log = ST['G'], ST['L'], ST['log']
    ST['edge_ref'] = None
    # 가까운 모서리(뒤 끝)가 라이다에 잘 보이는 자리(LIMO 앞 0.15 m, 쥔 접시가 가리는 앞 ±35도 밖·시야 -110도 안)에 오게 물러날 거리
    xb = float(_expected_face(goal, name)['back'][0])
    back_want = min(0.8, max(0.25, EDGE_BACK_AT - xb))
    o0 = G['odom_pose']()
    yield from _straight(-back_want)
    o1 = G['odom_pose']()
    if o0 is None or o1 is None:
        return
    back = math.hypot(o1[0] - o0[0], o1[1] - o0[1])
    gy = math.radians(goal[2])
    pre = (goal[0] - back * math.cos(gy), goal[1] - back * math.sin(gy), goal[2])
    m = yield from edge_measure(_EdgeTask(pre, name, need_end=True), 7, 4.0)
    if m is None:
        log('%s 옆면 모서리 못 봄 (%.2f m 뒤) -> 그대로 다시 들어감 (앞뒤는 위치 추정 값)' % (what, back))
        EDGE_STAT.append('noend')
        yield from _straight(back)
        return
    x, y, th, _ = m
    log('  옆면 모서리: 들어갈 줄 기준 앞 %+.1f cm 왼쪽 %+.1f cm 회전 %+.1f도' % (100 * x, 100 * y, th))
    h = G['HELD'][0]
    if h is not None and h[0] == 'plate' and EDGE_CORR:
        # 접시 운반 중에는 AMCL 이 스캔을 안 받아(가려짐) 바퀴·IMU 로만 와서 몇 cm 틀릴 수 있다 -> 식탁 옆면·모서리로 잰 자세로
        # 믿는 자세를 고친다 (접시를 놓을 때까지). 안 그러면 '움직이면 닿음' 판정이 틀린 자세로 되어 들어가다 멈췄다 (시험 26번).
        meas = _compose(pre, (x, y, th))
        est = G['est_pose']()
        ST['corr'] = _compose(meas, _inv(est))
        log('  [위치 고침] 옆면으로 잰 자세와 위치 추정 차 %.1f cm, %.1f도 -> 접시를 놓을 때까지 고쳐 씀' % (
            100 * math.hypot(meas[0] - est[0], meas[1] - est[1]), C.wrap_deg(meas[2] - est[2])))
    # 지금 LIMO 기준 goal 위치 = R(-th) ((back, 0) - (x, y))
    gx, gy_ = back - x, -y
    c, s_ = math.cos(math.radians(-th)), math.sin(math.radians(-th))
    dx, dy = c * gx - s_ * gy_, s_ * gx + c * gy_
    beta = math.degrees(math.atan2(dy, dx))
    ST['edge_ref'] = (tuple(goal), G['odom_pose'](), (x - back, y, th))
    if abs(beta) > 0.3:
        yield from G['odom_turn'](beta)
    yield from _straight(math.hypot(dx, dy))
    yield from G['odom_turn'](-th - beta)


def _straight(dist, vmax=0.12, t_lim=15.0):
    """오도메트리 닫힌 고리 곧게 가기 (방향 유지, 끝에서 느리게). 움직이면 식탁·식기함·벽에 닿는 자리면 멈춤."""
    G, L = ST['G'], ST['L']
    sup = G['sup']
    o0 = G['odom_pose']()
    if o0 is None:
        return
    t_end = sup.getTime() + t_lim
    h = math.radians(o0[2])
    while sup.getTime() < t_end:
        o = G['odom_pose']()
        done = (o[0] - o0[0]) * math.cos(h) + (o[1] - o0[1]) * math.sin(h)
        rem = dist - done
        if abs(rem) < 0.003:
            break
        x, y, yaw = G['limo_pose']()
        hv = math.radians(yaw) + (0 if rem > 0 else math.pi)
        if L.blocked((x + 0.01 * math.cos(hv), y + 0.01 * math.sin(hv), yaw), 0.0) and not L.blocked((x, y, yaw), 0.0):
            ST['log']('  곧게 가기: 움직이면 닿음 -> 멈춤 (남은 %.1f cm)' % (100 * rem))
            break
        v = max(0.02, min(vmax, 1.2 * abs(rem)))
        G['cmd'](math.copysign(v, rem), 2.0 * math.radians(L.wrap_deg(o0[2] - o[2])))
        yield
    G['cmd'](0.0, 0.0)
    yield from G['wait'](0.3)


PARKS = []


def _record_park(goal, what):
    """정답 기준 주차 오차: 지금 물체 지도로 계산한 goal 을 실제 물체 자세로 옮긴 '정답 목표' 와 정답 LIMO 자세 비교."""
    G = ST['G']
    n = _nearest_object(goal)
    if not n:
        return
    truth = truth_pose(n)
    mp = ST['objects']['objects'][n]['pose']
    tg = C.apply_delta(C.delta(mp, truth), tuple(goal))
    g = G['gt_pose']()
    e = math.hypot(g[0] - tg[0], g[1] - tg[1])
    ey = abs(C.wrap_deg(g[2] - tg[2]))
    lat = -(g[0] - tg[0]) * math.sin(math.radians(tg[2])) + (g[1] - tg[1]) * math.cos(math.radians(tg[2]))
    PARKS.append((what, n, round(100 * e, 1), round(ey, 1), round(100 * lat, 1)))
    ST['log']('[정답 주차] %s (%s): 위치 %.1f cm (옆 %.1f cm), 방향 %.1f 도' % (what, n, 100 * e, 100 * lat, ey))


# ---------------------------------------------------------------- 찾기: 기대 자리에 없을 때
def _spin_scan(name, steps=6, step_deg=60.0):
    """제자리에서 step_deg 씩 돌고 멈춰 (물체 지도는 멈췄을 때만 잼) 찾기. 찾으면 True."""
    G, L = ST['G'], ST['L']
    sup = G['sup']
    for k in range(steps):
        if ST['conf'].get(name, 0) > 0:
            return True
        x, y, yaw = G['limo_pose']()
        want = yaw + step_deg
        if not L.sweep_free((x, y, yaw), want):
            want = yaw - step_deg
            if not L.sweep_free((x, y, yaw), want):
                ST['log']('[찾기] 돌면 닿음 -> 이 자리 훑기 그만')
                return False
        t_end = sup.getTime() + 12
        while sup.getTime() < t_end:
            e = C.wrap_deg(want - G['limo_pose']()[2])
            if abs(e) < 2:
                break
            G['cmd'](0.0, math.copysign(max(S2R.W_MIN, min(0.5, abs(math.radians(e)) * 1.5)), e))
            yield
        G['cmd'](0.0, 0.0)
        t_end = sup.getTime() + 2.5
        while sup.getTime() < t_end and ST['conf'].get(name, 0) == 0:
            yield
        t_end = sup.getTime() + 3.0
        while sup.getTime() < t_end and ST['pend'].get(name) and ST['conf'].get(name, 0) == 0:
            yield
    return ST['conf'].get(name, 0) > 0


def _explore_targets(seen):
    """방 안 0.4 m 격자 중 갈 수 있는 자리, '아직 훑지 않은 칸'(훑은 자리에서 2 m 밖) 이 많은 순."""
    L = ST['L']
    xs = np.arange(L.ROOM[0] + 0.35, L.ROOM[1] - 0.3, 0.4)
    ys = np.arange(L.ROOM[2] + 0.35, L.ROOM[3] - 0.3, 0.4)
    cells = np.array([(x, y) for x in xs for y in ys])
    unseen = np.ones(len(cells), bool)
    for p in seen:
        unseen &= np.linalg.norm(cells - np.array(p), axis=1) > 2.0
    out = []
    for c in cells:
        if L.blocked((c[0], c[1], 0.0), 0.08) or any(L.blocked((c[0], c[1], a), 0.05) for a in (90.0, 45.0, 135.0)):
            continue
        gain = int(np.sum(unseen & (np.linalg.norm(cells - c, axis=1) < 2.0)))
        if gain > 0:
            out.append((gain, c))
    out.sort(key=lambda t: -t[0])
    return out


def search(name):
    """기대 자리 근처에서 못 봤을 때: 찾기 모드(방 전체에서 모양 맞추기) 켜고 제자리 훑기 -> 안 보이면 안 훑은 빈 곳 쪽으로 가며 훑기 (최대 4곳)."""
    from std_msgs.msg import String
    G = ST['G']
    sup = G['sup']
    t0 = sup.getTime()
    ST['pub_search'].publish(String(data=name))
    ST.setdefault('searched', []).append(name)
    ST['log']('[찾기] %s 가 기대 자리에 없음 -> 찾기 모드 + 제자리 훑기' % name)
    seen = [G['limo_pose']()[:2]]
    found = yield from _spin_scan(name)
    tries = 0
    while not found and tries < 4:
        cands = _explore_targets(seen)
        if not cands:
            break
        tries += 1
        gain, c = cands[0]
        x, y, _ = G['limo_pose']()
        goal = (float(c[0]), float(c[1]), math.degrees(math.atan2(c[1] - y, c[0] - x)))
        ST['log']('[찾기] 안 훑은 곳 쪽으로 (%.2f, %.2f), 새 칸 %d (%d/4)' % (goal[0], goal[1], gain, tries))
        r = yield from ST['drive_to_orig']([goal], '%s 찾으러' % name, tol=(0.15, 15.0))
        seen.append(G['limo_pose']()[:2])
        seen.append(tuple(goal[:2]))         # 못 간 자리도 다시 고르지 않게
        if r.get('status') not in ('ok', 'tolerance'):
            continue
        found = yield from _spin_scan(name)
    ST['pub_search'].publish(String(data=''))
    ST.setdefault('search_t', {})[name] = sup.getTime() - t0
    ST['log']('[찾기] %s %s (%.1f s)' % (name, '찾음' if found else '못 찾음', sup.getTime() - t0))
    return found



# ---------------------------------------------------------------- 11/18 (4) 운반 중 떨어뜨림 막기·알아채기 (리드: 화면 시뮬 2/4)
CUTLERY_SQUEEZE = float(os.environ.get('SEMMAP_CUTLERY_SQUEEZE', '0'))   # 수저 닫기 = 폭 - 이것 (0 = 그대로 0.006). 0.010 은 시뮬에서 닫는 중 숟가락이 튀어나가 집기 3번 다 빈손 -> 끔
CARRY_PLATE_V = float(os.environ.get('SEMMAP_CARRY_PLATE_V', '0.35'))      # 접시 쥠 = 라이다 앞이 가려짐 -> 넓은 곳 최대 속도
CARRY_CUTLERY_W = 0.6        # 수저 쥠: 제자리·곡선 회전 최대 (rad/s, 빠른 실물형 1.2). 식기함에서 빠져 돌 때 젓가락이 빠졌다
CARRY_CUTLERY_JV = 0.8       # 수저 쥠: 팔 관절 속도 한계 (rad/s, 빠른 실물형 1.5). 식탁 옆에서 팔 돌릴 때 숟가락이 빠졌다


def _carry_mode(item):
    G, L = ST['G'], ST['L']
    c0 = ST.get('carry0')
    if not c0:
        return
    L.V_FAST, L.W_ROT, L.W_PLAN, L.W_MAX = c0['V_FAST'], c0['W_ROT'], c0['W_PLAN'], c0['W_MAX']
    G['JOINT_VMAX'] = c0['JOINT_VMAX']
    if item == 'plate':
        L.V_FAST = min(c0['V_FAST'], CARRY_PLATE_V)
    elif item in ('spoon', 'chopsticks'):
        L.W_ROT = min(c0['W_ROT'], CARRY_CUTLERY_W)
        L.W_MAX = min(c0['W_MAX'], CARRY_CUTLERY_W)
        L.W_PLAN = min(c0['W_PLAN'], CARRY_CUTLERY_W * 0.8)
        G['JOINT_VMAX'] = min(c0['JOINT_VMAX'], CARRY_CUTLERY_JV)
    ST['carry_item'] = item


class DropWatch:
    """운반 중 쥔 물건 확인 (실물에도 같은 방식으로 옮길 수 있게 센서 값만 씀):
    (1) 그리퍼 위치: 쥐고 있으면 물건 폭에서 멈춰 있고, 빠지면 닫기 명령 값까지 닫힌다 (집을 때 판정과 같은 기준).
    (2) 손목 카메라: 쥔 물건은 손목에 붙어 화면 같은 자리에 있다. 운반 처음 1.5 s 동안 거의 안 변하는 화소(손가락 + 물건)를 고르고
        그 화소가 처음과 30 넘게 달라진 비율이 0.25 넘게 3번 연속이면 빠짐으로 본다 (배경은 움직이며 바뀌므로 고르지 않음).
    (1) 이 '빠짐' 이면 멈춘다. (2) 는 기록만 (SEMMAP_CAM_DROP=1 이면 (2) 로도 멈춤): 첫 시험에서 쥐고 있는데 '빠짐' 이 나와 결과 표에서 정답과 맞춰 본다."""
    def __init__(self, key):
        self.key = key
        self.frames = []
        self.mask = None
        self.ref = None
        self.cam_bad = 0
        self.t_last = -1.0
        self.n_img = ST.get('img_n', 0)
        self.fracs = []
        self.cam_flag = False

    def gripper_dropped(self):
        G, L = ST['G'], ST['L']
        g = G['JS'].get('gripper_joint_1', 0.0)
        return g < L.GRIP[self.key[0]][1] + G['GRIP_HELD_MARGIN'] * 0.7

    def camera_dropped(self, t):
        img = ST.get('img')
        if img is None or ST.get('img_n', 0) == self.n_img or t - self.t_last < 0.25:
            return False
        self.n_img = ST['img_n']
        self.t_last = t
        g = img
        if self.mask is None:
            self.frames.append(g)
            if len(self.frames) >= 6:
                F = np.stack(self.frames)
                sd = F.std(axis=0)
                self.ref = F.mean(axis=0)
                bg_moving = float(np.mean(sd)) > 2.0
                self.mask = sd < 6.0
                if not bg_moving or self.mask.mean() > 0.6 or self.mask.mean() < 0.01:
                    self.mask = False          # 배경이 안 움직였거나 고를 수 없으면 카메라 확인 안 함
            return False
        if self.mask is False:
            return False
        frac = float(np.mean(np.abs(g - self.ref)[self.mask] > 30))
        self.fracs.append(round(frac, 2))
        self.cam_bad = self.cam_bad + 1 if frac > 0.25 else 0
        if self.cam_bad >= 3:
            self.cam_flag = True
        return self.cam_bad >= 3


def _wrist_cb(m):
    ch = len(m.data) // (m.width * m.height)
    a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, ch)[..., :3].astype(np.float32).mean(axis=2)
    ST['img'] = a[::8, ::8]
    ST['img_n'] = ST.get('img_n', 0) + 1


def watch_drive(gen, key):
    """운반 주행 생성기를 한 스텝씩 돌리며 쥔 물건 확인. 빠지면 멈추고 {'status': 'dropped'}."""
    G = ST['G']
    if ST.get('wrist_sub') is None:
        from sensor_msgs.msg import Image
        ST['wrist_sub'] = ST['node'].create_subscription(Image, '/camera1/image_raw', _wrist_cb, 2)
    w = DropWatch(key)
    t0 = G['sup'].getTime()
    while True:
        try:
            next(gen)
        except StopIteration as e:
            tp, _ = G['tool_frame']()
            held = math.dist(tp, G['OBJ'][key]['node'].getPosition()) < 0.12   # 손끝 ↔ 물건 가운데 (접시는 테두리를 쥐어 7 cm)
            # 카메라 판정 검증용 기록: (물건, 운반 끝, 카메라가 빠짐이라 했나, 정답으로 쥐고 있나)
            ST.setdefault('watch_log', []).append((key[0], 'end', 'cam_drop' if w.cam_flag else 'cam_ok', 'held' if held else 'lost'))
            return e.value
        t = G['sup'].getTime()
        if t - t0 > 0.5 and G['HELD'][0] == key:
            gd, cd = w.gripper_dropped(), w.camera_dropped(t)
            if gd or (cd and CAM_DECIDES):
                G['cmd'](0.0, 0.0)
                why = '그리퍼 %s, 손목 카메라 %s' % ('빠짐' if gd else '쥠', '빠짐' if cd else '쥠/모름')
                tp, _ = G['tool_frame']()          # 정답 확인 (기록용): 물건이 손끝 6 cm 안에 있으면 실제로는 쥐고 있음
                op = G['OBJ'][key]['node'].getPosition()
                why += ', 정답 %s' % ('쥐고 있었음(잘못 판정)' if math.dist(tp, op) < 0.12 else '실제로 빠짐')
                ST['log']('[운반 확인] %s 이 손에서 빠짐 (%s) -> 멈추고 다시 집으러' % (key[0], why))
                ST.setdefault('watch_log', []).append((key[0], 'dropped', why))
                ST['dropping'] = True
                G['detach']()
                return {'status': 'dropped', 'goal': None, 't_move': t - t0, 't_park': 0.0, 'err': (0, 0), 'why': why}
        yield
