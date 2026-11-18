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

NOMINAL = SS.NOMINAL
ST = {'objects': None, 'loc': None, 'obs_holder': 0, 't_loc': None, 'T': {}, 'log': None, 'ver': 0, 'conf': {}, 'pend': {}}
VIEW_FAR, VIEW_DIST = 2.2, 1.3      # 이보다 멀면 보러 감, 보는 자리 거리 (m)
_DEPTH = [0]


def setup_world(sup):
    """시험용: 출발 자세·물체 옮기기 (실행기 OBJ 가 처음 위치를 읽기 전에)."""
    moves = SS.parse_moves(os.environ.get('SEMMAP_MOVES', ''))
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


def _drive_to_wrapper(orig, L, log):
    """가는 동안 목표 옆 물체(식기함·식탁)의 자세가 바뀌면 (물체 지도 갱신) 그 변화만큼 목표를 옮겨 한 번 더 간다.
    라이다 다리 맞추기는 지금 물체 지도의 다리로 하므로, 목표도 같은 지도 기준이어야 한다."""
    def drive_to(goals, what, tol=None):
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
        r = yield from orig(goals, what, tol)
        if r.get('status') == 'timeout' and not ST.get('retried_' + what):
            # 실행기 주행이 끝점 몇 cm 앞에서 아주 느린 속도로 멈춰 시간 초과가 나는 일이 있었다 (무거운 PC, 막힘 없음) -> 지금 자리에서 한 번 더 계획
            G = ST.get('G') or {}
            ST['retried_' + what] = True
            log('[물체 지도] 주행 시간 초과 (막힘 %s) -> 지금 자리에서 한 번 더' % L.blocked(G['limo_pose'](), 0.0))
            r2 = yield from orig(goals, what + ' (시간 초과 뒤 다시)', tol)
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


def _patch(L):
    orig = {n: getattr(L, n) for n in ('seat_frame', 'leg_points', 'plan_pick', 'plan_place', 'seat_goals', 'blocked', 'clearance')}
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
        return _tool_back(r, T)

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
    log('[물체 지도] 위치 찾기 시작 (제자리 돌며 라이다를 벽 지도에 맞춤)')
    ST['pub_start'].publish(String(data=os.environ.get('SEMMAP_LOC_METHOD', 'scan')))
    while True:
        s = ST['loc']
        if s and s.get('t_start', -1) >= t0 - 0.5 and s.get('state') in ('converged', 'failed'):
            break
        if sup.getTime() - t0 > 180 and time.time() - w0 > 180:    # 시뮬·벽시계 둘 다 (계산 중 fast 모드 시뮬 시간이 빨리 흐름)
            s = {'state': 'timeout'}
            break
        yield
    ST['t_loc'] = sup.getTime() - t0
    log('[물체 지도] 위치 찾기 %s (%.1f s), 자세 %s, 퍼짐 %s, 후보 %s' % (s.get('state'), ST['t_loc'], s.get('pose'), s.get('spread'),
                                                           (s.get('match') or {}).get('cands')))
    if s.get('state') != 'converged':
        ST['abort'] = '위치 찾기 실패'
        return
    # 식기함 찾기
    t1 = sup.getTime()
    yield from ensure_seen('holder')
    ST['t_find'] = sup.getTime() - t1
    hp = ST['objects']['objects']['holder']['pose'] if ST['objects'] else None
    log('[물체 지도] 식기함 찾기 %.1f s, 확인 %d번, 지도 자세 %s' % (ST['t_find'], ST['conf'].get('holder', 0), hp))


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
    for da in (0, 40, -40, 80, -80):
        a = base + math.radians(da)
        vx, vy = p[0] + VIEW_DIST * math.cos(a), p[1] + VIEW_DIST * math.sin(a)
        vp = (vx, vy, math.degrees(math.atan2(p[1] - vy, p[0] - vx)))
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
    log('[물체 지도] %s 를 끝내 확인 못 함 (%.1f s) -> 저장된 자세로 계속' % (name, sup.getTime() - t0))


def summary_lines():
    out = []
    objs = (ST['objects'] or {}).get('objects', {})
    for n, o in objs.items():
        out.append('SEMMAP object %s pose %s conf %s updated %s' % (n, o['pose'], o.get('confidence'), o.get('updated_at')))
    for e in (ST['objects'] or {}).get('events', []):
        out.append('SEMMAP event %s' % (e,))
    out.append('SEMMAP localize %.1f s, holder find %s s' % (ST.get('t_loc') or -1, ST.get('t_find')))
    # 정답 기준 판정 (위 PASS/FAIL 은 물체 지도 자세로 계산한 자리 기준 -> 지도가 틀리면 판정도 틀림). 정답 = 실제로 옮긴 자세
    G, L = ST.get('G'), ST.get('L')
    try:
        table, people, order = G['order_from_env']()
        ok_n, tasks = 0, L.tasks(order, people, table)
        for (item, k, t, seat) in tasks:
            o = G['OBJ'][(item, k)]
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
            Tt = C.delta(NOMINAL[name], SS.actual_pose(name, ST.get('moves', {}).get(name, (0, 0, 0))))
            with _Nominal():
                tgt = C.apply_delta(Tt, L.spot(item, t, seat))
            e = math.dist(c, tgt)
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
        return
    yield from make_second()
