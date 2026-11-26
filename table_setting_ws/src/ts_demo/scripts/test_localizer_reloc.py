#!/usr/bin/env python3
"""ts_localizer 위치 고치기 (LocCore: 추적 + 전역 재위치 + 잃음) 오프라인 시험. ROS 없음, 가짜 라이다 (test_demo_fake.ray_scan).

  python3 test_localizer_reloc.py

맵 = 11/26 실물 map.yaml 값 (식기함 (1.62, -1.71), 1번 식탁 (0.88, -3.20)). LIMO 는 두 가구 앞을 천천히 지나간다.
  A. 2 m · 90° 틀린 시작 -> 두 가구가 보이면 '전역 재위치' 로 10 cm · 3° 안
  B. 11/26 19:3x 실물 restore 값 (-2.27, 2.98, 13°) 시작 -> 같음
  C. 맞는 시작 -> 전역 재위치 없음, 내내 5 cm · 2° 안 (튐 없음)
  D. 식기함 하나만 보임 (식탁은 맵에만), 2 m · 90° 틀림, 잃음 상태 -> 틀린 자리로 안 튐 (대칭 두 해가 애매)
  E. 식탁 하나만 보임, 2 m · 10° 틀림, 잃음 -> 안 튐 (가구 하나는 0.3 m·10° 안만)
  F. 식기함 하나만, 2 m · 10° 틀림, 잃음 -> 안 고침 (범위 밖)
  G. 식기함 하나만, 15 cm · 3° 틀림, 잃음 -> 5 cm · 2° 안으로 고침 (11/26 20:32 실물 도킹 시작 장면)
  I. 180° 틀림: 움직이는 동안은 안 돌리고, 멈춘 뒤 연속 3 장이면 고침 (11/26 20:40 실물 2.5 m·180°)

  python3 test_localizer_reloc.py bag 녹화폴더 [시작 HH:MM:SS] [끝 HH:MM:SS]
      실물 rosbag (mcap: /scan, /odometry/filtered, /ts/localizer/state, /ts/localizer/furniture_list) 을 LocCore 로 다시 돌린다.
      시작 시각의 녹화 state (x, y, yaw) 에서 출발해 이 코드가 고친 map->odom 과 녹화 값의 차이를 보여 준다 (ROS jazzy 필요).
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'nav2'))
os.environ.setdefault('FAKE_SPEED', '1')
import test_demo_fake as tdf      # noqa: E402
import geom_detect as gd          # noqa: E402
import ts_localizer as tl         # noqa: E402

compose, inv, wrap = tl.compose, tl.inv, tl.wrap
HOLDER = ((1.62, -1.71), 0.0)
TABLE = ((0.88, -3.20), 0.35)
FURN = [{'kind': 'holder', 'center': list(HOLDER[0]), 'yaw': HOLDER[1], 'dims': [0.60, 0.40], 'verified': False, 'key': 'holder'},
        {'kind': 'table', 'center': list(TABLE[0]), 'yaw': TABLE[1], 'dims': [0.65, 0.61], 'verified': False, 'key': 'table1'}]
FAR = (np.array([30.0, 30.0]), 0.0)


def world(holder=True, table=True):
    return {'holder': (np.array(HOLDER[0]), HOLDER[1]) if holder else FAR,
            'table': (np.array(TABLE[0]), TABLE[1]) if table else (np.array([-30.0, 30.0]), 0.0),
            'table2': (np.array([30.0, -30.0]), 0.0), 'legs': [], 'people': []}


def path(n=60):
    """두 가구를 1.2~1.8 m 에서 보며 천천히 옆으로 가고 조금씩 돈다 (참 map 자세)."""
    out = []
    for k in range(n):
        s = k / (n - 1)
        out.append((0.0 + 0.8 * s, -1.2 - 0.5 * s, math.radians(-55 - 25 * s)))
    return out


def run(name, start_err, W, lost=False, n=60, seed=0, moving_until=0):
    rng = np.random.default_rng(seed)
    M_true = (0.4, -0.3, math.radians(20))         # 참 map->odom (아무 값)
    target = compose(M_true, start_err) if start_err is not None else M_true
    core = tl.LocCore({})
    if lost:
        core.move_s = 99.0                         # 이미 오래 움직였는데 못 고침
    now, logs, srcs, errs = 1000.0, [], [], []
    for k, T in enumerate(path(n)):
        if k < moving_until:
            core.note_motion(now, 0.1, 0.0, 0.5)     # 이 장까지 움직이는 중
        o = compose(inv(M_true), T)
        r = np.asarray(tdf.ray_scan(W, T, rng=rng), float)
        det = gd.detect(-math.radians(tdf.FOV), math.radians(tdf.INC), r, 0.103)
        res = core.update(now, target, o, det, FURN)
        if res is not None:
            target = res['map_odom']
            srcs.append(res['source'])
            if res['log']:
                logs.append(res['log'])
            core.note_accept(now)
            if lost:
                core.move_s = 99.0
        P = compose(target, o)
        errs.append((math.hypot(P[0] - T[0], P[1] - T[1]), abs(math.degrees(wrap(P[2] - T[2])))))
        now += 0.5
    print('== %s: 고침 %d (전역 %d), 끝 오차 %.3f m %.1f°, 최대 %.3f m %.1f°' % (
        name, len(srcs), srcs.count('global'), errs[-1][0], errs[-1][1], max(e[0] for e in errs), max(e[1] for e in errs)))
    for x in logs:
        if x.startswith('전역'):
            print('   ' + x)
    if core.reject:
        print('   마지막 거절: %s' % core.reject)
    return srcs, errs


def read_bag(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    out = {'scan': [], 'odom': [], 'state': [], 'furn': None}
    while r.has_next():
        tp, data, t = r.read_next()
        if tp not in ('/scan', '/odometry/filtered', '/ts/localizer/state', '/ts/localizer/furniture_list'):
            continue
        m = deserialize_message(data, get_message(types[tp]))
        if tp == '/scan':
            out['scan'].append((t * 1e-9, m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, m.angle_min, m.angle_increment,
                                np.asarray(m.ranges, np.float32), np.asarray(m.intensities, float) if len(m.intensities) == len(m.ranges) else None))
        elif tp == '/odometry/filtered':
            q = m.pose.pose.orientation
            out['odom'].append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, m.pose.pose.position.x, m.pose.pose.position.y,
                                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                                m.twist.twist.linear.x, m.twist.twist.angular.z))
        elif tp == '/ts/localizer/state':
            out['state'].append((t * 1e-9, json.loads(m.data)))
        else:
            out['furn'] = json.loads(m.data)
    return out


def replay_bag(path, t0=None, t1=None):
    """실물 녹화를 LocCore 로 (노드 _track 과 같은 거르기: 라이다 시각의 odom 0.1 s 안, 0.3 rad/s 넘게 도는 중이면 버림)."""
    import datetime
    B = read_bag(path)
    hms = lambda t: datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S')
    furn = [{'kind': f['kind'], 'center': [float(f['center'][0]), float(f['center'][1])], 'yaw': float(f['yaw']),
             'dims': [float(x) for x in f['dims']], 'verified': False, 'key': f.get('key')} for f in B['furn']]
    spec = {k: dict(v) for k, v in gd.DEFAULT_SPEC.items()}
    spec['table']['refl_split'] = 25.0
    OT = np.array([o[0] for o in B['odom']])
    scans = [s for s in B['scan'] if (t0 is None or hms(s[0]) >= t0) and (t1 is None or hms(s[0]) <= t1)]
    st0 = min(B['state'], key=lambda x: abs(x[0] - scans[0][0]))[1]
    target = (st0['x'], st0['y'], st0['yaw'])
    core = tl.LocCore({})
    core.note_accept(scans[0][0])
    last = scans[0][0]
    n_acc, last_tick = {}, None
    for tw, ts, a0, inc, r, inten in scans:
        if tw - last < 0.5:                       # 노드는 0.5 s 마다 한 장
            continue
        last = tw
        i = int(np.argmin(np.abs(OT - ts)))
        if last_tick is not None:                 # 움직인 시간 (잃음 판단)
            for o in B['odom'][last_tick:i]:
                core.note_motion(tw, o[4], o[5], 0.02)
        last_tick = i
        if abs(OT[i] - ts) > 0.1 or max(abs(o[5]) for o in B['odom'][max(0, i - 8):i + 8]) > 0.3:
            continue
        o = B['odom'][i][1:4]
        det = gd.detect(a0, inc, r, 0.103, spec, inten=inten)
        res = core.update(tw, target, o, det, furn)
        rec = min(B['state'], key=lambda x: abs(x[0] - tw))[1]
        if res is not None:
            n_acc[res['source']] = n_acc.get(res['source'], 0) + 1
            if res['log'] or res['source'] != 'furniture':
                print('%s %s %s' % (hms(tw), res['source'], res['log'] or ''))
            target = res['map_odom']
            core.note_accept(tw)
        Pn, Pr = compose(target, o), compose((rec['x'], rec['y'], rec['yaw']), o)
        if res is None and core.reject:
            print('%s 거절 %s  lost=%s  (녹화와 차 %.3f m %.1f°)' % (hms(tw), json.dumps(core.reject, ensure_ascii=False), core.lost(tw),
                  math.hypot(Pn[0] - Pr[0], Pn[1] - Pr[1]), math.degrees(wrap(Pn[2] - Pr[2]))))
    print('받아들임: %s' % n_acc)
    return n_acc


def main():
    if len(sys.argv) > 2 and sys.argv[1] == 'bag':
        replay_bag(sys.argv[2], *(sys.argv[3:5]))
        return 0
    bad = []
    s, e = run('A 2 m·90° 틀린 시작', (1.5, -1.3, math.radians(90)), world())
    if 'global' not in s or e[-1][0] > 0.10 or e[-1][1] > 3:
        bad.append('A')
    st = compose(inv((0.4, -0.3, math.radians(20))), (-2.27, 2.98, math.radians(13)))    # 실물 restore 값을 map->odom 오차로
    s, e = run('B 실물 restore 값 시작', st, world())
    if 'global' not in s or e[-1][0] > 0.10 or e[-1][1] > 3:
        bad.append('B')
    s, e = run('C 맞는 시작', None, world())
    if 'global' in s or max(x[0] for x in e) > 0.05 or max(x[1] for x in e) > 2:
        bad.append('C')
    s, e = run('D 식기함 하나만, 90° 틀림, 잃음', (1.5, -1.3, math.radians(90)), world(table=False), lost=True)
    if 'global' in s:
        bad.append('D')
    s, e = run('E 식탁 하나만, 10° 틀림, 잃음', (1.5, -1.3, math.radians(10)), world(holder=False), lost=True)
    if 'global' in s:
        bad.append('E')
    s, e = run('F 식기함 하나만, 2 m·10° 틀림, 잃음 -> 범위 (0.3 m·10°) 밖이라 안 고침', (1.5, -1.3, math.radians(10)), world(table=False), lost=True)
    if s:
        bad.append('F')
    s, e = run('G 식기함 하나만, 15 cm·3° 틀림, 잃음 -> 고침 (11/26 20:32 실물 도킹 시작)', (0.12, -0.09, math.radians(3)), world(table=False), lost=True)
    if e[-1][0] > 0.05 or e[-1][1] > 2:
        bad.append('G')
    s, e = run('I 180° 틀림, 움직이는 동안 -> 안 돌림, 멈춘 뒤 3 장 -> 고침', (2.0, 1.0, math.radians(180)), world(), moving_until=40)
    gi = [i for i, x in enumerate(e) if x[1] < 3]
    if 'global' not in s or e[-1][0] > 0.10 or e[-1][1] > 3 or not gi or gi[0] < 40:
        bad.append('I')
    print('실패: %s' % ', '.join(bad) if bad else '모두 통과')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
