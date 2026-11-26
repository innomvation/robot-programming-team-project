#!/usr/bin/env python3
"""빠지기 (LeaveStation) 안전 시험 (11/26 실물 9차). BT 노드의 leave_cmd 를 바퀴 모형 (20 Hz) 으로 돌린다. ROS 없이 몇 초.
실물: 도킹 실패 뒤 판 쪽으로 +15.7° 틀어진 채 그 방향으로 곧게 0.06 m/s 6 s → 판 1.6 cm 까지. 이제 옆면 방향으로 먼저 나란히 하고 간다.
틀: 주차 자리 = 원점, 옆면 방향 +x, 판은 왼쪽 (+y) 옆면이 0.14 m (몸 반폭 0.11 + 간격 0.03), 판 앞뒤 ±0.30 m.
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.environ.get('PY_BT_ROS', os.path.expanduser('~/py_bt_ros')))
sys.path.insert(0, os.path.join(HERE, '..', 'scenarios', 'table_setting'))
from modules import utils as _u  # noqa: E402
_u.set_config(os.path.join(HERE, '..', 'scenarios', 'table_setting', 'config.yaml'))
import bt_nodes as B  # noqa: E402

res = []


def check(name, ok, detail=''):
    res.append(bool(ok))
    print('%s  %s  %s' % ('PASS' if ok else 'FAIL', name, detail), flush=True)


LO, FAR, EDGE = (0.0, 0.0, 0.0), 0.30, 0.14
D = B.CFG['dock']
L, W = D['body_half_l_m'], D['body_half_w_m']
GOAL = FAR + max(L + D['exit_margin_m'], math.hypot(L, W) + D['spin_clear_m'])


def sim(x, y, yaw, t_max=40.0, dt=0.05):
    st, p, mins, phases = {}, [x, y, yaw], [], []
    c0 = B.board_clearance(tuple(p), LO, FAR, 1.0, EDGE)
    for _ in range(int(t_max / dt)):
        if p[0] >= GOAL:
            return 'ok', c0, min(mins or [c0]), p, phases
        v, w, ph = B.leave_cmd(tuple(p), LO, FAR, 1.0, EDGE, st)
        if not phases or phases[-1] != ph:
            phases.append(ph)
        if ph == 'clearance':
            return 'clearance', c0, min(mins or [c0]), p, phases
        p[0] += v * math.cos(p[2]) * dt
        p[1] += v * math.sin(p[2]) * dt
        p[2] += w * dt
        mins.append(B.board_clearance(tuple(p), LO, FAR, 1.0, EDGE))
    return 'timeout', c0, min(mins or [c0]), p, phases


e = math.radians(15.7)
y0 = EDGE - 0.016 - (L * math.sin(e) + W * math.cos(e))            # 앞 왼쪽 모서리가 판에서 1.6 cm
r, c0, cmin, p, ph = sim(-0.05, y0, e)
check('+15.7° 판 쪽: 판과 거리가 처음보다 안 줄고 (5 mm 안), 옆면과 나란히 끝까지 빠짐',
      r == 'ok' and cmin >= c0 - 0.0051 and abs(math.degrees(p[2])) < 4.0,
      f'{r}, 처음 {c0 * 100:.1f} cm, 가장 가까움 {cmin * 100:.1f} cm, 끝 방향 {math.degrees(p[2]):+.1f}°, 단계 {ph}')
check('+15.7° 판 쪽: 먼저 나란히 (align) 한 뒤 앞으로', ph[:1] in (['align'], ['reverse']) and 'forward' in ph, ph)
# 예전 방식 (지금 방향으로 곧게) 은 판에 닿는다 (같은 출발점에서 0.10 m)
check('예전 방식이면 판에 닿음 (시험 조건 확인)',
      B.board_clearance((-0.05 + 0.10 * math.cos(e), y0 + 0.10 * math.sin(e), e), LO, FAR, 1.0, EDGE) < 0.0, '')
r, c0, cmin, p, ph = sim(-0.05, -0.06, math.radians(-15.7))
check('-15.7° 판 반대쪽 (처음 5 cm 넘음): 5 cm 밑으로 안 감, 나란히 끝까지', r == 'ok' and c0 >= 0.05 and cmin >= 0.05 - 0.0051,
      f'{r}, 처음 {c0 * 100:.1f} cm, 가장 가까움 {cmin * 100:.1f} cm, 단계 {ph}')
r, c0, cmin, p, ph = sim(0.0, 0.0, 0.0)
check('나란히 3 cm: 그대로 앞으로 끝까지 (회전·후진 없음)', r == 'ok' and ph == ['forward'], f'{r}, 단계 {ph}')

# 라이다로 본 판 (11/26 실물 10차: 등록 가구가 실제와 ~12 cm·몇 도 어긋나 몇 cm 가고 멈추기를 되풀이)
class Scan:
    def __init__(self, pose, wall_y, x0=-0.30, x1=0.30):
        # 실제 판 옆면 = y = wall_y, x0~x1 (world). 라이다 (몸 앞 lidar_x) 에서 360° 0.5° 간격
        self.angle_min, self.angle_increment = -math.pi, math.radians(0.5)
        lx = pose[0] + D['lidar_x_m'] * math.cos(pose[2])
        ly = pose[1] + D['lidar_x_m'] * math.sin(pose[2])
        self.ranges = []
        for k in range(720):
            a = pose[2] + self.angle_min + k * self.angle_increment
            dy = math.sin(a)
            r = float('inf')
            if abs(dy) > 1e-6:
                t = (wall_y - ly) / dy
                if t > 0 and x0 <= lx + t * math.cos(a) <= x1:
                    r = t
            self.ranges.append(r)


def sim2(p0, lo, use_lidar, t_max=30.0, dt=0.05):
    st, p = {}, list(p0)
    for _ in range(int(t_max / dt)):
        if p[0] >= GOAL:
            return 'ok', p
        ref = lo
        if use_lidar:
            sc = Scan(p, EDGE)
            clr = B.lidar_clearance_fn(sc, tuple(p), D['lidar_x_m'])
            phi = B.lidar_side_dir(sc, tuple(p), D['lidar_x_m'], 1.0, lo[2])
            if phi is not None:
                st['phi'] = phi
            ref = (lo[0], lo[1], st.get('phi', lo[2]))
        else:
            clr = None
        v, w, ph = B.leave_cmd(tuple(p), ref, FAR, 1.0, 0.14, st, clr=clr)
        if ph == 'clearance':
            return 'clearance', p
        p[0] += v * math.cos(p[2]) * dt
        p[1] += v * math.sin(p[2]) * dt
        p[2] += w * dt
    return 'timeout', p


bad = (0.0, 0.12, math.radians(2.0))     # 등록 줄: 실제보다 판 쪽으로 12 cm, 2° 틀어짐 (등록으로는 몸이 판 안)
r1, p1 = sim2((0.0, 0.0, 0.0), bad, False)
r2, p2 = sim2((0.0, 0.0, 0.0), bad, True)
check('등록 가구가 2° 판 쪽으로 틀어짐: 등록 방향만 따르면 실제 판으로 모임 (끝 옆 위치가 판 쪽으로 감)', p1[1] > 0.015, f'{r1} 옆 {p1[1] * 100:+.1f} cm')
check('같은 경우 라이다로 옆면 방향·거리: 실제 판과 나란히 끝까지 빠짐', r2 == 'ok' and abs(p2[1]) < 0.01, f'{r2} {p2[0]:.2f} m, 옆 {p2[1] * 100:+.1f} cm')
print(f'\n결과: {sum(res)}/{len(res)} 통과')
sys.exit(0 if all(res) else 1)
