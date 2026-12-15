#!/usr/bin/env python3
"""12/15 시범으로 가르친 두 '내려놓는 자세' (far, middle) 로 내려놓는 경로.
팀장이 리더 팔로 팔을 움직여 읽은 관절값 (손으로 가르침) 을 그대로 놓는 자세로 쓴다.
  far    : 첫 번째로 읽은 자세 (손끝 반지름 0.398 m, 높이 0.158 m)
  middle : 두 번째로 읽은 자세 (반지름 0.328 m, 높이 0.107 m)
시작 자세는 '지금 팔 상태' (접시 집기 ACT 모델이 접시를 쥔 직후), 실행 때의 실제 관절값을 쓴다.
경로: 쥔 자세 → (손끝 호 ARC_N 점: 거리·각도·숙임·손목 굴림을 섞음) → 가르친 자세 바로 위 (HOVER) → 가르친 자세 → 그리퍼 열기 → 위로 → 접기 (place_table_left 와 같은 접기)
못 만들면 ValueError. 팔은 움직이지 않는다 (경로만 만듦)."""
import math, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import omx_ik as K            # noqa: E402
import visual_req as vr       # noqa: E402
import place_table_left as PT  # noqa: E402

TAUGHT = {'far': [1.5, 1.351, -1.522, 0.264, 1.399], 'middle': [1.54, 0.623, 0.175, -0.509, -1.594]}   # 12/15 16:51 다시 가르침 (이전 middle: [1.508, 0.474, 0.226, -0.466, 1.393], joint5 가 +1.39 라 손목이 3 rad 돌았다)
# 접근 지점 (dr 안쪽, dz 위) 과 놓은 뒤 수직으로 올라오는 높이 (UP). far 는 팔이 거의 끝까지 뻗어 있어 같은 반지름에서는 3 cm 까지만 올라갈 수 있다
HOVER = {'far': (0.02, 0.05), 'middle': (0.0, 0.05)}
UP = {'far': 0.025, 'middle': 0.05}
ARC_N = 4


OVER_H, OVER_DR = 0.15, 0.06   # style='over': 놓을 자리 위 OVER_H m 까지 올려 가로질러 간 뒤, 안쪽 OVER_DR m·위 OVER_H m 지점에서 호를 그리며 수직으로 내려앉는다 (다른 식기 위를 높게 지나가려고)


def build(name, q_now, speed=1.4, hover=None, arc_n=ARC_N, style='low', over_h=OVER_H, over_dr=OVER_DR, down_n=3):
    if name not in TAUGHT:
        raise ValueError('모르는 놓기 자세: %s (far / middle)' % name)
    qt = [float(v) for v in TAUGHT[name]]
    q_now = [float(v) for v in list(q_now)[:5]]
    jx, jy = K.J1[0], K.J1_Y
    xt, yt, zt = K.fk(qt)
    q5t, pitch_t = qt[4], qt[1] + qt[2] + qt[3]
    rt, at = math.hypot(xt - jx, yt - jy), math.atan2(yt - jy, xt - jx)
    x0, y0, z0 = K.fk(q_now)
    r0, a0 = math.hypot(x0 - jx, y0 - jy), math.atan2(y0 - jy, x0 - jx)
    pitch0, q5h = q_now[1] + q_now[2] + q_now[3], q_now[4]
    dr, dz = (over_dr, over_h) if style == 'over' else (hover or HOVER[name])
    z_hi = zt + dz
    R = lambda q: [round(float(v), 4) for v in q]
    wps = []
    for i in range(1, arc_n + 1):          # 호: 마지막 점이 가르친 자세 바로 위 (hover)
        f = i / float(arc_n)
        r, a = r0 + (rt - dr - r0) * f, a0 + (at - a0) * f
        q = K.ik_q5(jx + r * math.cos(a), jy + r * math.sin(a), z0 + (z_hi - z0) * f, q5h + (q5t - q5h) * f, pitch0 + (pitch_t - pitch0) * f)
        wps.append({'q': R(q), 'tag': 'arc%d' % i if i < arc_n else 'high'})
    q_up = R(K.ik_q5(xt, yt, zt + UP[name], q5t, pitch_t))
    q1t = qt[0]
    if style == 'over':   # 위 (rt-dr, zt+h) → 사분원 → 놓는 점 (rt, zt): 끝에서 접선이 수직이라 똑바로 내려앉는다
        for i in range(1, down_n):
            th = math.radians(90.0 * i / down_n); r = rt - dr + dr * math.sin(th); zz = zt + dz * math.cos(th)
            wps.append({'q': R(K.ik_q5(jx + r * math.cos(at), jy + r * math.sin(at), zz, q5t, pitch_t)), 'tag': 'down%d' % i})
    wps += [{'q': R(qt), 'tag': 'place', 't': 2.5}, {'g': 0.60, 'grip_t': 0.8, 'tag': 'release'}, {'q': q_up, 'tag': 'up'},
            {'q': R([q1t] + PT.RETRACT + [q5t]), 'tag': 'fold_retract'},
            {'q': R([q1t] + PT.FOLD_Q[1:4] + [q5t]), 'tag': 'fold_shape'},
            {'q': R([q1t / 2] + PT.FOLD_Q[1:4] + [q5t / 2]), 'tag': 'fold_turn'},
            {'q': R(PT.FOLD_Q), 'tag': 'fold'}]
    req = {'id': 'place_%s%s_%s' % (name, '_over' if style == 'over' else '', time.strftime('%H%M%S')), 'waypoints': vr.subdivide(wps, 0.9), 'speed_scale': speed, 'end': 'fold',
           'tol': PT.TOL, 'object': 'plate', 'timeout_s': 150}
    info = {'name': name, 'style': style, 'q_place': R(qt), 'tip_place': R([xt, yt, zt]), 'radius': round(rt, 4), 'deg': round(math.degrees(at), 1),
            'hover': [dr, round(z_hi, 4)], 'up_z': round(zt + UP[name], 4), 'start_tip': R([x0, y0, z0]), 'n_wps': len(req['waypoints'])}
    return req, info
