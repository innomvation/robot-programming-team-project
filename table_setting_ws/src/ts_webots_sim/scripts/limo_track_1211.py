"""실물 LIMO 의 명령 추종 비율 (12/11 18:49 limo_self_measure.py arc, cmd_vel_nav → collision_monitor → nav_bridge, EKF 기준, 0.30 m 씩).

회전 (실제 w / 명령 w): v 0.10 -> 0.97~1.04, v 0.15 -> 0.90~0.97, v 0.25 -> w 0.15: 0.80~0.84, w 0.3: 0.81, w 0.6: 0.68~0.79
직진 (실제 v / 명령 v): 0.10 -> 0.89, 0.15 -> 0.84, 0.25 -> 0.73  (EKF 값. 바퀴 odom 배율 오차일 수 있어 straight 측정으로 확인 예정)
사이는 직선으로 이음. 가정 (안 잰 곳): 0.10 아래는 0.10 값, 제자리 회전은 1.0, 0.25 위는 회전이 1 m/s 당 1.0 씩 더 떨어짐 (바닥 0.55),
직진은 0.25 값 그대로.
"""


def _lerp(x, pts):
    if x <= pts[0][0]:
        return pts[0][1]
    for (a, p), (b, q) in zip(pts, pts[1:]):
        if x <= b:
            return p + (q - p) * (x - a) / (b - a)
    return pts[-1][1]


def kw(v, w):
    av, aw = abs(v), abs(w)
    if av < 0.02:
        return float(__import__('os').environ.get('SIM_INPLACE_RATIO', 0.92))   # 제자리 회전 추종: 미측정 (리드 12/12: 0.85~1.0)
    at25 = _lerp(aw, ((0.15, 0.82), (0.30, 0.81), (0.60, 0.735)))
    if av > 0.25:
        return max(0.55, at25 - (av - 0.25) * 1.0)
    return _lerp(av, ((0.10, 1.0), (0.15, 0.935), (0.25, at25)))


def kv(v):
    return _lerp(abs(v), ((0.10, 0.89), (0.15, 0.84), (0.25, 0.73)))
