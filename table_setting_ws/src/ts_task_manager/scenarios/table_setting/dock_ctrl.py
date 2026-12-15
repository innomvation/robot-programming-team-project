"""우리 단순 도킹 제어기 (Stanley 식). BT Dock 노드와 흉내 탐색 (ts_demo/scripts/tune_simple_dock.py) 이 같은 식을 쓴다.

주차 줄 기준: s = 앞뒤 (주차 자리 0, 그 앞은 음수), lat = 옆 어긋남 (+ = 줄의 왼쪽), herr = 로봇 방향 - 주차 방향 (rad).
  v = v_dock, 남은 거리가 slow_m 안이면 비례해서 줄임 (v_end 아래로는 안 내려감)
  w = -(k_h·herr + atan2(k_y·lat, v + EPS)), ±w_max
멈췄다 돌기 없음. 남은 거리 ≤ DONE_M 이거나 지나치면 끝.
"""
import math

EPS = 0.05
DONE_M = 0.01
MAX_IN = math.radians(15)


def command(s, lat, herr, v_dock, k_h, k_y, w_max, slow_m, v_end):
    """(v, w, 끝났는지)."""
    rem = -s
    if rem <= DONE_M:
        return 0.0, 0.0, True
    v = v_dock if rem >= slow_m else max(min(v_end, v_dock), v_dock * rem / slow_m)
    t = k_h * MAX_IN                                     # 붙는 각도 한계
    w = -(k_h * herr + max(-t, min(t, math.atan2(k_y * lat, v + EPS))))
    return v, max(-w_max, min(w_max, w)), False


def to_line(x, y, yaw, px, py, ph):
    """로봇 (x, y, yaw) 를 주차 자리 (px, py, ph) 의 줄 기준 (s, lat, herr) 으로."""
    c, s_ = math.cos(ph), math.sin(ph)
    dx, dy = x - px, y - py
    return dx * c + dy * s_, -dx * s_ + dy * c, math.atan2(math.sin(yaw - ph), math.cos(yaw - ph))


# 접근 시작 때 남은 거리 L (m) 에서 정확히 (옆 2 cm·방향 3°) 붙을 수 있는 옆 어긋남 한계 (m).
# tune_simple_dock.py 흉내 (12/11 추종 표, 지금 값, 방향 ±5°). (L, 가구 쪽 +, 반대쪽 -)
LIMIT = ((0.5, 0.00, 0.09), (0.6, 0.02, 0.12), (0.7, 0.05, 0.15), (0.8, 0.08, 0.20), (0.9, 0.12, 0.24), (1.0, 0.16, 0.29))


def lat_limit(L):
    """(가구 쪽 한계, 반대쪽 한계)."""
    if L <= LIMIT[0][0]:
        return LIMIT[0][1], LIMIT[0][2]
    for (a, p, m), (b, q, n) in zip(LIMIT, LIMIT[1:]):
        if L <= b:
            k = (L - a) / (b - a)
            return p + (q - p) * k, m + (n - m) * k
    return LIMIT[-1][1], LIMIT[-1][2]


def reachable(s, lat, margin=1.0):
    plus, minus = lat_limit(-s)
    return -minus * margin <= lat <= plus * margin


def back_command(lat, herr, v_back, k_h, k_y, w_max):
    """줄을 맞추며 후진 (v, w). 후진에서는 옆 = v·sin(방향) 이라 어긋난 쪽으로 코를 돌려야 줄어든다."""
    want = max(-0.5, min(0.5, math.atan2(k_y * lat, v_back + EPS)))
    return -v_back, max(-w_max, min(w_max, k_h * (want - herr)))

