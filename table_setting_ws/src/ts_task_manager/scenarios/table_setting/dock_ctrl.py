"""우리 단순 도킹 제어기 (Stanley 식). BT Dock 노드와 흉내 탐색 (ts_demo/scripts/tune_simple_dock.py) 이 같은 식을 쓴다.

주차 줄 기준: s = 앞뒤 (주차 자리 0, 그 앞은 음수), lat = 옆 어긋남 (+ = 줄의 왼쪽), herr = 로봇 방향 - 주차 방향 (rad).
  v = v_dock, 남은 거리가 slow_m 안이면 비례해서 줄임 (v_end 아래로는 안 내려감)
  w = -(k_h·herr + atan2(k_y·lat, v + EPS)), ±w_max
멈췄다 돌기 없음. 남은 거리 ≤ DONE_M 이거나 지나치면 끝.
"""
import math

EPS = 0.05
DONE_M = 0.01


def command(s, lat, herr, v_dock, k_h, k_y, w_max, slow_m, v_end):
    """(v, w, 끝났는지)."""
    rem = -s
    if rem <= DONE_M:
        return 0.0, 0.0, True
    v = v_dock if rem >= slow_m else max(min(v_end, v_dock), v_dock * rem / slow_m)
    w = -(k_h * herr + math.atan2(k_y * lat, v + EPS))
    return v, max(-w_max, min(w_max, w)), False


def to_line(x, y, yaw, px, py, ph):
    """로봇 (x, y, yaw) 를 주차 자리 (px, py, ph) 의 줄 기준 (s, lat, herr) 으로."""
    c, s_ = math.cos(ph), math.sin(ph)
    dx, dy = x - px, y - py
    return dx * c + dy * s_, -dx * s_ + dy * c, math.atan2(math.sin(yaw - ph), math.cos(yaw - ph))
