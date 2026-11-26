"""Webots 실행기 시연(run_webots_demo.sh) 공용 값: 가구·물건 치수, 좌표 계산.

세상 좌표 = LIMO 출발 자세 (x 앞, y 왼쪽). 실행기의 home 틀과 같다 (에피소드마다 LIMO 를 여기로 옮기고 home 을 다시 기록).
치수 출처: docs/setup/limo_demo_runner.md, config/demo_runner.yaml geom (식기함 60 x 40 윗면 0.167, 식탁 65 x 61 윗면 0.162,
종이컵 다리, 상판 아래 끝 0.09 = 라이다(0.12) 가 옆면(스커트)을 직사각형으로 봄).
"""
import math

# 가구: 상판 (긴 변 x, 짧은 변 y), 윗면 높이, 옆면(스커트) 아래 끝, 다리(종이컵) 중심 간격
# 11/23 실물 맞춤 (docs/status/2026-11-23-sim-real-sizes.md): 다리 = 엎은 종이컵 (높이 9.2, 입구 7, 밑면 5.3 cm, docs/design/overview.md),
# 검은 판 (옆면) 은 판 크기 그대로 (사진: 다리 위 검은 띠가 상판 끝과 같은 면), 아래 끝 = 컵 위 = 0.092. 식기함 다리 간격 = 11/18 실측 스캔 가운데값
HOLDER = dict(top=(0.60, 0.40), top_z=0.167, skirt=(0.60, 0.40), skirt_z0=0.092, legs=(0.497, 0.312))
TABLE = dict(top=(0.65, 0.61), top_z=0.162, skirt=(0.65, 0.61), skirt_z0=0.092, legs=(0.547, 0.522))
BOARD_T = 0.010          # 상판 (검은 우드락 5 mm x 2, ADR-1). 옆면 띠와 같은 색
LEG_R, LEG_H = 0.035, 0.092           # 다리 아래 (컵 입구) 반지름, 높이
LEG_R_TOP = 0.0265                    # 다리 위 (컵 밑면) 반지름
LEG_COLORS = [(0.10, 0.25, 0.65), (0.95, 0.78, 0.10), (0.80, 0.15, 0.12), (0.95, 0.95, 0.93), (0.12, 0.20, 0.45)]   # 파랑·노랑·빨강·흰색·무늬 (사진)

# 식기함 위 물건 (팔 목록 kind = demo_runner.ARM_KIND). 반높이 = 윗면 위 중심 높이
ITEMS = {
    'plate': dict(kind='plate', half_h=0.006),
    'cup': dict(kind='paper_cup', half_h=0.046),
    'spoon': dict(kind='spoon', half_h=0.005),
    'chopsticks': dict(kind='chopsticks', half_h=0.004),
}
ORDER = ['plate', 'cup', 'spoon', 'chopsticks']

# LIMO 몸 (판정용): base_link 가운데, 322 x 220 mm
BODY = (0.322, 0.220)
LIMO_Z = 0.145


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def rect_corners(c, yaw, size):
    hx, hy = size[0] / 2, size[1] / 2
    cs, sn = math.cos(yaw), math.sin(yaw)
    return [(c[0] + cs * x - sn * y, c[1] + sn * x + cs * y) for x, y in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]


def in_rect(p, c, yaw, size, margin=0.0):
    x, y = compose(inv((c[0], c[1], yaw)), (p[0], p[1], 0.0))[:2]
    return abs(x) <= size[0] / 2 - margin and abs(y) <= size[1] / 2 - margin


def _seg_dist(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    L2 = ax * ax + ay * ay
    t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / L2))
    return math.hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * ay)


def _segs_cross(a, b, c, d):
    def o(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return o(a, b, c) * o(a, b, d) < 0 and o(c, d, a) * o(c, d, b) < 0


def poly_gap(P, Q):
    """두 볼록 다각형 (꼭짓점 목록) 사이 거리 (겹치면 0)."""
    n, m = len(P), len(Q)
    for i in range(n):
        for j in range(m):
            if _segs_cross(P[i], P[(i + 1) % n], Q[j], Q[(j + 1) % m]):
                return 0.0
    d = min(min(_seg_dist(p, Q[j], Q[(j + 1) % m]) for j in range(m)) for p in P)
    d = min(d, min(min(_seg_dist(q, P[i], P[(i + 1) % n]) for i in range(n)) for q in Q))
    return d


def seg_rect_gap(a, b, c, yaw, size):
    """선분 a-b 와 직사각형 사이 거리 (지나가면 0)."""
    R = rect_corners(c, yaw, size)
    if in_rect(a, c, yaw, size) or in_rect(b, c, yaw, size):
        return 0.0
    for i in range(4):
        if _segs_cross(a, b, R[i], R[(i + 1) % 4]):
            return 0.0
    d = min(_seg_dist(a, R[i], R[(i + 1) % 4]) for i in range(4))
    d = min(d, min(_seg_dist(b, R[i], R[(i + 1) % 4]) for i in range(4)))
    return min(d, min(_seg_dist(q, a, b) for q in R))


# 헷갈리게 하는 물체 (리드 11/22 'look-alikes'): 라이다 높이 (0.12 m) 에서 식기함·식탁과 비슷하게 보이는 것들. 이름 -> (모양, 치수 m, 색)
#   box: 바닥부터 높이 h 의 상자 (x, y, h). solid6040 = 식기함과 같은 60 x 40 이지만 다리·상판 구조 없이 꽉 찬 상자 (윗면 0.167)
#   chair: 다리 4 개 (40 x 40, 반지름 1.5 cm) + 앉는 판 (0.45 m), stool: 둥근 다리 3 개 + 둥근 판, bin: 원통, cabinet: 긴 낮은 장, backpack: 불규칙
CLUTTER = {
    'box5535': ('box', (0.55, 0.35, 0.35)), 'box7045': ('box', (0.70, 0.45, 0.30)), 'box5050': ('box', (0.50, 0.50, 0.40)),
    'box6060': ('box', (0.60, 0.60, 0.25)), 'box8040': ('box', (0.80, 0.40, 0.30)), 'solid6040': ('box', (0.60, 0.40, 0.167)),
    'chair': ('chair', (0.40, 0.40, 0.45)), 'stool': ('stool', (0.32, 0.32, 0.45)), 'bin': ('bin', (0.30, 0.30, 0.40)),
    'cabinet': ('box', (1.20, 0.40, 0.60)), 'backpack': ('backpack', (0.32, 0.22, 0.42)),
    # 벽 (배치 r = 실제 시연 배치, 리드 11/23 벤치마크): 왼쪽 벽 (식기함 짧은 변이 닿음)·오른쪽 벽 (식탁이 닿음). 얇은 긴 상자
    'wall_l': ('box', (3.00, 0.05, 0.50)), 'wall_r': ('box', (3.00, 0.05, 0.50)),
    # 실제 시연 방 (배치 real, 리드 11/23 사진): 검은 하드 케이스, 파란 가방, 둥근 의자 4 개 (5 발 받침 -> 다리 3 개로 근사), 초록 작업대, 뒤 벽
    'case4535': ('box', (0.45, 0.35, 0.35)), 'bag': ('backpack', (0.32, 0.22, 0.42)),
    'stool2': ('stool', (0.35, 0.35, 0.45)), 'stool3': ('stool', (0.35, 0.35, 0.45)), 'stool4': ('stool', (0.35, 0.35, 0.45)),
    'bench': ('box', (1.20, 0.60, 0.80)), 'wall_back': ('box', (5.00, 0.05, 0.60)),
    # 식탁 비슷한 것 (배치 tl, 리드 11/23 밤: 후보를 하나씩 확인해 아니면 장애물로 기억하는지). 라이다 높이에서 곧은 옆면 상자.
    # tl_same 은 식탁과 같은 65 x 61 (모양으로는 못 가림 -> 식기함과의 맵 상대 배치로만 가림)
    'tl_same': ('box', (0.65, 0.61, 0.20)), 'tl_6060': ('box', (0.60, 0.60, 0.20)), 'tl_7061': ('box', (0.70, 0.61, 0.20)),
    'tl_6550': ('box', (0.65, 0.50, 0.20)), 'tl_8060': ('box', (0.80, 0.60, 0.20)), 'tl_5555': ('box', (0.55, 0.55, 0.20)),
    # 식기함 <-> 식탁 사이 막기 (배치 tb, 리드 11/23 밤): 바로 가는 길을 막는 벽 (양 끝으로 돌아감), 라이다 (12 cm) 보다 낮은 상자, 검은 상자
    'tb_wall': ('box', (0.05, 1.00, 0.40)), 'tb_low': ('box', (0.30, 0.30, 0.08)), 'tb_black': ('box', (0.40, 0.30, 0.30)),
}
REAL_ONLY = ('wall_l', 'wall_r', 'case4535', 'bag', 'stool2', 'stool3', 'stool4', 'bench', 'wall_back',
             'tl_same', 'tl_6060', 'tl_7061', 'tl_6550', 'tl_8060', 'tl_5555', 'tb_wall', 'tb_low', 'tb_black')   # 무작위 배치에는 안 씀
CLUTTER_ORDER = list(CLUTTER)


def clutter_footprint(name):
    """판정·배치용 바닥 윤곽 (x, y) m."""
    return CLUTTER[name][1][:2]
