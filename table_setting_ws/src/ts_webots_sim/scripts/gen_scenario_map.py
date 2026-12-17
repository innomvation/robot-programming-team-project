#!/usr/bin/env python3
"""11/18 실물형 모드(SCEN_REAL=1): 시나리오 월드의 "미리 만든 지도" (AMCL 용 점유 격자, 라이다 높이 0.111 m 단면).

실물에서는 SLAM 으로 지도를 만들지만, 시뮬은 월드 기하(벽, 식기함·식탁 종이컵 다리)를 그대로 그린다.
라이다 높이에서 보이는 것만: 벽(높이 0.3~0.5), 종이컵 다리(판은 16 cm 라 라이다보다 위). 값은 scenario_layout.py.

usage: gen_scenario_map.py [--out DIR]   -> DIR/scenario_2seat.pgm, .yaml (기본 worlds/generated). yaml 경로를 출력
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import scenario_layout as L  # noqa: E402

RES = 0.02
X0, X1 = L.ROOM_WALLS['x0'] - 0.2, L.WALL_X + 0.2
Y0, Y1 = L.ROOM_WALLS['y0'] - 0.2, L.ROOM_WALLS['y1'] + 0.2


def main():
    out = os.path.join(HERE, '..', 'worlds', 'generated')
    if '--out' in sys.argv:
        out = sys.argv[sys.argv.index('--out') + 1]
    os.makedirs(out, exist_ok=True)
    W, Hh = int(math.ceil((X1 - X0) / RES)), int(math.ceil((Y1 - Y0) / RES))
    img = [[254] * W for _ in range(Hh)]       # 254 = 빈 곳

    def occ(x, y):
        i, j = int((x - X0) / RES), int((y - Y0) / RES)
        if 0 <= i < W and 0 <= j < Hh:
            img[Hh - 1 - j][i] = 0              # pgm 은 위가 y 큰 쪽

    def rect(x0, x1, y0, y1):
        x = x0
        while x <= x1:
            y = y0
            while y <= y1:
                occ(x, y)
                y += RES / 2
            x += RES / 2
    rect(L.WALL_X, L.WALL_X + 0.04, Y0, Y1)                                   # 식기함 쪽 벽
    rect(L.ROOM_WALLS['x0'] - 0.04, L.ROOM_WALLS['x0'], Y0, Y1)               # 서쪽
    rect(X0, X1, L.ROOM_WALLS['y0'] - 0.04, L.ROOM_WALLS['y0'])               # 남쪽
    rect(X0, X1, L.ROOM_WALLS['y1'], L.ROOM_WALLS['y1'] + 0.04)               # 북쪽
    for _, (cx, cy) in L.leg_points():
        r = L.LEG_R_LIDAR
        n = 48
        for k in range(n):
            a = 2 * math.pi * k / n
            for rr in (r - 0.005, r):
                occ(cx + rr * math.cos(a), cy + rr * math.sin(a))
    pgm = os.path.join(out, 'scenario_2seat_map.pgm')
    with open(pgm, 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (W, Hh))
        f.write(bytes(v for row in img for v in row))
    yml = os.path.join(out, 'scenario_2seat_map.yaml')
    open(yml, 'w').write('image: scenario_2seat_map.pgm\nmode: trinary\nresolution: %.3f\norigin: [%.3f, %.3f, 0.0]\n'
                         'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n' % (RES, X0, Y0))
    print(os.path.abspath(yml))


if __name__ == '__main__':
    main()
