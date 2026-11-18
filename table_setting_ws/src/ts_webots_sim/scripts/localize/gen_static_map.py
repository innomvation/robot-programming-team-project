#!/usr/bin/env python3
"""11/18 물체 지도 모드(SCEN_SEMMAP=1)의 정적 지도: 벽·고정 구조물만 (식기함·식탁 다리는 넣지 않는다).

식탁·식기함은 옮겨질 수 있으므로 위치 추정용 지도에서 뺀다 (옮겨도 AMCL 이 깨지지 않게). 그 둘은 물체 지도(scripts/semantic_map)가 따로 관리한다.
실물에서는 식탁·식기함을 치운 방을 slam_toolbox 로 한 번 지도 만들기 (docs/status/2026-11-18-semantic-map.md 의 절차).
시뮬은 월드 기하(방 둘레 벽 + 식기함 쪽 벽, 값은 scenario_layout.py)를 그대로 그린다.

usage: gen_static_map.py [--out DIR]  -> DIR/semmap_walls.pgm, .yaml (기본 worlds/generated). yaml 경로를 출력
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
import scenario_layout as L  # noqa: E402

RES = 0.02
# 원점을 반 칸 옮겨 벽 안쪽 면이 칸 가운데에 오게 한다 (AMCL 거리장은 칸 가운데까지 잼 -> 면이 칸 끝이면 1 cm 어긋남)
X0, X1 = L.ROOM_WALLS['x0'] - 0.3 - RES / 2, L.WALL_X + 0.3
Y0, Y1 = L.ROOM_WALLS['y0'] - 0.3 - RES / 2, L.ROOM_WALLS['y1'] + 0.3


def walls():
    """벽 사각형 목록 (x0, x1, y0, y1), 월드(=지도) 좌표. 벽 두께 4 cm 로 그림 (월드 벽 2 cm, 라이다는 안쪽 면만 봄)."""
    return [(L.WALL_X, L.WALL_X + 0.04, Y0, Y1),
            (L.ROOM_WALLS['x0'] - 0.04, L.ROOM_WALLS['x0'], Y0, Y1),
            (X0, X1, L.ROOM_WALLS['y0'] - 0.04, L.ROOM_WALLS['y0']),
            (X0, X1, L.ROOM_WALLS['y1'], L.ROOM_WALLS['y1'] + 0.04)]


def main():
    out = os.path.join(HERE, '..', '..', 'worlds', 'generated')
    if '--out' in sys.argv:
        out = sys.argv[sys.argv.index('--out') + 1]
    os.makedirs(out, exist_ok=True)
    W, Hh = int(math.ceil((X1 - X0) / RES)), int(math.ceil((Y1 - Y0) / RES))
    img = [[254] * W for _ in range(Hh)]
    for (a, b, c, d) in walls():
        for j in range(Hh):
            y = Y0 + (j + 0.5) * RES
            if not (c - 1e-6 <= y <= d + 1e-6):
                continue
            for i in range(W):
                x = X0 + (i + 0.5) * RES
                if a - 1e-6 <= x <= b + 1e-6:
                    img[Hh - 1 - j][i] = 0
    # 방 밖은 모르는 곳(205)으로: 벽 바깥
    for j in range(Hh):
        y = Y0 + (j + 0.5) * RES
        for i in range(W):
            x = X0 + (i + 0.5) * RES
            if img[Hh - 1 - j][i] != 0 and not (L.ROOM_WALLS['x0'] <= x <= L.WALL_X and L.ROOM_WALLS['y0'] <= y <= L.ROOM_WALLS['y1']):
                img[Hh - 1 - j][i] = 205
    pgm = os.path.join(out, 'semmap_walls.pgm')
    with open(pgm, 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (W, Hh))
        f.write(bytes(v for row in img for v in row))
    yml = os.path.join(out, 'semmap_walls.yaml')
    open(yml, 'w').write('image: semmap_walls.pgm\nmode: trinary\nresolution: %.3f\norigin: [%.3f, %.3f, 0.0]\n'
                         'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n' % (RES, X0, Y0))
    print(os.path.abspath(yml))


if __name__ == '__main__':
    main()
