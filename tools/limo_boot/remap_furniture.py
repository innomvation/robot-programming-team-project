#!/usr/bin/env python3
"""remap.sh save 로 만든 시연장 지도에서 식기함·식탁 자리를 뽑아 가구 지도 (map.yaml 형식) 를 만든다 (노트북에서).

  python3 tools/limo_boot/remap_furniture.py <이름>            # LIMO ~/maps/room_<이름>.* 를 받아 뽑기
  python3 tools/limo_boot/remap_furniture.py <이름> --local DIR  # 이미 받은 파일로

결과: <작업 폴더>/furniture_map_<이름>.yaml + remap_<이름>.png (확인용 그림). LIMO ~/maps/ 에도 올린다.
그림을 보고 맞으면 LIMO 에서 bash remap.sh apply ~/maps/furniture_map_<이름>.yaml.

방법 (12/14 손으로 한 것과 같음):
- 지도의 막힌 칸 (검정) 을 이웃끼리 묶는다. 가벽처럼 큰 덩어리는 버리고, 크기가 가구만 한 덩어리를 후보로.
- 후보마다 가장 작은 회전 직사각형을 맞추고, 긴 변/짧은 변 비율로 식기함 (60×40, 1.5) · 식탁 (65×61, 1.07) 을 가른다.
- 저장 순간 LIMO 자세 (remap.sh save 가 기록, LIMO 를 출발 자리·방향에 둔 것) 를 출발 자리 (home) 로 본다.
  map 좌표는 지금 map.yaml 의 home_in_map 을 그대로 쓴다 (위치 추정 노드의 map 틀이 그대로 이어지게).
한계: 라이다가 못 본 변이 있으면 (식탁은 두 변만 보이기도 함) 중심이 몇 cm 틀릴 수 있다. 대기 자리 CheckFurniture 가 다시 고친다.
"""
import argparse
import math
import os
import re
import subprocess
import sys

import cv2
import numpy as np
import yaml

LIMO = 'wego@100.74.196.60'
SPEC = {'holder': (0.60, 0.40), 'table': (0.65, 0.61)}
GROUP_CELLS = 7            # 3 cm 칸 × 7 = 21 cm 안의 조각을 한 덩어리로 (12/14 식탁 조각 3 개가 7 에서 하나로. 가구는 가벽에서 40 cm 넘게 둔다)


def fetch(name, d):
    os.makedirs(d, exist_ok=True)
    for f in ('room_%s.pgm' % name, 'room_%s.yaml' % name, 'room_%s_pose.txt' % name):
        subprocess.run(['scp', '-q', '%s:maps/%s' % (LIMO, f), os.path.join(d, f)], check=True)
    subprocess.run(['scp', '-q', '%s:.config/ts_demo/map.yaml' % LIMO, os.path.join(d, 'map_now.yaml')], check=True)


def read_pose(path):
    t = open(path).read()
    xy = re.search(r'Translation: \[([-\d.]+), ([-\d.]+)', t)
    yaw = re.search(r'RPY \(degree\) \[[-\d.]+, [-\d.]+, ([-\d.]+)\]', t)
    if not xy or not yaw:
        sys.exit('저장 순간 LIMO 자세를 못 읽음: %s' % path)
    return float(xy.group(1)), float(xy.group(2)), math.radians(float(yaw.group(1)))


def candidates(pgm, meta):
    im = cv2.imread(pgm, cv2.IMREAD_UNCHANGED)
    res, (ox, oy) = float(meta['resolution']), meta['origin'][:2]
    h = im.shape[0]
    occ = (im < 50).astype(np.uint8)
    grow = cv2.dilate(occ, np.ones((GROUP_CELLS, GROUP_CELLS), np.uint8))   # 끊긴 변을 한 가구로 묶기 (12/14 식탁: 변 조각 3 개)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(grow, 8)
    out = []
    for i in range(1, n):
        ys, xs = np.nonzero((lab == i) & (occ > 0))           # 묶은 덩어리 안의 원래 막힌 칸만
        if len(xs) < 15:
            continue
        P = np.stack([ox + (xs + 0.5) * res, oy + (h - 1 - ys + 0.5) * res], 1).astype(np.float32)
        (cx, cy), (a, b), ang = cv2.minAreaRect(P)
        L, S = max(a, b), min(a, b)
        if not (0.3 <= L <= 0.95 and 0.2 <= S <= 0.9):         # 가벽·작은 점 버림
            continue
        yaw = math.radians(ang if a >= b else ang + 90)          # 긴 변 방향
        out.append({'c': (float(cx), float(cy)), 'L': float(L), 'S': float(S), 'yaw': yaw, 'n': len(xs)})
    return out, im, res, (ox, oy)


def classify(cands, prior, swap=False):
    """후보 둘을 식기함·식탁으로. 크기·비율은 라이다가 한두 변만 본 가구 (12/14 식탁) 에서 틀려서 못 믿는다 →
    지금 map.yaml 의 두 가구 자리 (지도 틀로 옮긴 것) 에 가까운 쪽으로 짝짓는다. 가구 자리를 서로 바꿨으면 --swap."""
    if len(cands) < 2:
        sys.exit('가구 후보가 %d 개뿐 — 식기함·식탁 둘레를 더 몰고 다시 save' % len(cands))
    best = None
    for i, a in enumerate(cands):
        for j, b in enumerate(cands):
            if i == j:
                continue
            cost = math.dist(a['c'], prior['holder']) + math.dist(b['c'], prior['table'])
            if best is None or cost < best[0]:
                best = (cost, a, b)
    h, t = best[1], best[2]
    if swap:
        h, t = t, h
    return {'holder': h, 'table': t}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('name')
    ap.add_argument('--local', default=None)
    ap.add_argument('--swap', action='store_true', help='그림에서 식기함·식탁 이름이 뒤바뀌었으면')
    a = ap.parse_args()
    d = a.local or os.path.expanduser('~/maps/remap_%s' % a.name)
    if not a.local:
        fetch(a.name, d)
    meta = yaml.safe_load(open(os.path.join(d, 'room_%s.yaml' % a.name)))
    hx, hy, hh = read_pose(os.path.join(d, 'room_%s_pose.txt' % a.name))
    cands, im, res, (ox, oy) = candidates(os.path.join(d, 'room_%s.pgm' % a.name), meta)
    cur = yaml.safe_load(open(os.path.join(d, 'map_now.yaml')))
    mx, my, mh = cur['home_in_map']
    prior = {}
    for f in cur.get('furniture') or []:                        # 지금 map.yaml (출발 자리 기준) → 새 SLAM 틀 (저장 순간 LIMO = 출발 자리)
        k = 'holder' if f.get('kind') == 'holder' else 'table'
        prior[k] = (hx + f['x'] * math.cos(hh) - f['y'] * math.sin(hh), hy + f['x'] * math.sin(hh) + f['y'] * math.cos(hh))
    pick = classify(cands, prior, a.swap)
    out = dict(cur)
    furn = []
    c_, s_ = math.cos(hh), math.sin(hh)
    C, S = math.cos(mh), math.sin(mh)
    for kind, f in pick.items():
        W, H = SPEC[kind]
        ca, sa = math.cos(f['yaw']), math.sin(f['yaw'])
        ru, rv = (hx - f['c'][0]) * ca + (hy - f['c'][1]) * sa, -(hx - f['c'][0]) * sa + (hy - f['c'][1]) * ca
        du, dv = max(0.0, W - f['L']), max(0.0, H - f['S'])   # 라이다가 못 본 변: 출발 자리에서 먼 쪽에 있다고 본다
        if du > 0.03 or dv > 0.03:
            su, sv = -math.copysign(du / 2, ru), -math.copysign(dv / 2, rv)
            f['c'] = (f['c'][0] + su * ca - sv * sa, f['c'][1] + su * sa + sv * ca)
            f['moved'] = (du, dv)
        dx, dy = f['c'][0] - hx, f['c'][1] - hy
        x, y, yw = dx * c_ + dy * s_, -dx * s_ + dy * c_, wrap(f['yaw'] - hh)
        if abs(yw) > math.pi / 2:                                # 긴 변 방향은 180° 같음 → 출발 방향 쪽으로
            yw = wrap(yw + math.pi)
        e = {'id': 'holder' if kind == 'holder' else 'table1', 'kind': kind, 'x': round(x, 4), 'y': round(y, 4), 'yaw': round(yw, 4),
             'w': SPEC[kind][0], 'h': SPEC[kind][1], 'hits': 4,
             'map_x': round(mx + x * C - y * S, 4), 'map_y': round(my + x * S + y * C, 4), 'map_yaw': round(yw + mh, 4)}
        if kind == 'table':
            e['number'] = 1
        furn.append(e)
        print('%s: 출발 자리 기준 앞 %.2f m, 왼쪽 %.2f m, %.0f° (지도 윤곽 %.2f×%.2f m, 칸 %d%s)' % (
            '식기함' if kind == 'holder' else '식탁', x, y, math.degrees(yw), f['L'], f['S'], f['n'],
            ', 못 본 변 %.0f·%.0f cm 만큼 먼 쪽으로 옮김' % (100 * f['moved'][0], 100 * f['moved'][1]) if f.get('moved') else ''))
    out['furniture'] = furn
    out['by'] = 'remap_furniture.py: room_%s 지도에서 뽑음 (저장 순간 LIMO 자세 = 출발 자리)' % a.name
    fy = os.path.join(d, 'furniture_map_%s.yaml' % a.name)
    yaml.safe_dump(out, open(fy, 'w'), allow_unicode=True, sort_keys=False)
    # 그림
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager as fm
    from matplotlib.patches import Polygon
    for p in fm.findSystemFonts():
        if 'NanumGothic' in p or 'NotoSansCJK' in p:
            fm.fontManager.addfont(p); plt.rcParams['font.family'] = fm.FontProperties(fname=p).get_name(); break
    h, w = im.shape
    fig, ax = plt.subplots(figsize=(10, 10))
    ax.imshow(im, cmap='gray', extent=[ox, ox + w * res, oy, oy + h * res])
    for c in cands:
        ax.plot(*c['c'], 'y+', ms=10)
    for kind, f in pick.items():
        W, H = SPEC[kind]
        ca, sa = math.cos(f['yaw']), math.sin(f['yaw'])
        P = [(f['c'][0] + ca * u - sa * v, f['c'][1] + sa * u + ca * v) for u, v in [(-W/2, -H/2), (W/2, -H/2), (W/2, H/2), (-W/2, H/2)]]
        col = 'orange' if kind == 'holder' else 'deepskyblue'
        ax.add_patch(Polygon(P, closed=True, fill=False, ec=col, lw=3))
        ax.text(*f['c'], '식기함' if kind == 'holder' else '식탁', color=col, ha='center', fontsize=13, fontweight='bold')
    ax.plot(hx, hy, 'go', ms=12)
    ax.arrow(hx, hy, 0.4 * math.cos(hh), 0.4 * math.sin(hh), width=0.03, color='g')
    ax.text(hx, hy - 0.2, '출발 자리 (저장 순간 LIMO)', color='g', ha='center')
    ax.grid(alpha=0.4); ax.set_title('room_%s: 뽑은 식기함·식탁 (노란 + = 가구 후보, 1칸 = 1 m)' % a.name)
    png = os.path.join(d, 'remap_%s.png' % a.name)
    plt.tight_layout(); plt.savefig(png, dpi=90)
    subprocess.run(['scp', '-q', fy, '%s:maps/' % LIMO])
    print('가구 지도: %s (LIMO ~/maps/ 에도 올림)\n그림: %s' % (fy, png))
    print('맞으면 LIMO 에서: bash ~/ts_demo/remap.sh apply ~/maps/furniture_map_%s.yaml' % a.name)


if __name__ == '__main__':
    main()
