#!/usr/bin/env python3
"""room_1204 SLAM 지도를 정돈한다.
- 잡티·빔 자국 제거, 방 안은 빈 곳(흰색), 방 밖은 모름(회색)
- 벽: 방 윤곽을 매끈하게 다듬어 두께 일정한 한 줄로 (방이 네모가 아니므로 모양은 그대로)
- 장애물 C·D: 지름 0.30 m 원
- 식기함·식탁(예정)은 위치가 바뀔 수 있어 지도에는 안 넣고 RViz 마커로만 표시
결과: room_1204_clean.pgm/.yaml, room_1204_walls.json (시뮬 월드용 벽 꼭짓점, 지도 좌표 m)
"""
import json
import cv2
import numpy as np
import yaml
from PIL import Image
from scipy import ndimage

SRC = 'room_1204'
OBSTACLES = [(4.35, -0.95, 0.15), (2.72, -1.18, 0.15)]   # x, y, 반지름 (m)
FURNITURE = [(2.21, -0.03, 0.84, 0.60), (5.47, -0.56, 0.84, 0.78)]  # 지도에서 지울 가구 자국 (가운데, 크기)
WALL_T = 0.06        # 벽 두께 (m)
SMOOTH_M = 0.12      # 윤곽 단순화 허용 오차 (m)

y = yaml.safe_load(open(SRC + '.yaml'))
im = np.array(Image.open(SRC + '.pgm'))
H, W = im.shape
res = y['resolution']
ox, oy = y['origin'][:2]
px = lambda x, yv: (int(round((x - ox) / res)), int(round(H - 1 - (yv - oy) / res)))

occ = im < 100
free = im > 250

# 1. 가구·장애물 자국은 먼저 빈 곳으로 (나중에 장애물만 다시 그림)
for x, yv, sx, sy in FURNITURE:
    u, v = px(x, yv)
    hx, hy = int(sx / res / 2) + 3, int(sy / res / 2) + 3
    occ[v - hy:v + hy, u - hx:u + hx] = False
    free[v - hy:v + hy, u - hx:u + hx] = True
for x, yv, r in OBSTACLES:
    u, v = px(x, yv)
    k = int(r / res) + 3
    occ[v - k:v + k, u - k:u + k] = False
    free[v - k:v + k, u - k:u + k] = True

# 2. 방 안 = 빈 곳 + 벽으로 둘러싸인 곳 (빔 사이 틈은 메움)
room = ndimage.binary_closing(free, iterations=5)   # 빈 바닥만 기준 (벽 바깥 잡점 무시)
room = ndimage.binary_fill_holes(room)
lab, n = ndimage.label(room)
room = lab == (1 + int(np.argmax(ndimage.sum(room, lab, range(1, n + 1)))))
room = ndimage.binary_opening(room, iterations=4)
room = ndimage.binary_dilation(room, iterations=2)  # 벽 자리까지 넓힘

# 3. 윤곽을 매끈하게
cs, _ = cv2.findContours(room.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
c = max(cs, key=cv2.contourArea)
c = cv2.approxPolyDP(c, SMOOTH_M / res, True)


def drop_spikes(c, side_max=0.4 / res, poke_max=0.25 / res):
    """양옆 변이 짧고(40 cm 아래) 이웃을 이은 선에서 25 cm 안으로 튀어나온 꼭짓점을 뺀다 (뾰족한 돌기)."""
    p = c.reshape(-1, 2).astype(float)
    changed = True
    while changed and len(p) > 4:
        changed = False
        for i in range(len(p)):
            a, b, d = p[i - 1], p[i], p[(i + 1) % len(p)]
            la, lb = np.linalg.norm(b - a), np.linalg.norm(d - b)
            ad = d - a
            poke = abs(ad[0] * (b - a)[1] - ad[1] * (b - a)[0]) / (np.linalg.norm(ad) + 1e-9)
            if la < side_max and lb < side_max and poke < poke_max:
                p = np.delete(p, i, axis=0)
                changed = True
                break
    return p.round().astype(np.int32).reshape(-1, 1, 2)


c = drop_spikes(c)

out = np.full((H, W), 205, np.uint8)                    # 모름
cv2.fillPoly(out, [c], 254)                             # 방 안 = 빈 곳
cv2.polylines(out, [c], True, 0, max(1, int(round(WALL_T / res))))  # 벽
for x, yv, r in OBSTACLES:
    cv2.circle(out, px(x, yv), int(round(r / res)), 0, -1)

Image.fromarray(out).save(SRC + '_clean.pgm')
yy = dict(y)
yy['image'] = SRC + '_clean.pgm'
yaml.safe_dump(yy, open(SRC + '_clean.yaml', 'w'), sort_keys=False)

pts = [[round(ox + (p[0][0] + 0.5) * res, 3), round(oy + (H - 1 - p[0][1] + 0.5) * res, 3)] for p in c]
json.dump({'frame': 'map', 'resolution': res, 'wall_thickness': WALL_T,
           'walls': pts, 'obstacles': [{'x': x, 'y': yv, 'r': r} for x, yv, r in OBSTACLES]},
          open(SRC + '_walls.json', 'w'), ensure_ascii=False, indent=1)
area = cv2.contourArea(c) * res * res
print(f'벽 꼭짓점 {len(pts)}개, 방 넓이 {area:.1f} m2')
