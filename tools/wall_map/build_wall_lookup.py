#!/usr/bin/env python3
"""벽 지도 위치 찾기용 표를 만든다 (노트북에서, scipy 사용). LIMO 쪽은 numpy 만으로 이 표를 읽는다.
- 쓰는 점: room_1204 원본 지도의 막힌 칸 중 식기함·식탁 자리 (옮길 수 있음) 를 뺀 것 = 벽 + 붙박이 장애물
- 표: 칸마다 가장 가까운 벽 점 좌표 (room 틀, m) 와 그 거리
- 틀 변환: 출발 자리가 room 틀에서 home_1204.json 의 자세
결과: wall_lookup_1204.npz
"""
import json
import numpy as np
import yaml
from PIL import Image
from scipy import ndimage

y = yaml.safe_load(open('room_1204.yaml'))
im = np.array(Image.open('room_1204.pgm'))
H, W = im.shape
res = float(y['resolution'])
ox, oy = map(float, y['origin'][:2])
occ = im < 100
free = im > 250

# 옮길 수 있는 가구 자리는 뺀다 (가운데, 크기 + 여유 10 cm)
KEEP_FURNITURE = True   # 12/04 리드: 이 배치가 최종 -> 가구도 지도에 둔다 (False 면 뺌)
for x, yv, sx, sy in ([] if KEEP_FURNITURE else [(2.197, -0.017, 0.84, 0.60), (5.595, -0.433, 0.84, 0.78)]):
    u, v = int((x - ox) / res), int(H - 1 - (yv - oy) / res)
    hx, hy = int((sx / 2 + 0.1) / res), int((sy / 2 + 0.1) / res)
    occ[max(0, v - hy):v + hy, max(0, u - hx):u + hx] = False

# 바깥으로 여유 1 m (지도 밖 점도 가까운 벽을 찾게)
pad = int(1.0 / res)
occ_p = np.pad(occ, pad)
dist, (iv, iu) = ndimage.distance_transform_edt(~occ_p, return_indices=True)
Hp, Wp = occ_p.shape
ox_p, oy_p = ox - pad * res, oy - pad * res
nx = (ox_p + (iu + 0.5) * res).astype(np.float32)
ny = (oy_p + (Hp - 1 - iv + 0.5) * res).astype(np.float32)

# 전역 찾기 후보 자리: 빈 칸 중 벽에서 25 cm 넘게 떨어진 곳, 25 cm 간격
free_p = np.pad(free, pad)
cand = free_p & (dist * res > 0.25)
vv, uu = np.nonzero(cand)
step = int(0.25 / res)
keep = (vv % step == 0) & (uu % step == 0)
cands = np.stack([ox_p + (uu[keep] + 0.5) * res, oy_p + (Hp - 1 - vv[keep] + 0.5) * res], 1).astype(np.float32)

home = json.load(open('home_1204.json'))['home_in_room_1204_map']
np.savez_compressed('wall_lookup_1204.npz', nx=nx, ny=ny, dist=(dist * res).astype(np.float32),
                    origin=np.array([ox_p, oy_p]), res=np.array(res), shape=np.array([Hp, Wp]),
                    cands=cands, home_room=np.array([home['x'], home['y'], home['yaw']]))
print(f'표 {Hp}x{Wp}, 벽 점 {int(occ.sum())}, 전역 후보 {len(cands)} 곳')
