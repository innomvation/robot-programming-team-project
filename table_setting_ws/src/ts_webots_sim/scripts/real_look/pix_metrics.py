#!/usr/bin/env python3
"""픽셀 비교 숫자: 실물 프레임 vs 시뮬 렌더 (같은 index).
- cup_iou / top_px / side_px : 쥐기 직전(닫기 30 프레임 전 ~ 5 뒤, 5 프레임마다) 흰 컵 마스크 IoU, 윗 테두리 높이 차, 좌우 끝 차 (px, 640x480)
- hist   : 모든 프레임의 색 히스토그램(HSV 30x32) Bhattacharyya 거리 평균 (0 = 같음, 1 = 전혀 다름)
- bright : 평균 밝기 차 (시뮬 - 실물, 0~255)
usage: pix_metrics.py INFO.json REAL_DIR SIM_DIR [N_FRAMES]"""
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from real_mask import cup_mask  # noqa: E402

info, rd, sd = json.load(open(sys.argv[1])), sys.argv[2], sys.argv[3]
n = int(sys.argv[4]) if len(sys.argv) > 4 else 1222
iou, top, side = [], [], []
for v in info.values():
    for i in range(v['close'] - 30, v['close'] + 6, 5):
        a, b = cup_mask(cv2.imread('%s/%04d.jpg' % (rd, i))), cup_mask(cv2.imread('%s/%04d.jpg' % (sd, i)))
        if a is None:
            continue
        if b is None:
            iou.append(0.0)
            continue
        iou.append((a & b).sum() / max(1, (a | b).sum()))
        ya, yb = np.where(a.any(1))[0][0], np.where(b.any(1))[0][0]
        top.append(abs(int(ya) - int(yb)))
        xa, xb = np.where(a[400])[0], np.where(b[400])[0]
        if len(xa) and len(xb):
            side += [abs(int(xa[0]) - int(xb[0])), abs(int(xa[-1]) - int(xb[-1]))]
hd, br = [], []
for i in range(0, n, 10):
    a, b = cv2.imread('%s/%04d.jpg' % (rd, i)), cv2.imread('%s/%04d.jpg' % (sd, i))
    ha, hb = [cv2.calcHist([cv2.cvtColor(x, cv2.COLOR_BGR2HSV)], [0, 1], None, [30, 32], [0, 180, 0, 256]) for x in (a, b)]
    hd.append(cv2.compareHist(cv2.normalize(ha, None), cv2.normalize(hb, None), cv2.HISTCMP_BHATTACHARYYA))
    br.append(float(b.mean() - a.mean()))
r = {'sim': sd, 'cup_iou': round(float(np.mean(iou)), 3), 'top_px': round(float(np.mean(top)), 1) if top else None,
     'side_px': round(float(np.mean(side)), 1) if side else None, 'hist': round(float(np.mean(hd)), 3), 'bright': round(float(np.mean(br)), 1)}
print(json.dumps(r))
