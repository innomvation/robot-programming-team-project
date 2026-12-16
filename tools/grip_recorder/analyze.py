#!/usr/bin/env python3
"""grip_recorder 사진 폴더에 쥔 접시 YOLO 를 데스크탑에서 돌린다 (LIMO GPU 메모리 부족 때문).
  python analyze.py MODEL.pt OUT/1216_xxxxxx_held [OUT/... 여러 개]
폴더마다 frames_yolo.csv (장마다 인식·확신도·상자·앞 장과 이동) + 한 줄 요약."""
import csv, glob, os, sys
import numpy as np
from ultralytics import YOLO

m = YOLO(sys.argv[1], task='detect')
for d in sys.argv[2:]:
    rows, prev = [], None
    for p in sorted(glob.glob(os.path.join(d, 'grec_*.jpg'))):
        r = m.predict(p, imgsz=640, conf=0.25, verbose=False)[0]
        H, W = r.orig_shape
        row = {'photo': os.path.basename(p), 'seen': 0, 'conf': '', 'cx': '', 'cy': '', 'w': '', 'h': '', 'move': ''}
        if len(r.boxes):
            i = int(r.boxes.conf.argmax()); x1, y1, x2, y2 = [float(v) for v in r.boxes.xyxy[i]]
            b = ((x1 + x2) / 2 / W, (y1 + y2) / 2 / H, (x2 - x1) / W, (y2 - y1) / H)
            row.update(seen=1, conf=round(float(r.boxes.conf[i]), 3), cx=round(b[0], 3), cy=round(b[1], 3), w=round(b[2], 3), h=round(b[3], 3))
            if prev:
                row['move'] = round(float(np.hypot(b[0] - prev[0], b[1] - prev[1])), 3)
            prev = b
        else:
            prev = None
        rows.append(row)
    with open(os.path.join(d, 'frames_yolo.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, list(rows[0]) if rows else ['photo']); w.writeheader(); w.writerows(rows)
    seen = [r for r in rows if r['seen']]; mv = [r['move'] for r in rows if r['move'] != '']
    print('%s: %d 장 중 %d 장 인식 (%.0f %%), 확신도 평균 %s, 상자 이동 평균 %s, 상자 크기 평균 %s' % (
        os.path.basename(d), len(rows), len(seen), 100.0 * len(seen) / max(1, len(rows)),
        round(float(np.mean([r['conf'] for r in seen])), 2) if seen else '-', round(float(np.mean(mv)), 3) if mv else '-',
        round(float(np.mean([r['w'] * r['h'] for r in seen])), 3) if seen else '-'))
