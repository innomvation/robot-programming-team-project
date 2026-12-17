#!/usr/bin/env python3
"""cam_burst.py 가 찍은 /tmp/vb 에서 화면이 멈춘 구간 (팔이 선 곳) 마다 가운데 한 장만 /tmp/vs/stillK.jpg 로 골라 낸다 (전송량 줄이기).
usage: python3 cam_still.py   → /tmp/vs/still*.jpg, /tmp/vs/segs.txt
"""
import cv2, glob, numpy as np, shutil, os
fs = sorted(glob.glob('/tmp/vb/[0-9]*.jpg')); prev = None; d = []
for f in fs:
    g = cv2.cvtColor(cv2.imread(f), cv2.COLOR_BGR2GRAY).astype(np.int16)
    d.append(99 if prev is None else float(np.abs(g - prev).mean())); prev = g
segs = []; s = None
for i, v in enumerate(d + [99]):
    if v < 2.5:
        s = i if s is None else s
    elif s is not None:
        if i - s >= 4: segs.append((s, i - 1))
        s = None
shutil.rmtree('/tmp/vs', ignore_errors=True); os.makedirs('/tmp/vs')
for k, (a, b) in enumerate(segs):
    shutil.copy(fs[(a + b) // 2], '/tmp/vs/still%d.jpg' % k)
open('/tmp/vs/segs.txt', 'w').write('frames %d segs %s\n' % (len(fs), segs))
