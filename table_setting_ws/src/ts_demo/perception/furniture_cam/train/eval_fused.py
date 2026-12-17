#!/usr/bin/env python3
"""깊이 기하 + YOLO 합치기(furniture_cam.fuse)를 따로 둔 시뮬 장면으로 평가. 깊이만 / YOLO 만 / 둘 다 를 같은 사진으로 비교한다.

정답 짝: 검출의 영상 상자(YOLO 상자, 없으면 깊이 점 범위)와 정답 상자(보이는 부분)의 겹침.
가구(식기함·식탁)는 보이는 픽셀 1500 이상만 센다. 결과: 맞게 결정 / 틀리게 결정 / 모름(unknown) / 못 찾음,
그리고 헷갈리는 물건을 식기함·식탁이라고 한 수.

사용: ~/lerobot-venv/bin/python eval_fused.py ~/ts_furniture_data/capture/s4 --model ~/ts_furniture_data/models/furniture_v1.pt [--real-noise]
"""
import argparse
import glob
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', '..', 'scripts'))
sys.path.insert(0, HERE)
import furniture_cam as fc  # noqa: E402
import furniture_depth as fd  # noqa: E402
from eval_depth import degrade, nominal_T  # noqa: E402


def box_of(d):
    return d['yolo']['bbox'] if d['yolo'] else d['geom']['pix']


def overlap(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    aa = (a[2] - a[0]) * (a[3] - a[1])
    bb = (b[2] - b[0]) * (b[3] - b[1])
    return max(inter / max(1, aa + bb - inter), inter / max(1, aa) if aa < bb else 0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('--model', required=True)
    ap.add_argument('--n', type=int, default=600)
    ap.add_argument('--real-noise', action='store_true')
    a = ap.parse_args()
    rs = np.random.default_rng(7)
    yolo = fc.Yolo(os.path.expanduser(a.model))
    T = nominal_T()
    modes = ('depth', 'yolo', 'fused')
    st = {m: dict(ok=0, wrong=0, unk=0, miss=0, fp=0, n=0, nd=0) for m in modes}
    files = sorted(glob.glob(os.path.join(os.path.expanduser(a.run), 'gt', '*.json')))[:a.n]
    for f in files:
        gt = json.load(open(f))
        dep = cv2.imread(f.replace('/gt/', '/depth/').replace('.json', '.png'), cv2.IMREAD_UNCHANGED)
        rgb = cv2.imread(f.replace('/gt/', '/images/').replace('.json', '.jpg'))
        if a.real_noise:
            dep = degrade(dep, rgb, rs)
        geom = fd.analyze(dep, rgb=rgb, T_base_cam=T, floor_z=0.0)
        ydets = yolo(rgb)
        empty = dict(geom, objects=[])
        outs = {'depth': fc.fuse(geom, [], T=T), 'yolo': fc.fuse(empty, ydets, T=T), 'fused': fc.fuse(geom, ydets, T=T)}
        for m in modes:
            dets = outs[m]
            used = set()
            for l in gt['labels']:
                best, bo = None, 0.3
                for i, d in enumerate(dets):
                    o = overlap(box_of(d), l['bbox'])
                    if o > bo:
                        best, bo = i, o
                if l['cls'] in ('holder', 'table'):
                    if l['pixels'] < 1500:
                        if best is not None:
                            used.add(best)
                        continue
                    st[m]['n'] += 1
                    if best is None:
                        st[m]['miss'] += 1
                        continue
                    used.add(best)
                    c = dets[best]['cls']
                    if c == l['cls']:
                        st[m]['ok'] += 1
                    elif c == 'unknown':
                        st[m]['unk'] += 1
                    else:
                        st[m]['wrong'] += 1
                else:
                    if best is not None:
                        used.add(best)
                        st[m]['nd'] += 1
                        if dets[best]['cls'] in ('holder', 'table'):
                            st[m]['fp'] += 1
            # 정답 없는 곳(배경)에서 식기함·식탁이라고 한 것도 오검출
            for i, d in enumerate(dets):
                if i not in used and d['cls'] in ('holder', 'table'):
                    st[m]['fp'] += 1
    print(f'images {len(files)} real_noise={a.real_noise} yolo={yolo.backend}')
    for m in modes:
        s = st[m]
        n = max(1, s['n'])
        print(f"{m:6s} furniture {s['n']}: right {s['ok'] / n:.1%}  wrong {s['wrong'] / n:.1%}  unknown {s['unk'] / n:.1%}  "
              f"missed {s['miss'] / n:.1%} | holder/table claimed on distractor/background: {s['fp']} (distractors matched {s['nd']})")


if __name__ == '__main__':
    main()
