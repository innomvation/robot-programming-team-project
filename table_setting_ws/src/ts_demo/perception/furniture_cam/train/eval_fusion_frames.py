#!/usr/bin/env python3
"""저장한 장면(capture_real.py 폴더)을 예전 합치기(11/22, gate 없음)와 새 합치기(크기 증거 gate, 라이다 포함)로 똑같이 다시 돌려 비교한다.

정답:
  --gt <월드 json> (시뮬 시험 월드): odom = 월드 좌표라 검출 가운데·옆면을 월드로 옮겨 어느 물체인지 정함 (test_furniture_cam_sim.py 와 같은 규칙)
  --labels <폴더> (실물): f_000001.txt (YOLO 형식, 0 holder 1 table 2 distractor) 와 상자 IoU 0.3 이상이면 그 물체
사용:
  ~/lerobot-venv/bin/python eval_fusion_frames.py ~/ts_furniture_data/simtest/l0_gate/rec/* --gt ../sim/worlds/furniture_cam_test_0.json --profile sim
  ~/lerobot-venv/bin/python eval_fusion_frames.py ~/ts_furniture_data/real/20261123/150454 --labels <라벨 폴더> --profile real
"""
import argparse
import collections
import glob
import json
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, '..', '..', '..', 'scripts')))
import furniture_cam as fc      # noqa: E402
import furniture_depth as fd    # noqa: E402
import geom_detect as gd        # noqa: E402

NAMES = ['holder', 'table', 'distractor']


def cam_T(profile):
    if profile == 'sim':
        return fd.DEFAULT_T_BASE_CAM, fd.DEFAULT_FLOOR_Z
    # 실물: demo_runner.yaml cam_xyz [0.230, 0.020, 0.060] (LIMO tf 11/18), 표준 optical 방향, 바닥 base z -0.105 (floor_z)
    T = fd.DEFAULT_T_BASE_CAM.copy()
    T[:3, 3] = [0.230, 0.020, 0.060]
    return T, -0.105


def lidar_spec():
    sp = {k: dict(v) for k, v in gd.DEFAULT_SPEC.items()}
    sp['holder'].update(legs=[0.497, 0.312], legs_tol=0.07)
    sp['table'].update(legs=[0.547, 0.522], legs_tol=0.07)
    return sp


def load_frame(js):
    m = json.load(open(js))
    stem = js[:-5]
    img = stem + '.jpg' if os.path.exists(stem + '.jpg') else stem + '.png'
    bgr = cv2.imread(img)
    dep = cv2.imread(stem + '_depth.png', cv2.IMREAD_UNCHANGED)
    return m, bgr, dep, img


def inside(o, p, margin):
    c, s = math.cos(o['yaw']), math.sin(o['yaw'])
    dx, dy = p[0] - o['x'], p[1] - o['y']
    return abs(c * dx + s * dy) <= o['L'] / 2 + margin and abs(-s * dx + c * dy) <= o['W'] / 2 + margin


def to_world(pose, p):
    x, y, th = pose
    return [x + math.cos(th) * p[0] - math.sin(th) * p[1], y + math.sin(th) * p[0] + math.cos(th) * p[1]]


def match_gt(d, pose, gt):
    pts = [d['center']] if d.get('center') else []
    pts += [f['p0'] for f in d.get('faces', [])] + [f['p1'] for f in d.get('faces', [])]
    pts = [to_world(pose, p) for p in pts]
    best, bn = None, 0
    for o in gt:
        n = sum(inside(o, p, 0.1) for p in pts)
        if n > bn:
            best, bn = o, n
    return best


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    i = ix * iy
    return i / max(1e-6, (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i)


def read_labels(path, w, h):
    out = []
    if not os.path.exists(path):
        return None
    for ln in open(path):
        p = ln.split()
        if len(p) < 5:
            continue
        c, cx, cy, bw, bh = int(p[0]), *map(float, p[1:5])
        out.append(dict(name=f'{NAMES[c]}#{len(out)}', cls=NAMES[c], box=[(cx - bw / 2) * w, (cy - bh / 2) * h, (cx + bw / 2) * w, (cy + bh / 2) * h]))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dirs', nargs='+')
    ap.add_argument('--gt', default=None)
    ap.add_argument('--labels', default=None)
    ap.add_argument('--profile', choices=('sim', 'real'), default='sim')
    ap.add_argument('--model', default=fc.DEFAULT_MODEL)
    ap.add_argument('--no-lidar', action='store_true')
    ap.add_argument('--out', default=None, help='검출 jsonl 저장')
    a = ap.parse_args()
    T, floor_z = cam_T(a.profile)
    yolo = fc.Yolo(os.path.expanduser(a.model))
    print(f'yolo={yolo.backend} profile={a.profile} lidar={not a.no_lidar}', file=sys.stderr)
    gt = json.load(open(a.gt)) if a.gt else None
    spec = lidar_spec()
    # 결과[모드][물체 이름] = Counter(클래스)
    res = {m: collections.defaultdict(collections.Counter) for m in ('before', 'after')}
    cls_of = {}
    fp = {m: 0 for m in res}
    reasons = collections.Counter()
    deciders = collections.Counter()
    n = 0
    fout = open(a.out, 'w') if a.out else None
    files = sorted(f for d in a.dirs for f in glob.glob(os.path.join(os.path.expanduser(d), 'f_*.json')))
    for js in files:
        m, bgr, dep, img = load_frame(js)
        if bgr is None or dep is None:
            continue
        K = tuple(m['info']['k'][i] for i in (0, 4, 2, 5)) if m.get('info') else fd.DEFAULT_K
        geom = fd.analyze(dep, K=K, rgb=bgr, T_base_cam=T, floor_z=floor_z)
        ydets = yolo(bgr)
        lid = None
        if m.get('scan') and not a.no_lidar:
            s = m['scan']
            r = np.array(s['ranges'], float)
            r[r < 0] = np.inf
            lid = gd.detect(s['angle_min'], s['angle_increment'], r, 0.103, spec)
        outs = {'before': fc.fuse(geom, ydets, K, T, gate=False), 'after': fc.fuse(geom, ydets, K, T, lidar=lid, gate=True)}
        n += 1
        pose = (m['odom']['x'], m['odom']['y'], m['odom']['yaw']) if m.get('odom') else None
        labels = read_labels(os.path.join(a.labels, os.path.basename(js)[:-5] + '.txt'), bgr.shape[1], bgr.shape[0]) if a.labels else None
        for mode, dets in outs.items():
            for d in dets:
                obj = None
                if gt is not None and pose is not None:
                    o = match_gt(d, pose, gt)
                    obj = (o['name'], o['cls']) if o else None
                elif labels is not None:
                    box = d['yolo']['bbox'] if d['yolo'] else d['geom']['pix']
                    best = max(labels, key=lambda L: iou(box, L['box']), default=None)
                    obj = (best['cls'], best['cls']) if best and iou(box, best['box']) >= 0.3 else None
                if obj is None:
                    if d['cls'] in ('holder', 'table'):
                        fp[mode] += 1
                    continue
                cls_of[obj[0]] = obj[1]
                res[mode][obj[0]][d['cls']] += 1
                if mode == 'after' and d.get('agree') is False:
                    for r_ in d['reason'][:1]:
                        reasons[(obj[0], r_.split(':')[0] if ':' in r_ else r_)] += 1
                if mode == 'after' and d['cls'] in ('holder', 'table'):
                    deciders[(obj[0], '+'.join(d.get('decided_by', [])))] += 1
        if fout:
            fout.write(json.dumps(dict(frame=os.path.basename(js), after=outs['after']), default=float) + '\n')
    print(f'frames {n}')
    for name in sorted(cls_of):
        print(f"{name:10s} ({cls_of[name]:10s})  before {dict(res['before'][name])}")
        print(f"{'':10s}  {'':12s} after  {dict(res['after'][name])}")
    print(f"holder/table claims on no object: before {fp['before']}, after {fp['after']}")
    print('after: not-agree reasons (object, first reason source):', dict(reasons))
    print('after: who decided accepted holder/table:', dict(deciders))


if __name__ == '__main__':
    main()
