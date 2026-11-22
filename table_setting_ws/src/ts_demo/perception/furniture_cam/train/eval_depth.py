#!/usr/bin/env python3
"""깊이 기하(scripts/furniture_depth.py)를 Webots 자동 촬영 데이터(정답 자세가 있는 gt/*.json)로 평가한다.

카메라 자세는 '기울기 0, 높이 0.175' 라고만 알려 주고 (실물 TF 와 같은 조건), 실제 촬영은 높이 0.165~0.195, 아래로 -2~4° 로
흔들었으므로 바닥 평면 다시 맞추기가 그 차이를 메워야 한다.
--real-noise: 실물 DaBai 깊이처럼 망가뜨림 (구멍 덩어리, 먼 바닥 사라짐, 검은 면 일부 빠짐, 거리² 잡음).

사용: python3 eval_depth.py ~/ts_furniture_data/capture/s4 [--n 300] [--real-noise] [--show 0]
"""
import argparse
import glob
import json
import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'scripts'))
import furniture_depth as fd  # noqa: E402

NOMINAL_H = 0.175


def degrade(depth_mm, rgb, rs):
    d = depth_mm.astype(np.float32) / 1000.0
    h, w = d.shape
    # 거리² 잡음 + 덩어리 지게 (실물 깊이는 부드럽고 뭉개짐)
    d = d + rs.normal(0, 1, d.shape).astype(np.float32) * 0.0025 * d ** 2
    d = cv2.medianBlur(d, 5)
    # 구멍 덩어리
    holes = (cv2.resize(rs.random((h // 16, w // 16)).astype(np.float32), (w, h)) < rs.uniform(0.15, 0.35))
    d[holes] = 0
    # 바닥을 비스듬히 보는 먼 곳 (화면 아래쪽 줄 중 지평선 가까운 줄) 사라짐: 아래로 볼수록 남음
    rows = np.arange(h)[:, None]
    far_floor = (rows > 225) & (rows < 225 + rs.uniform(30, 70)) & (d > 1.2)
    d[far_floor] = 0
    # 깊이 경계(앞 물체 끝) 둘레 몇 픽셀이 빠짐 (실물 한 장에서 검은 판 양 끝 7~23 px 빠짐)
    z = d.copy()
    z[z == 0] = 9.0
    edge = (np.abs(cv2.Sobel(z, cv2.CV_32F, 1, 0, ksize=3)) > 0.8)
    k = int(rs.integers(3, 20))
    edge = cv2.dilate(edge.astype(np.uint8), np.ones((3, k), np.uint8)) > 0
    d[edge] = 0
    # 아주 어두운 면은 일부 빠짐
    gray = cv2.cvtColor(rgb, cv2.COLOR_BGR2GRAY)
    dark = (gray < 35) & (rs.random(d.shape) < 0.3)
    d[dark] = 0
    return np.round(np.clip(d, 0, 3.0) * 1000).astype(np.uint16)


def nominal_T():
    T = fd.DEFAULT_T_BASE_CAM.copy()
    T[:3, 3] = [0.0, 0.0, NOMINAL_H]
    return T


def gt_in_base(gt):
    cam = gt['camera']
    c, s = math.cos(cam['yaw']), math.sin(cam['yaw'])
    out = []
    for o in gt['objects']:
        dx, dy = o['x'] - cam['x'], o['y'] - cam['y']
        out.append(dict(o, bx=c * dx + s * dy, by=-s * dx + c * dy, byaw=o['yaw'] - cam['yaw']))
    return out


def inside(o, p, margin):
    c, s = math.cos(o['byaw']), math.sin(o['byaw'])
    dx, dy = p[0] - o['bx'], p[1] - o['by']
    u, v = c * dx + s * dy, -s * dx + c * dy
    return abs(u) <= o['L'] / 2 + margin and abs(v) <= o['W'] / 2 + margin


def match(det, objs):
    pts = [p for f in det['faces'] for p in (f['p0'], f['p1'], [(f['p0'][0] + f['p1'][0]) / 2, (f['p0'][1] + f['p1'][1]) / 2])]
    pts = pts or [det['center']]
    best, bn = None, 0
    for o in objs:
        n = sum(inside(o, p, 0.08) for p in pts)
        if n > bn:
            best, bn = o, n
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('--n', type=int, default=400)
    ap.add_argument('--real-noise', action='store_true')
    ap.add_argument('--show', type=int, default=0)
    ap.add_argument('--no-rgb', action='store_true', help='컬러로 끝 늘리기 끔')
    a = ap.parse_args()
    rs = np.random.default_rng(7)
    files = sorted(glob.glob(os.path.join(os.path.expanduser(a.run), 'gt', '*.json')))[:a.n]
    T = nominal_T()
    st = dict(vis=0, found=0, cls_ok=0, cls_dec=0, cls_dec_ok=0, fp_furn=0, dets=0, side_err=[], bounded=0, bounded_ok=0,
              center_err=[], top_err=[], legs=[], items=[0, 0])
    per = {'holder': [0, 0, 0], 'table': [0, 0, 0]}  # 보임, 찾음, 맞게 분류
    shown = 0
    for f in files:
        gt = json.load(open(f))
        name = os.path.basename(f)[:-5]
        dep = cv2.imread(f.replace('/gt/', '/depth/').replace('.json', '.png'), cv2.IMREAD_UNCHANGED)
        rgb = cv2.imread(f.replace('/gt/', '/images/').replace('.json', '.jpg'))
        if a.real_noise:
            dep = degrade(dep, rgb, rs)
        res = fd.analyze(dep, rgb=None if a.no_rgb else rgb, T_base_cam=T, floor_z=0.0)
        objs = gt_in_base(gt)
        labs = {l['id']: l for l in gt['labels']}
        matched = set()
        for det in res['objects']:
            st['dets'] += 1
            o = match(det, objs)
            p = det['probs']
            dec = max(p.get('holder', 0), p.get('table', 0)) >= 0.7
            if o is None or o['cls'] not in ('holder', 'table'):
                if dec:
                    st['fp_furn'] += 1
                continue
            matched.add(o['id'])
            if det['cls'] == o['cls']:
                st['cls_ok'] += 1
            if dec:
                st['cls_dec'] += 1
                st['cls_dec_ok'] += det['cls'] == o['cls']
            for sd in det['sides']:
                if sd['length'] is not None and all(e == 'bounded' for e in sd['ends']):
                    st['bounded'] += 1
                    err = min(abs(sd['length'] - o['L']), abs(sd['length'] - o['W']))
                    st['side_err'].append(err)
                    st['bounded_ok'] += err < 0.04
            if det['center_known'] or dec:
                st['center_err'].append(math.hypot(det['center'][0] - o['bx'], det['center'][1] - o['by']))
            st['top_err'].append(det['top_h'] - o['top'])
            if o.get('n_items') is not None:
                st['items'][0] += 1
                st['items'][1] += (det['items_above'] >= 10) == (o['n_items'] > 0)
        for o in objs:
            if o['cls'] not in ('holder', 'table') or o['id'] not in labs:
                continue
            l = labs[o['id']]
            rng_ = math.hypot(o['bx'], o['by'])
            if l['pixels'] < 1500 or rng_ > 2.7 or l['truncated']:
                continue
            st['vis'] += 1
            per[o['cls']][0] += 1
            if o['id'] in matched:
                st['found'] += 1
                per[o['cls']][1] += 1
                d = [d for d in res['objects'] if match(d, objs) is o]
                per[o['cls']][2] += any(x['cls'] == o['cls'] for x in d)
        if shown < a.show:
            shown += 1
            vis = rgb.copy()
            for det in res['objects']:
                x0, y0, x1, y1 = det['pix']
                cv2.rectangle(vis, (x0, y0), (x1, y1), (0, 255, 255), 1)
                txt = f"{det['cls']} {max(det['probs'].values()):.2f} " + ' '.join(
                    'x' if s['length'] is None else f"{s['length']:.2f}{'' if all(e == 'bounded' for e in s['ends']) else '?'}" for s in det['sides'])
                cv2.putText(vis, txt, (x0, max(10, y0 - 3)), 0, 0.4, (0, 255, 255), 1)
            out = os.path.join(os.path.expanduser(a.run), 'depth_vis')
            os.makedirs(out, exist_ok=True)
            cv2.imwrite(os.path.join(out, name + '.jpg'), vis)
    se = np.array(st['side_err']) if st['side_err'] else np.array([np.nan])
    ce = np.array(st['center_err']) if st['center_err'] else np.array([np.nan])
    te = np.array(st['top_err']) if st['top_err'] else np.array([np.nan])
    print(f"images {len(files)}  real_noise={a.real_noise} rgb_extend={not a.no_rgb}")
    print(f"visible furniture (>=1500 px, <=2.7 m, not cut): {st['vis']}  found {st['found']} ({st['found'] / max(1, st['vis']):.1%})")
    for k, (v, fnd, ok) in per.items():
        print(f"  {k}: visible {v} found {fnd} ({fnd / max(1, v):.1%}) right class {ok} ({ok / max(1, v):.1%})")
    print(f"decided (p>=0.7) on furniture: {st['cls_dec']}  correct {st['cls_dec_ok']} ({st['cls_dec_ok'] / max(1, st['cls_dec']):.1%})")
    print(f"decided furniture on non-furniture (false positive): {st['fp_furn']} of {st['dets']} detections")
    print(f"bounded sides {st['bounded']}: within 4 cm {st['bounded_ok']} ({st['bounded_ok'] / max(1, st['bounded']):.1%}), "
          f"median err {np.nanmedian(se) * 100:.1f} cm, p90 {np.nanpercentile(se, 90) * 100:.1f} cm")
    print(f"center err (known or decided) n={len(st['center_err'])}: median {np.nanmedian(ce) * 100:.1f} cm, p90 {np.nanpercentile(ce, 90) * 100:.1f} cm")
    print(f"top height err median {np.nanmedian(te) * 100:+.1f} cm, p90 |err| {np.nanpercentile(np.abs(te), 90) * 100:.1f} cm")
    print(f"items-on-top agreement {st['items'][1]}/{st['items'][0]}")


if __name__ == '__main__':
    main()
