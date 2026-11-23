#!/usr/bin/env python3
"""라이다로 등록한 가구 상자를 몸통 사진에 투영해 YOLO 라벨을 자동으로 만든다 (손 라벨 대신). ROS 없음.

입력: capture_real.py 폴더 (사진 + 컬러에 맞춘 깊이 + 같은 순간 /scan + odom 자세).
방법 (실행기의 '크기로 찾기' 와 같은 라이다 판별 geom_detect 를 그대로 씀):
  1. 장마다 /scan -> geom_detect.detect. 종류가 확정된 특징(다리 4 개 직사각형 / 두 끝 잰 변 / 직각 모서리, 'strict')만 쓴다.
     애매(60 ≈ 61)·한 끝만 보인 것은 쓰지 않는다.
  2. 확정 특징의 가운데·방향을 odom 으로 옮겨 같은 종류끼리 모은다 (0.12 m, 방향 10° 안). min_hits 장 이상 모이고
     다리 직사각형 또는 직각 모서리로 한 번 이상 확정된 무리 = 등록 가구 (한 변만으로 모인 무리는 40x40 상자일 수 있어 버림).
     무리마다 '언제 봤나' 를 기억해서, 사진 시각이 그 무리를 본 시각 범위(+-gap 장) 안일 때만 쓴다
     -> 리드가 가구를 손으로 옮기면 옮긴 뒤는 새 무리가 되고, 옛 자리 상자를 새 사진에 그리지 않는다.
  3. 장마다 그 시각의 등록 가구 3D 상자 (판 크기 x 바닥~윗면 높이) 8 꼭짓점을 base_link -> 카메라로 투영 -> 감싸는 상자 = 라벨.
     화면 밖으로 많이 나가거나(보이는 몫 < 0.3), 3.5 m 넘거나, 더 가까운 가구에 70 % 넘게 가려지면 뺀다.
  4. 검사 표시(review): 깊이 기하가 그 상자 안에서 잰 변이 그 종류와 안 맞음 / 깊이가 상자보다 훨씬 가까움(사람·다른 물체가 가림).
결과: <폴더>/autolabel/labels/f_*.txt (YOLO: 0 holder, 1 table), preview/*.jpg, autolabel.json (등록 가구·장별 표시).
  review 표시 장은 label_tool.py 로 사람이 확인하고, 나머지는 그대로 학습에 쓴다.
  distractor(헷갈리는 물건)는 라이다로 이름을 못 붙인다 -> 자동 라벨에 없음 (시뮬 데이터 + 손 라벨 소수로).

  python3 autolabel.py ~/ts_furniture_data/real/20261123/150454 --profile real
  python3 autolabel.py <sim rec 폴더> --profile sim --gt sim/worlds/furniture_cam_test_0.json   # 정답 상자와 IoU 비교 (검증)
"""
import argparse
import glob
import json
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, '..', '..', 'scripts')))
import furniture_depth as fd    # noqa: E402
import geom_detect as gd        # noqa: E402

CLS_ID = {'holder': 0, 'table': 1}
SIZE = {'holder': (0.60, 0.40), 'table': (0.65, 0.61)}
TOP = {'holder': 0.167, 'table': 0.162}
SYM = {'holder': math.pi, 'table': math.pi / 2}


def profile_T(profile):
    T = fd.DEFAULT_T_BASE_CAM.copy()
    if profile == 'sim':
        return T, fd.DEFAULT_FLOOR_Z
    T[:3, 3] = [0.230, 0.020, 0.060]       # demo_runner.yaml cam_xyz (LIMO tf 11/18), 표준 optical
    return T, -0.105                       # demo_runner.yaml floor_z (base_link 기준 바닥)


def lidar_spec():
    sp = {k: dict(v) for k, v in gd.DEFAULT_SPEC.items()}
    sp['holder'].update(legs=[0.497, 0.312], legs_tol=0.07)      # demo_runner.yaml geom 대략값
    sp['table'].update(legs=[0.547, 0.522], legs_tol=0.07)
    return sp


def compose(pose, p):
    x, y, th = pose
    return np.array([x + math.cos(th) * p[0] - math.sin(th) * p[1], y + math.sin(th) * p[0] + math.cos(th) * p[1]])


def inv_compose(pose, p):
    x, y, th = pose
    dx, dy = p[0] - x, p[1] - y
    return np.array([math.cos(th) * dx + math.sin(th) * dy, -math.sin(th) * dx + math.cos(th) * dy])


def ang_d(a, b, sym):
    return abs((a - b + sym / 2) % sym - sym / 2)


def decisive(det):
    """종류가 확정된 라이다 특징 -> [(kind, center(base), yaw, how)]."""
    out = []
    for f in det['feats']:
        if f['kind'] not in CLS_ID or f['how'] not in ('legs', 'side', 'corner'):
            continue
        ok = [c for c in f.get('ok', []) if c['kind'] == f['kind'] and c.get('strict', True) and not c.get('merged')]
        if not ok:
            continue
        c = ok[0]
        out.append((f['kind'], np.asarray(c['center'], float), float(c['yaw']), f['how']))
    return out


def cluster(hits, match_m=0.12, match_deg=10.0, min_hits=3):
    """hits = [(frame_i, kind, center_odom, yaw_odom, how)] -> 무리 목록."""
    groups = []
    for h in hits:
        i, kind, c, y, how = h
        best = None
        for g in groups:
            if g['kind'] != kind:
                continue
            if np.linalg.norm(np.median(g['c'], 0) - c) < match_m and ang_d(g['y'][0], y, SYM[kind]) < math.radians(match_deg):
                best = g
                break
        if best is None:
            groups.append(dict(kind=kind, c=[c], y=[y], frames=[i], how=[how]))
        else:
            best['c'].append(c)
            best['y'].append(y)
            best['frames'].append(i)
            best['how'].append(how)
    out = []
    for g in groups:
        if len(set(g['frames'])) < min_hits:
            continue
        if not set(g['how']) & {'legs', 'corner'}:
            # 한 변만으로 확정한 무리는 버린다: 두 끝 잰 40 cm 변 하나는 40x40 상자(다리 없음)에도 맞음 (시뮬 l0 look2 가 식기함으로 7 장 틀림)
            continue
        sym = SYM[g['kind']]
        y0 = g['y'][0]
        ys = [y0 + ((y - y0 + sym / 2) % sym - sym / 2) for y in g['y']]
        out.append(dict(kind=g['kind'], center=np.median(g['c'], 0).round(4).tolist(), yaw=round(float(np.median(ys)), 4),
                        n=len(set(g['frames'])), first=min(g['frames']), last=max(g['frames']), frames=sorted(set(g['frames'])),
                        how=sorted(set(g['how']))))
    # 같은 자리에 두 종류 무리가 겹치면 (0.4 m 안, 같은 시간대) 표가 많은 쪽만
    out.sort(key=lambda o: -o['n'])
    keep = []
    for o in out:
        if any(np.linalg.norm(np.array(o['center']) - np.array(k['center'])) < 0.4 and o['first'] <= k['last'] and k['first'] <= o['last']
               for k in keep):
            continue
        keep.append(o)
    return keep


def box_corners(obj):
    L, Wd = SIZE[obj['kind']]
    u = np.array([math.cos(obj['yaw']), math.sin(obj['yaw'])])
    v = np.array([-u[1], u[0]])
    c = np.array(obj['center'])
    return [c + sx * L / 2 * u + sy * Wd / 2 * v for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))]


def project_obj(obj, pose, T, K, floor_z, w, h):
    """등록 가구(odom) -> 사진 상자 (잘린 상자, 보이는 몫, 거리) 또는 None."""
    pts = []
    for p in box_corners(obj):
        b = inv_compose(pose, p)
        for zz in (0.0, TOP[obj['kind']]):
            pts.append([b[0], b[1], floor_z + zz])
    pts = np.array(pts)
    Tinv = np.linalg.inv(T)
    pc = pts @ Tinv[:3, :3].T + Tinv[:3, 3]
    if (pc[:, 2] < 0.15).any():
        return None
    fx, fy, cx, cy = K
    u = fx * pc[:, 0] / pc[:, 2] + cx
    v = fy * pc[:, 1] / pc[:, 2] + cy
    full = [u.min(), v.min(), u.max(), v.max()]
    clip = [max(0, full[0]), max(0, full[1]), min(w - 1, full[2]), min(h - 1, full[3])]
    if clip[2] <= clip[0] or clip[3] <= clip[1]:
        return None
    area = (full[2] - full[0]) * (full[3] - full[1])
    vis = (clip[2] - clip[0]) * (clip[3] - clip[1]) / max(1.0, area)
    rng = float(np.linalg.norm(inv_compose(pose, obj['center'])))
    return dict(box=[float(x) for x in clip], vis=float(vis), range=rng, zmin=float(pc[:, 2].min()))


def depth_check(dep, box, zmin, zmax):
    """상자 안 깊이: 상자보다 0.25 m 넘게 가까운 점이 유효 깊이의 40 % 넘으면 가림 의심."""
    x0, y0, x1, y1 = (int(round(t)) for t in box)
    d = dep[y0:y1, x0:x1].astype(np.float32) / 1000.0
    d = d[d > 0]
    if len(d) < 50:
        return None
    return float((d < zmin - 0.25).mean())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dir')
    ap.add_argument('--profile', choices=('sim', 'real'), default='real')
    ap.add_argument('--min-hits', type=int, default=3)
    ap.add_argument('--gap', type=int, default=10, help='무리를 본 첫·마지막 장에서 이만큼 장 밖까지 그 무리를 씀')
    ap.add_argument('--min-vis', type=float, default=0.3)
    ap.add_argument('--max-range', type=float, default=3.5)
    ap.add_argument('--gt', default=None, help='(시뮬 검증) 월드 json: 정답 상자도 투영해 IoU 비교')
    ap.add_argument('--preview-every', type=int, default=5)
    ap.add_argument('--empty-as-negative', action='store_true',
                    help='상자 없는 장도 빈 라벨(배경)로 씀. 가구가 화면에 없게 찍은 세션에만 (기본: 상자 없는 장은 unlabeled.txt 로만)')
    ap.add_argument('--export', default=None,
                    help='라벨 있는 장을 build_dataset.py 형식(<export>/images, <export>/labels, 심볼릭 링크)으로. 예 ~/ts_furniture_data/real/train/0123a')
    ap.add_argument('--yolo', default=None, help='(선택) 이 모델이 holder/table 이라고 한 곳에 자동 라벨이 없으면 review 표시 (~/lerobot-venv 파이썬)')
    a = ap.parse_args()
    T, floor_z = profile_T(a.profile)
    spec = lidar_spec()
    files = sorted(glob.glob(os.path.join(os.path.expanduser(a.dir), 'f_*.json')))
    metas = [json.load(open(f)) for f in files]
    hits = []
    for i, m in enumerate(metas):
        if not m.get('scan') or not m.get('odom'):
            continue
        s = m['scan']
        r = np.array(s['ranges'], float)
        r[r < 0] = np.inf
        det = gd.detect(s['angle_min'], s['angle_increment'], r, 0.103, spec)
        pose = (m['odom']['x'], m['odom']['y'], m['odom']['yaw'])
        for kind, c, y, how in decisive(det):
            hits.append((i, kind, compose(pose, c), y + pose[2], how))
    objs = cluster(hits, min_hits=a.min_hits)
    objs = drop_solid(objs, files, metas, T, floor_z, a)
    out = os.path.join(os.path.expanduser(a.dir), 'autolabel')
    os.makedirs(os.path.join(out, 'labels'), exist_ok=True)
    os.makedirs(os.path.join(out, 'preview'), exist_ok=True)
    gt = json.load(open(a.gt)) if a.gt else None
    summary = dict(objects=objs, n_hits=len(hits), frames={})
    n_lab = n_box = n_rev = 0
    ious = []
    unl = []
    yolo = None
    if a.yolo:
        import furniture_cam as fc
        yolo = fc.Yolo(os.path.expanduser(a.yolo), conf=0.5)
    for i, (f, m) in enumerate(zip(files, metas)):
        stem = f[:-5]
        img = stem + '.jpg' if os.path.exists(stem + '.jpg') else stem + '.png'
        w, h = m['size']
        K = tuple(m['info']['k'][j] for j in (0, 4, 2, 5)) if m.get('info') else fd.DEFAULT_K
        if not m.get('odom'):
            continue
        pose = (m['odom']['x'], m['odom']['y'], m['odom']['yaw'])
        # 이 시각에 쓸 무리: 본 시각 범위 +-gap 안. 같은 종류 여럿이면 가장 가까운 시각에 본 것 (옮긴 가구)
        act = [o for o in objs if o['first'] - a.gap <= i <= o['last'] + a.gap]
        boxes = []
        for o in act:
            same = [q for q in act if q['kind'] == o['kind'] and q is not o
                    and np.linalg.norm(np.array(q['center']) - np.array(o['center'])) > 0.3]
            dt = min(abs(i - k) for k in o['frames'])
            if any(min(abs(i - k) for k in q['frames']) < dt and _moved(o, q) for q in same):
                continue
            pr = project_obj(o, pose, T, K, floor_z, w, h)
            if pr is None or pr['vis'] < a.min_vis or pr['range'] > a.max_range or pr['box'][3] - pr['box'][1] < 10:
                continue
            boxes.append(dict(kind=o['kind'], **pr))
        # 가림: 더 가까운 상자에 70 % 넘게 덮이면 뺀다
        boxes.sort(key=lambda b: b['range'])
        keep = []
        for b in boxes:
            ar = (b['box'][2] - b['box'][0]) * (b['box'][3] - b['box'][1])
            if any(_inter(b['box'], k['box']) > 0.7 * ar for k in keep):
                continue
            keep.append(b)
        dep = cv2.imread(stem + '_depth.png', cv2.IMREAD_UNCHANGED)
        flags = []
        for b in keep:
            occ = depth_check(dep, b['box'], b['zmin'], None) if dep is not None else None
            b['occ'] = occ
            if occ is not None and occ > 0.4:
                flags.append(f"{b['kind']} 상자 안 깊이 {occ * 100:.0f} % 가 상자보다 가까움 (가림?)")
        if yolo is not None:
            for y in yolo(cv2.imread(img)):
                if y['cls'] in CLS_ID and not any(_iou(y['bbox'], b['box']) > 0.3 for b in keep):
                    flags.append(f"YOLO {y['cls']} {y['score']:.2f} 자리에 자동 라벨 없음")
        rec = dict(boxes=[dict(kind=b['kind'], box=[round(x, 1) for x in b['box']], range=round(b['range'], 2), vis=round(b['vis'], 2)) for b in keep],
                   review=flags)
        if gt is not None:
            gtb = []
            for o in gt:
                if o['cls'] not in CLS_ID:
                    continue
                pr = project_obj(dict(kind=o['cls'], center=[o['x'], o['y']], yaw=o['yaw']), pose, T, K, floor_z, w, h)
                if pr and pr['vis'] >= a.min_vis and pr['range'] <= a.max_range and pr['box'][3] - pr['box'][1] >= 10:
                    gtb.append((o['cls'], pr['box']))
            for kind, gb in gtb:
                cand = [_iou(gb, b['box']) for b in keep if b['kind'] == kind]
                ious.append(max(cand) if cand else 0.0)
            rec['gt_missed'] = sum(1 for kind, gb in gtb if not any(b['kind'] == kind and _iou(gb, b['box']) > 0.5 for b in keep))
            rec['wrong'] = sum(1 for b in keep if not any(b['kind'] == k and _iou(gb, b['box']) > 0.5 for k, gb in gtb))
        lab = os.path.join(out, 'labels', os.path.basename(stem) + '.txt')
        if not keep and not a.empty_as_negative:
            unl.append(os.path.basename(stem))
            if os.path.exists(lab):
                os.remove(lab)
            summary['frames'][os.path.basename(stem)] = dict(rec, unlabeled=True)
            continue
        with open(lab, 'w') as fo:
            for b in keep:
                x0, y0, x1, y1 = b['box']
                fo.write(f"{CLS_ID[b['kind']]} {(x0 + x1) / 2 / w:.6f} {(y0 + y1) / 2 / h:.6f} {(x1 - x0) / w:.6f} {(y1 - y0) / h:.6f}\n")
        n_lab += 1
        n_box += len(keep)
        n_rev += bool(flags)
        summary['frames'][os.path.basename(stem)] = rec
        if a.preview_every and (i % a.preview_every == 0 or flags):
            vis = cv2.imread(img)
            for b in keep:
                col = (0, 0, 255) if b['kind'] == 'holder' else (0, 200, 0)
                x0, y0, x1, y1 = (int(t) for t in b['box'])
                cv2.rectangle(vis, (x0, y0), (x1, y1), col, 2)
                cv2.putText(vis, f"{b['kind']} {b['range']:.1f}m", (x0, max(12, y0 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)
            for k, t in enumerate(flags):
                cv2.putText(vis, 'REVIEW', (5, 20 + 18 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2)
            cv2.imwrite(os.path.join(out, 'preview', os.path.basename(stem) + '.jpg'), vis)
    if a.export:
        ex = os.path.expanduser(a.export)
        for sub in ('images', 'labels'):
            os.makedirs(os.path.join(ex, sub), exist_ok=True)
        ne = 0
        for lab in sorted(glob.glob(os.path.join(out, 'labels', 'f_*.txt'))):
            b = os.path.basename(lab)[:-4]
            if summary['frames'].get(b, {}).get('review'):
                continue                      # 검사 필요 장은 label_tool.py 로 확인한 뒤 다시 export
            src = os.path.join(os.path.expanduser(a.dir), b + '.jpg')
            if not os.path.exists(src):
                src = src[:-4] + '.png'
            for s_, d_ in ((src, os.path.join(ex, 'images', os.path.basename(src))), (lab, os.path.join(ex, 'labels', b + '.txt'))):
                if os.path.lexists(d_):
                    os.remove(d_)
                os.symlink(os.path.abspath(s_), d_)
            ne += 1
        print(f'export: {ne} 장 -> {ex}')
    open(os.path.join(out, 'unlabeled.txt'), 'w').write(''.join(x + '\n' for x in unl))
    json.dump(summary, open(os.path.join(out, 'autolabel.json'), 'w'), ensure_ascii=False, indent=1, default=float)
    print(f'장 {len(files)}, 라이다 확정 특징 {len(hits)}, 등록 가구 {len(objs)}:')
    for o in objs:
        print(f"  {o['kind']:6s} 가운데 odom ({o['center'][0]:.2f}, {o['center'][1]:.2f}) 방향 {math.degrees(o['yaw']):+.0f}°  {o['n']} 장 ({'/'.join(o['how'])}), 장 {o['first']}~{o['last']}")
    print(f'라벨 파일 {n_lab}, 상자 {n_box}, 검사 필요 {n_rev} 장, 상자 없어 라벨 안 쓴 장 {len(unl)} -> {out}')
    if gt is not None:
        fr = summary['frames'].values()
        print(f"정답 비교: 정답 상자 {len(ious)}, IoU>0.5 {sum(x > 0.5 for x in ious)} ({100 * np.mean([x > 0.5 for x in ious]) if ious else 0:.0f} %), "
              f"IoU 중앙 {np.median(ious) if ious else 0:.2f}, 틀린 상자 {sum(r['wrong'] for r in fr)}, 놓침 {sum(r['gt_missed'] for r in fr)}")


def drop_solid(objs, files, metas, T, floor_z, a, step=3):
    """라이다 무리 중 '막힌 상자' 를 뺀다. 라이다(0.111 m)는 판 옆면에 걸려 65x61 상자와 식탁을 못 가른다 (11/23 15:07 실물 오등록).
    몇 장마다 깊이 기하(furniture_depth)로 그 무리 상자 자리를 보고: 밑이 바닥까지 막히고 다리가 없으면 'solid', 다리가 보이면 'open' 표.
    solid 표가 open 표보다 많으면 버린다 (표가 없으면 그대로 두고 review 로 남음)."""
    votes = {id(o): [0, 0] for o in objs}
    for i in range(0, len(files), step):
        m = metas[i]
        if not m.get('odom'):
            continue
        act = [o for o in objs if o['first'] - a.gap <= i <= o['last'] + a.gap]
        if not act:
            continue
        pose = (m['odom']['x'], m['odom']['y'], m['odom']['yaw'])
        K = tuple(m['info']['k'][j] for j in (0, 4, 2, 5)) if m.get('info') else fd.DEFAULT_K
        w, h = m['size']
        prs = [(o, project_obj(o, pose, T, K, floor_z, w, h)) for o in act]
        prs = [(o, p) for o, p in prs if p and p['vis'] >= a.min_vis and p['range'] <= 2.8]
        if not prs:
            continue
        stem = files[i][:-5]
        dep = cv2.imread(stem + '_depth.png', cv2.IMREAD_UNCHANGED)
        bgr = cv2.imread(stem + '.jpg' if os.path.exists(stem + '.jpg') else stem + '.png')
        if dep is None:
            continue
        geom = fd.analyze(dep, K=K, rgb=bgr, T_base_cam=T, floor_z=floor_z)
        for o, p in prs:
            for g in geom['objects']:
                if g['n_pts'] < 40 or _inter(g['pix'], p['box']) < 0.5 * max(1, (g['pix'][2] - g['pix'][0]) * (g['pix'][3] - g['pix'][1])):
                    continue
                if g['solid_low'] and not g['legs']:
                    votes[id(o)][0] += 1
                elif g['legs']:
                    votes[id(o)][1] += 1
    keep = []
    for o in objs:
        s, op = votes[id(o)]
        o['depth_votes'] = dict(solid=s, open=op)
        if s > op:
            print(f"  [뺌] {o['kind']} 무리 ({o['center'][0]:.2f}, {o['center'][1]:.2f}): 깊이로 밑이 막힘 {s} 표 > 다리 보임 {op} 표 -> 상자")
            continue
        keep.append(o)
    return keep


def _moved(o, q):
    return o['kind'] == q['kind']


def _inter(a, b):
    return max(0, min(a[2], b[2]) - max(a[0], b[0])) * max(0, min(a[3], b[3]) - max(a[1], b[1]))


def _iou(a, b):
    i = _inter(a, b)
    return i / max(1e-6, (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i)


if __name__ == '__main__':
    main()
