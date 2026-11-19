"""OBB 예비 시험 평가 (test 중 자동 성공 초안 사진). 한계: 초안(MobileSAM+minAreaRect)이 정답이 아니라 '초안과의 일치'만 잰다.
사용: python obb_trial_eval.py <obj> <weights.pt> <ds_dir> <drafts.json> <imgsz>
측정 항목: 검출률, 각도 오차(초안 대비, 180° 주기), spoon_head 머리 방향 일치율,
선 맞추기(box_line: 원래 상자 안 Canny 점 주성분, wrist_vision_node.py 와 같은 방식) 각도와 OBB 각도의 차이.
"""
import sys, os, json, glob
sys.path.insert(0, os.path.expanduser('~/label_review_1119/pylib'))
import numpy as np, cv2
from ultralytics import YOLO

def box_line(img, box):  # wrist_vision_node.py 의 box_line 과 동일(rclpy 의존 때문에 복사)
    x1, y1, x2, y2 = [int(round(v)) for v in box[:4]]
    x1, y1 = max(0, x1), max(0, y1)
    roi = img[y1:y2, x1:x2]
    if roi.size == 0: return None
    g = cv2.GaussianBlur(cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    ys, xs = np.nonzero(cv2.Canny(g, 40, 120))
    if len(xs) < 30: return None
    P = np.c_[xs, ys].astype(float); mu = P.mean(0)
    _, _, vt = np.linalg.svd(P - mu, full_matrices=False)
    d = vt[0] if vt[0][1] < 0 else -vt[0]
    return float(np.degrees(np.arctan2(d[0], -d[1])))  # 세로 기준 도, 오른쪽 기울기 +

def axis_deg(p):  # 다각형 긴 변의 축 각도(세로 기준, 오른쪽 +), 180° 주기
    p = np.array(p).reshape(4, 2)
    e1, e2 = p[1] - p[0], p[2] - p[1]
    e = e1 if np.linalg.norm(e1) >= np.linalg.norm(e2) else e2
    return float(np.degrees(np.arctan2(e[0], -e[1]))) % 180

def dd(a, b):
    d = abs(a - b) % 180
    return min(d, 180 - d)

def poly_iou(a, b):
    a = np.array(a, np.float32); b = np.array(b, np.float32)
    return cv2.intersectConvexConvex(a, b)[0] / max(1e-9, cv2.contourArea(a) + cv2.contourArea(b) - cv2.intersectConvexConvex(a, b)[0])

def main(obj, w, ds, drafts, imgsz):
    d = json.load(open(drafts)); m = YOLO(w); imgsz = int(imgsz)
    rows = []
    for lf in sorted(glob.glob(f'{ds}/{obj}/test/labels/*.txt')):
        stem = os.path.basename(lf)[:-4]; v = d[f'{obj}/test/{stem}']
        img = cv2.imread(f'{ds}/{obj}/test/images/{stem}.jpg')
        gt = [s for s in v['shapes'] if s['label'] != 'spoon_head']; gh = [s for s in v['shapes'] if s['label'] == 'spoon_head']
        r = m.predict(img, imgsz=imgsz, conf=0.25, verbose=False, device=0)[0]
        pb = r.obb
        for gi, g in enumerate(gt):
            row = dict(img=stem, det=False)
            ga = axis_deg(g['points'])
            lt0 = box_line(img, v['hbb'][gi])  # 검출 여부와 무관하게 선 맞추기 vs 초안
            if lt0 is not None: row['line_all'] = dd(lt0, ga)
            best = None
            if pb is not None and len(pb):
                for poly, c, k in zip(pb.xyxyxyxy.cpu().numpy(), pb.conf.cpu().numpy(), pb.cls.cpu().numpy()):
                    if int(k) == 0:
                        i = poly_iou(poly, g['points'])
                        if i >= 0.3 and (best is None or c > best[1]): best = (poly, c, i)
            if best is not None:
                row.update(det=True, iou=float(best[2]), err=dd(axis_deg(best[0]), ga))
                lt = box_line(img, v['hbb'][gi])
                if lt is not None:
                    row['line_vs_draft'] = dd(lt, ga); row['line_vs_obb'] = dd(lt, axis_deg(best[0]))
                if obj == 'spoon' and gh:
                    gc = np.array(g['points']).mean(0); gv = np.array(gh[0]['points']).mean(0) - gc
                    hs = [(poly, c) for poly, c, k in zip(pb.xyxyxyxy.cpu().numpy(), pb.conf.cpu().numpy(), pb.cls.cpu().numpy()) if int(k) == 1]
                    if hs:
                        hp = max(hs, key=lambda t: t[1])[0]
                        pv = np.array(hp).mean(0) - best[0].mean(0)
                        row['head_ok'] = bool(gv @ pv > 0)
                    else:
                        row['head_ok'] = None
            rows.append(row)
    n = len(rows); det = [x for x in rows if x['det']]
    def st(k):
        a = np.array([x[k] for x in det if k in x]); 
        return (len(a), float(np.median(a)), float(np.percentile(a, 90))) if len(a) else None
    la = np.array([x['line_all'] for x in rows if 'line_all' in x])
    out = dict(line_all=(len(la), float(np.median(la)), float(np.percentile(la, 90))) if len(la) else None, obj=obj, n_obj=n, n_img=len({x['img'] for x in rows}), det_rate=len(det) / n, angle_err=st('err'),
               line_vs_draft=st('line_vs_draft'), line_vs_obb=st('line_vs_obb'))
    if obj == 'spoon':
        h = [x for x in det if 'head_ok' in x]
        out['head_detected'] = sum(x['head_ok'] is not None for x in h); out['head_correct'] = sum(x['head_ok'] is True for x in h); out['head_total'] = len(h)
    print(json.dumps(out, ensure_ascii=False, indent=1))
    json.dump(rows, open(os.path.join(os.path.dirname(w), f'../eval_{obj}.json'), 'w'), ensure_ascii=False)

if __name__ == '__main__':
    main(*sys.argv[1:6])
