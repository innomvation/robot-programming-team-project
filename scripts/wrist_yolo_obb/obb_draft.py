"""숟가락·젓가락 OBB 라벨 초안 만들기 (2026-11-19).

기존 축 정렬 상자(HBB)를 MobileSAM 상자 프롬프트로 분할 → 마스크 → cv2.minAreaRect = OBB 초안.
숟가락은 마스크 폭을 긴 축을 따라 재서 넓은 쪽을 머리(spoon_head)로 본다.
분할 실패·이상 마스크는 원래 상자를 회전 0°로 두고 '확인필요' 플래그를 단다.
원본 사진·라벨은 읽기만 한다.

사용: python obb_draft.py <dataset_v2> <mobile_sam.pt> <out_dir>
출력: <out_dir>/drafts.json (사진별 도형), <out_dir>/labels_obb/<obj>/<split>/*.txt (YOLO OBB)
"""
import sys, os, json, math, glob
sys.path.insert(0, os.path.expanduser('~/label_review_1119/pylib'))
import numpy as np, cv2

OBJS = {
    'spoon': ['disposable_plastic_spoon', 'spoon_head'],
    'chopsticks': ['wrapped_wooden_chopsticks'],
}
SPLITS = ['test', 'val', 'train']

# 판정 기준
MIN_PX = 40            # 마스크 최소 픽셀 수
MIN_BOX_IOU = 0.6      # 마스크 외접 상자와 원래 상자의 IoU
MIN_ASPECT = 1.4       # OBB 긴 변 / 짧은 변
MIN_FILL = 0.35        # 마스크 면적 / OBB 면적
HEAD_RATIO = 1.25      # 넓은 끝 폭 / 좁은 끝 폭 (이보다 작으면 머리 판단 보류)


def rect_pts(cx, cy, u, v, s0, s1, t0, t1):
    c = np.array([cx, cy])
    return np.array([c + s0 * u + t0 * v, c + s1 * u + t0 * v, c + s1 * u + t1 * v, c + s0 * u + t1 * v])


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    i = ix * iy; u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i
    return i / u if u > 0 else 0


def clean_mask(m, box, W, H):
    x1, y1, x2, y2 = [int(round(v)) for v in box]
    pad = 3
    clip = np.zeros_like(m)
    clip[max(0, y1 - pad):min(H, y2 + pad), max(0, x1 - pad):min(W, x2 + pad)] = 1
    m = (m & clip).astype(np.uint8)
    n, lab, st, _ = cv2.connectedComponentsWithStats(m, 8)
    if n <= 1:
        return m
    areas = st[1:, cv2.CC_STAT_AREA]
    keep = [i + 1 for i, a in enumerate(areas) if a >= 0.15 * areas.max()]
    return np.isin(lab, keep).astype(np.uint8)


def analyse(m, box, is_spoon):
    """마스크 → (obb 꼭짓점, head 꼭짓점 또는 None, 문제 목록)"""
    ys, xs = np.nonzero(m)
    if len(xs) < MIN_PX:
        return None, None, ['분할 실패']
    probs = []
    mb = [xs.min(), ys.min(), xs.max() + 1, ys.max() + 1]
    if iou(mb, box) < MIN_BOX_IOU:
        probs.append('마스크가 상자와 안 맞음')
    pts = np.stack([xs, ys], 1).astype(np.float32)
    (cx, cy), (w, h), _ = cv2.minAreaRect(pts)
    corners = cv2.boxPoints(((cx, cy), (w + 1, h + 1), _))
    e1, e2 = corners[1] - corners[0], corners[2] - corners[1]
    longv = e1 if np.linalg.norm(e1) >= np.linalg.norm(e2) else e2
    L, S = max(w, h) + 1, min(w, h) + 1
    if L / S < MIN_ASPECT:
        probs.append('종횡비 이상')
    if len(xs) / (L * S) < MIN_FILL:
        probs.append('마스크 채움 낮음')
    if probs:
        return None, None, probs
    head = None
    if is_spoon:
        u = longv / np.linalg.norm(longv); v = np.array([-u[1], u[0]])
        d = pts - [cx, cy]; s = d @ u; t = d @ v
        nb = 16
        edges = np.linspace(s.min(), s.max() + 1e-6, nb + 1)
        idx = np.clip(np.digitize(s, edges) - 1, 0, nb - 1)
        wid = np.zeros(nb)
        for k in range(nb):
            tk = t[idx == k]
            if len(tk) >= 3:
                wid[k] = np.percentile(tk, 97) - np.percentile(tk, 3)
        k3 = int(round(nb * 0.35))
        wa, wb = wid[:k3].max(), wid[-k3:].max()
        if min(wa, wb) <= 0 or max(wa, wb) / min(wa, wb) < HEAD_RATIO:
            probs.append('머리 방향 불확실')
        else:
            order = range(nb) if wa > wb else range(nb - 1, -1, -1)
            wmax = max(wa, wb); sel = []
            for k in order:
                if wid[k] >= 0.55 * wmax or not sel:
                    sel.append(k)
                else:
                    break
            hm = np.isin(idx, sel)
            hs, ht = s[hm], t[hm]
            head = rect_pts(cx, cy, u, v, hs.min(), hs.max(), np.percentile(ht, 1), np.percentile(ht, 99))
            if (hs.max() - hs.min()) > 0.7 * L:
                head = None; probs.append('머리 범위 이상')
    return corners, head, probs


def main(ds, sam_w, out):
    from ultralytics import SAM
    model = SAM(sam_w)
    res = {}
    for obj, names in OBJS.items():
        for sp in SPLITS:
            for lf in sorted(glob.glob(f'{ds}/{obj}/{sp}/labels/*.txt')):
                rows = [r.split() for r in open(lf).read().strip().splitlines() if r.strip()]
                stem = os.path.splitext(os.path.basename(lf))[0]
                if not rows or stem.endswith('_aug'):  # 증강 사본은 제외(원본 라벨에서 다시 만든다)
                    continue
                ip = f'{ds}/{obj}/{sp}/images/{stem}.jpg'
                H, W = cv2.imread(ip).shape[:2]
                boxes = []
                for r in rows:
                    xc, yc, bw, bh = [float(x) for x in r[1:5]]
                    boxes.append([(xc - bw / 2) * W, (yc - bh / 2) * H, (xc + bw / 2) * W, (yc + bh / 2) * H])
                r = model(ip, bboxes=boxes, verbose=False)[0]
                masks = r.masks.data.cpu().numpy().astype(bool) if r.masks is not None else [None] * len(boxes)
                shapes = []
                for b, m in zip(boxes, masks):
                    if m is None:
                        obb, head, probs = None, None, ['분할 실패']
                    else:
                        obb, head, probs = analyse(clean_mask(m, b, W, H), b, obj == 'spoon')
                    auto = obb is not None
                    if not auto:
                        obb = np.array([[b[0], b[1]], [b[2], b[1]], [b[2], b[3]], [b[0], b[3]]])
                    shapes.append(dict(label=names[0], points=np.clip(obb, [0, 0], [W, H]).tolist(), auto=auto, probs=probs))
                    if head is not None:
                        shapes.append(dict(label='spoon_head', points=np.clip(head, [0, 0], [W, H]).tolist(), auto=True, probs=[]))
                res[f'{obj}/{sp}/{stem}'] = dict(obj=obj, split=sp, image=ip, W=W, H=H, hbb=boxes, shapes=shapes)
                # YOLO OBB txt 초안
                od = f'{out}/labels_obb/{obj}/{sp}'; os.makedirs(od, exist_ok=True)
                with open(f'{od}/{stem}.txt', 'w') as f:
                    for s in shapes:
                        p = np.array(s['points']) / [W, H]
                        f.write(f"{names.index(s['label'])} " + ' '.join(f'{v:.6f}' for v in p.flatten()) + '\n')
            print(obj, sp, 'done', flush=True)
    json.dump(res, open(f'{out}/drafts.json', 'w'), ensure_ascii=False)


if __name__ == '__main__':
    main(*sys.argv[1:4])
