import cv2, csv, glob, json, os, random, shutil, sys
import numpy as np
from masks import V as PV
from ultralytics import YOLO

OUT = os.path.expanduser('~/Downloads/plate_held_yolo_addon_1205')
EXCL = {0, 6, 7, 11, 21, 32, 10, 51}                 # 쥔 위치가 달라 자동 박스가 틀리거나 (0,6,7,11,21,32), 접시가 그림자 속이라 경계가 애매한 (10,51) 시범
R = json.load(open('rims.json')); W, H = 640, 480
rng = random.Random(20261205)
yolo = YOLO('/tmp/claude-1000/s/885370121235/scratchpad/yolo/plate.pt')
shutil.rmtree(OUT, ignore_errors=True)
for d in ('images/train', 'images/val', 'labels/train', 'labels/val', 'real_check/images', 'real_check/labels', 'qc'): os.makedirs(os.path.join(OUT, d))
manifest, dropped = [], []

def dets(im):
    r = yolo.predict(im, imgsz=640, device='cpu', conf=0.2, verbose=False)[0]
    return [(float(b.conf), *[float(v) for v in b.xyxy[0]]) for b in r.boxes]

def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1])); i = ix * iy
    return i / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i + 1e-9)

def yolo_line(x1, y1, x2, y2): return '0 %.6f %.6f %.6f %.6f\n' % ((x1 + x2) / 2 / W, (y1 + y2) / 2 / H, (x2 - x1) / W, (y2 - y1) / H)

def save(split, name, im, label, row):
    cv2.imwrite('%s/images/%s/%s.jpg' % (OUT, split, name), im, [cv2.IMWRITE_JPEG_QUALITY, 95]); open('%s/labels/%s/%s.txt' % (OUT, split, name), 'w').write(label)
    row.update(file=name + '.jpg', split=split); manifest.append(row)

eps = [e for e in range(56) if e not in EXCL and R[str(e)]['fit']['b'] <= W]
val_eps = set(rng.sample(eps, round(len(eps) * 0.2))); boxes = {}
for ep in eps:
    r = R[str(ep)]; f = r['fit']
    box = (float(np.clip(f['a'] * H + f['b'] - 4, 0.15 * W, 0.95 * W)), 0.0, float(W), float(H)); boxes[ep] = box
    cap = cv2.VideoCapture(PV % ep); kept = 0
    for frac in (0.88, 0.7, 0.5, 0.3, 0.12):                # 뒤쪽 (식기함이 안 보이는) 프레임부터, 3장 채울 때까지
        if kept >= 3: break
        i = int(r['hold_from'] + frac * (r['hold_to'] - r['hold_from'])); cap.set(cv2.CAP_PROP_POS_FRAMES, i); ok, im = cap.read()
        if not ok: continue
        other = [d for d in dets(im) if iou(box, d[1:]) < 0.3 and (d[3] - d[1]) * (d[4] - d[2]) > 0.01 * W * H]       # 쥔 박스와 겹치지 않는 접시 = 식기함 위 다른 접시
        if other: dropped.append(('held', ep, i, round(other[0][0], 2))); continue
        save('val' if ep in val_eps else 'train', 'held_ep%02d_f%03d' % (ep, i), im, yolo_line(*box),
             {'kind': 'held_plate', 'source': 'omx_f_close_plate_trim56_full', 'episode': ep, 'frame': i, 'box': [round(v, 1) for v in box]}); kept += 1
json.dump({str(k): v for k, v in boxes.items()}, open(OUT + '/qc/boxes_by_episode.json', 'w'), indent=1)

def negatives(dataset, tag, want, fracs):
    vids = sorted(glob.glob(os.path.expanduser('~/Downloads/%s/videos/chunk-000/*/episode_*.mp4' % dataset))); rng.shuffle(vids); kept = 0
    for v in vids:
        if kept >= want: break
        cap = cv2.VideoCapture(v); n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)); ep = int(os.path.basename(v)[8:14])
        for frac in fracs:
            i = int(frac * n); cap.set(cv2.CAP_PROP_POS_FRAMES, i); ok, im = cap.read()
            if not ok: continue
            d = dets(im)
            small = [x for x in d if (x[3] - x[1]) * (x[4] - x[2]) < 0.35 * W * H]      # 든 컵·젓가락 자체는 크게 잡힘 (오인식 = 학습으로 고칠 대상). 작게 따로 잡힌 것 = 식기함 위 진짜 접시 → 버림
            if small: dropped.append(('neg_' + tag, ep, i, round(small[0][0], 2))); continue
            save('val' if rng.random() < 0.2 else 'train', 'neg%s_ep%02d_f%03d' % (tag, ep, i), im, '', {'kind': 'neg_held_' + tag, 'source': dataset, 'episode': ep, 'frame': i, 'box': '', 'det_conf': round(max([x[0] for x in d], default=0), 2)}); kept += 1
negatives('omx_f_pick_cup_11_25', 'cup', 30, (0.9, 0.8))
negatives('omx_f_pick_chopsticks_floor', 'stick', 25, (0.9, 0.8))
cols = ['file', 'split', 'kind', 'source', 'episode', 'frame', 'box', 'det_conf']
w = csv.DictWriter(open(OUT + '/manifest.csv', 'w', newline=''), fieldnames=cols); w.writeheader()
for m in manifest: w.writerow({k: m.get(k, '') for k in cols})
json.dump(dropped, open(OUT + '/qc/dropped_other_plate.json', 'w'))
print('시범 %d개 (검증 %d개) | 저장 %d장 | 다른 접시가 보여 버린 프레임 %d장' % (len(eps), len(val_eps), len(manifest), len(dropped)))
