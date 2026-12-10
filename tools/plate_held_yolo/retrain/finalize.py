import cv2, csv, os, random, shutil
import numpy as np
OUT = os.path.expanduser('~/Downloads/plate_held_yolo_addon_1205'); W, H = 640, 480
rng = random.Random(20261205)
rows = list(csv.DictReader(open(OUT + '/manifest.csv'))); cols = ['file', 'split', 'kind', 'source', 'episode', 'frame', 'box', 'det_conf']
def line(x1, y1, x2, y2): return '0 %.6f %.6f %.6f %.6f\n' % ((x1 + x2) / 2 / W, (y1 + y2) / 2 / H, (x2 - x1) / W, (y2 - y1) / H)
L = os.path.expanduser('~/limo_run'); H1 = L + '/plate_pick_1205_172817/held.jpg'; H2 = L + '/plate_pick_1205_173426/held.jpg'
F = '/tmp/claude-1000/s/885370121235/scratchpad/plate_runs/1204_151321_plate/end.jpg'
# 1) 학습 후 확인용: 실제 LIMO 쥔 접시 (눈금으로 읽은 박스). 학습에는 안 씀
for name, src, box in [('real_1205_run1_held', H1, (352, 0, 640, 480)), ('real_1205_run2_held', H2, (474, 38, 640, 480))]:
    shutil.copy(src, '%s/real_check/images/%s.jpg' % (OUT, name)); open('%s/real_check/labels/%s.txt' % (OUT, name), 'w').write(line(*box))
    rows.append({'file': name + '.jpg', 'split': 'real_check', 'kind': 'real_held_plate_LIMO', 'source': src.replace(os.path.expanduser('~'), '~'), 'box': list(box)})
# 2) 어려운 음성: 12/04 실패 (빈 손, 모델 끝 자세) - 식기함 윗면을 기존 검출기가 접시 conf 0.81 로 오인식
shutil.copy(F, OUT + '/images/train/negreal_1204_fail_end.jpg'); open(OUT + '/labels/train/negreal_1204_fail_end.txt', 'w').write('')
rows.append({'file': 'negreal_1204_fail_end.jpg', 'split': 'train', 'kind': 'neg_real_empty_hand_LIMO', 'source': '12/04 LIMO 접시 집기 실패 끝 사진'})
# 3) 어두운 복사본 30장 (LIMO 사진이 시범보다 20~30 % 어두움). 학습 쪽 쥔 접시에서만
train_pos = [r for r in rows if r['kind'] == 'held_plate' and r['split'] == 'train']
for r in rng.sample(train_pos, 30):
    im = cv2.imread('%s/images/train/%s' % (OUT, r['file'])); g = rng.uniform(0.62, 0.8)
    im = np.clip(im.astype(np.float32) * g, 0, 255).astype(np.uint8); n = 'heldDark_' + r['file'][5:-4]
    cv2.imwrite('%s/images/train/%s.jpg' % (OUT, n), im, [cv2.IMWRITE_JPEG_QUALITY, 95]); shutil.copy('%s/labels/train/%s.txt' % (OUT, r['file'][:-4]), '%s/labels/train/%s.txt' % (OUT, n))
    rows.append({'file': n + '.jpg', 'split': 'train', 'kind': 'held_plate_dark_copy', 'source': r['file'], 'episode': r['episode'], 'frame': r['frame'], 'box': r['box']})
w = csv.DictWriter(open(OUT + '/manifest.csv', 'w', newline=''), fieldnames=cols, extrasaction='ignore'); w.writeheader()
for r in rows: w.writerow({k: r.get(k, '') for k in cols})
import collections
c = collections.Counter((r['kind'], r['split']) for r in rows)
for k, v in sorted(c.items()): print(k, v)
print('train 이미지', len(os.listdir(OUT + '/images/train')), '| val', len(os.listdir(OUT + '/images/val')), '| real_check', len(os.listdir(OUT + '/real_check/images')))
