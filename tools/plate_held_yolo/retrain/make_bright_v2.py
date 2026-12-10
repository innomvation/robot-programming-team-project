#!/usr/bin/env python3
"""2차(12/07) 추가: 밝은 복사본 + 오늘 실물 프레임. 쓰기: python3 make_bright_v2.py <addon_data 폴더>   (1차 addon_data 에 한 번만 실행)

이유: 12/07 LIMO 실물 쥠 확인 프레임이 평균 밝기 V 159 였고 (12/05 LIMO 61~63, 시범 영상 약 79), 1차 모델은 이 프레임에서 신뢰도 0.14 였다.
      같은 프레임을 어둡게 하면 0.14 -> 0.33 -> 0.54 -> 0.72 -> 0.80 으로 올라간다 (밝기 의존).
실제 변화 (12/05 -> 12/07 쥠 확인 프레임, 바닥 중앙값 50 -> 148, 접시 띠 104 -> 205): 접시/바닥 대비가 2.08 -> 1.39 로 줄었다.
      단순 곱하기가 아니라 검정 수준이 올라간 변화 (대략 out = 1.06*in + 95) 라서, 복사본은 세 방식을 섞어 만든다 (장마다 목표 평균 밝기 V~U(125,185)):
      aff 70 % : out = a*in + b   (a~U(0.85,1.1), b 는 목표 V 에 맞춰 정함, 40~110)
      gam 15 % : out = 255*(in/255)^(1/g)   (g 는 목표 V 에 맞춰 정함, 1.5~3.2)
      gain 15 %: out = in*k (k 는 목표 V 에 맞춰 1.3~2.1)  → 255 에서 잘려 과노출처럼 됨
구성: 밝은 쥔 접시 30장 (학습 쥔 접시 중 어두운 복사본에 안 쓴 것) + 밝은 음성 12장 (쥔 컵 음성, 빈 라벨). 음성도 같이 밝게 해서 '밝음=접시' 편향을 막는다.
      쥔 젓가락 음성은 원래 밝아서 (V 147~218) 복사하지 않았다. seed 20261207.
오늘 실물 프레임 (접시를 쥐고 있음, 밝음) + 밝기만 바꾼 변형 8장 (목표 V 100~195) 을 **학습에** 넣는다. 이유: 1차 모델은 시범 영상을 합성으로 밝게 한 검증 이미지 (+90) 는 100 % 맞히는데
      실제 12/07 프레임은 틀렸다 → 시범 영상의 합성 밝기만으로는 이 실패를 재현·해결하기 어렵고, 실제 LIMO 밝은 장면이 필요하다. 이 프레임이 지금 가진 유일한 실제 밝은 예시다.
      그래서 이 프레임으로는 일반화를 잴 수 없다. 재학습 뒤 LIMO 에서 새로 접시를 집어 보는 것이 진짜 시험이다.
"""
import csv, os, random, shutil, sys
import cv2
import numpy as np

root = os.path.abspath(sys.argv[1]); rng = random.Random(20261207); W, H = 640, 480
rows = list(csv.DictReader(open(root + '/manifest.csv'))); cols = list(rows[0].keys())
if 'note' not in cols:
    cols.append('note')
meanV = lambda im: float(cv2.cvtColor(im, cv2.COLOR_BGR2HSV)[..., 2].mean())
used_dark = {r['source'] for r in rows if r['kind'] == 'held_plate_dark_copy'}
pos = [r for r in rows if r['kind'] == 'held_plate' and r['split'] == 'train' and r['file'] not in used_dark]
neg = [r for r in rows if r['kind'] == 'neg_held_cup' and r['split'] == 'train']
neg = [r for r in neg if meanV(cv2.imread('%s/images/train/%s' % (root, r['file']))) <= 125]
assert len(pos) >= 30 and len(neg) >= 12, (len(pos), len(neg))


def clip8(a):
    return np.clip(a, 0, 255).astype(np.uint8)


def bright(im):
    v0 = meanV(im); target = rng.uniform(125, 185); u = rng.random()
    if u < 0.70:
        a = rng.uniform(0.85, 1.1); b = float(np.clip(target - a * v0, 40, 110))
        return clip8(im.astype(np.float32) * a + b), 'aff a%.2f b%.0f' % (a, b)
    if u < 0.85:
        best = min(np.arange(1.5, 3.21, 0.05), key=lambda g: abs(meanV(clip8(255 * (im / 255.0) ** (1 / g))) - target))
        return clip8(255 * (im / 255.0) ** (1 / best)), 'gam g%.2f' % best
    k = float(np.clip(target / max(v0, 1.0), 1.3, 2.1))
    return clip8(im.astype(np.float32) * k), 'gain k%.2f' % k


added = []
for kind, pool, n, pre in (('held_plate_bright_copy', pos, 30, 'heldBright_'), ('neg_bright_copy', neg, 12, 'negBright_')):
    for r in rng.sample(pool, n):
        im = cv2.imread('%s/images/train/%s' % (root, r['file'])); out, how = bright(im); name = pre + r['file'][:-4].split('_', 1)[1]
        cv2.imwrite('%s/images/train/%s.jpg' % (root, name), out, [cv2.IMWRITE_JPEG_QUALITY, 95])
        shutil.copy('%s/labels/train/%s.txt' % (root, r['file'][:-4]), '%s/labels/train/%s.txt' % (root, name))
        added.append({'file': name + '.jpg', 'split': 'train', 'kind': kind, 'source': r['file'], 'episode': r.get('episode', ''), 'frame': r.get('frame', ''),
                      'box': r.get('box', ''), 'note': '%s V%.0f->%.0f' % (how, meanV(im), meanV(out))})
src = os.path.expanduser('~/limo_run/pick_plate_1207_112020/held.jpg'); box = (348, 40, 640, 480)      # 박스는 눈금으로 읽음
label = '0 %.6f %.6f %.6f %.6f\n' % ((box[0] + box[2]) / 2 / W, (box[1] + box[3]) / 2 / H, (box[2] - box[0]) / W, (box[3] - box[1]) / H)
real = cv2.imread(src); v_real = meanV(real)


def vary(im):                       # 밝기만 바꿈 (양방향). 목표 V 100~195
    target = rng.uniform(100, 195)
    if rng.random() < 0.7:
        a = rng.uniform(0.85, 1.15); b = target - a * meanV(im)
        return clip8(im.astype(np.float32) * a + b), 'aff a%.2f b%.0f' % (a, b)
    best = min(np.arange(0.5, 3.21, 0.05), key=lambda g: abs(meanV(clip8(255 * (im / 255.0) ** (1 / g))) - target))
    return clip8(255 * (im / 255.0) ** (1 / best)), 'gam g%.2f' % best


for i in range(9):
    out, how = (real, 'original') if i == 0 else vary(real); name = 'realBright_1207_%s' % ('orig' if i == 0 else 'v%d' % i)
    cv2.imwrite('%s/images/train/%s.jpg' % (root, name), out, [cv2.IMWRITE_JPEG_QUALITY, 95]); open('%s/labels/train/%s.txt' % (root, name), 'w').write(label)
    added.append({'file': name + '.jpg', 'split': 'train', 'kind': 'real_held_plate_LIMO_bright' if i == 0 else 'real_held_plate_LIMO_bright_variant',
                  'source': '12/07 11:20 LIMO 접시 집기 쥠 확인 프레임 (평균 V %.0f)' % v_real, 'box': list(box), 'note': '%s V%.0f' % (how, meanV(out))})
w = csv.DictWriter(open(root + '/manifest.csv', 'w', newline=''), fieldnames=cols, extrasaction='ignore'); w.writeheader()
for r in rows + added:
    w.writerow({k: r.get(k, '') for k in cols})
print('추가', len(added), '건: 밝은 쥔 접시', sum(a['kind'] == 'held_plate_bright_copy' for a in added), ', 밝은 음성', sum(a['kind'] == 'neg_bright_copy' for a in added), ', 실물 프레임 원본+변형', sum(a['kind'].startswith('real_') for a in added))
