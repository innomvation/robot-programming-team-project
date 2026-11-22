#!/usr/bin/env python3
"""자동 촬영 폴더(시뮬)와 사람이 라벨링한 실물 사진 폴더를 하나의 YOLO 데이터셋(심볼릭 링크)으로 묶는다.

사용:
  python3 build_dataset.py --train s1 s2 s3 s5 s6 --val s4 [--real-train real/train] [--real-val real/val] [--real-repeat 5]
  (이름은 ~/ts_furniture_data/capture/ 아래 폴더, real/... 은 ~/ts_furniture_data/ 아래)
결과: ~/ts_furniture_data/dataset/{images,labels}/{train,val}, data.yaml
실물 사진 폴더 형식은 시뮬과 같다: images/*.jpg + labels/*.txt (YOLO: 클래스 cx cy w h, 0~1). 클래스 0 holder 1 table 2 distractor.
실물이 적을 때는 --real-repeat 으로 학습에 여러 번 넣어 비중을 올린다.
"""
import argparse
import glob
import os
import shutil

ROOT = os.path.expanduser('~/ts_furniture_data')
NAMES = ['holder', 'table', 'distractor']


def link_run(src, split, out, tag, repeat=1):
    n = 0
    for img in sorted(glob.glob(os.path.join(src, 'images', '*.jpg')) + sorted(glob.glob(os.path.join(src, 'images', '*.png')))):
        base = os.path.splitext(os.path.basename(img))[0]
        lab = os.path.join(src, 'labels', base + '.txt')
        if not os.path.exists(lab):
            continue
        for r in range(repeat):
            name = f'{tag}_{base}' + (f'_r{r}' if repeat > 1 else '')
            os.symlink(img, os.path.join(out, 'images', split, name + os.path.splitext(img)[1]))
            os.symlink(lab, os.path.join(out, 'labels', split, name + '.txt'))
            n += 1
    return n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--train', nargs='+', default=[])
    ap.add_argument('--val', nargs='+', default=[])
    ap.add_argument('--real-train', nargs='*', default=[])
    ap.add_argument('--real-val', nargs='*', default=[])
    ap.add_argument('--real-repeat', type=int, default=5)
    ap.add_argument('--out', default=os.path.join(ROOT, 'dataset'))
    a = ap.parse_args()
    if os.path.exists(a.out):
        shutil.rmtree(a.out)
    for d in ('images', 'labels'):
        for s in ('train', 'val'):
            os.makedirs(os.path.join(a.out, d, s))
    cnt = {}
    for r in a.train:
        cnt[f'train/{r}'] = link_run(os.path.join(ROOT, 'capture', r), 'train', a.out, r)
    for r in a.val:
        cnt[f'val/{r}'] = link_run(os.path.join(ROOT, 'capture', r), 'val', a.out, r)
    for r in a.real_train:
        cnt[f'train/{r}'] = link_run(os.path.join(ROOT, r), 'train', a.out, r.replace('/', '_'), a.real_repeat)
    for r in a.real_val:
        cnt[f'val/{r}'] = link_run(os.path.join(ROOT, r), 'val', a.out, r.replace('/', '_'))
    with open(os.path.join(a.out, 'data.yaml'), 'w') as f:
        f.write(f'path: {a.out}\ntrain: images/train\nval: images/val\nnames:\n' + ''.join(f'  {i}: {n}\n' for i, n in enumerate(NAMES)))
    for k, v in cnt.items():
        print(f'{k}: {v}')
    print(os.path.join(a.out, 'data.yaml'))


if __name__ == '__main__':
    main()
