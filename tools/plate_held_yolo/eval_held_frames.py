#!/usr/bin/env python3
"""LIMO 에서 찍은 손목 사진을 접시 YOLO 여러 개로 재서 나란히 비교한다 (읽기 전용, 로봇·LIMO 안 건드림).

쓰기:  ~/act_infer_venv/bin/python -I ~/limo_run/eval_held_frames.py --out <결과 폴더> <사진> [<사진> ...]
  사진 이름 앞에 `이름=` 을 붙이면 표에 그 이름으로 나온다 (예: 쥠확인=held.jpg). 기본 모델 3개 (~/limo_run/models):
  기존 1118 / 새 2차 (1207_held) / 1차 (1205_held). --models 이름=경로 ... 로 바꿀 수 있다.

쥠 확인 규칙 (LIMO 손목 노드 held_check 와 같음): 신뢰도 0.25 이상 상자 중 **가장 큰 것**이 화면의 12 % 이상이면 '쥠', 아니면 '빈손'.
스캔 (접시 찾기) 은 신뢰도 0.5 이상 (CONF_OBJ['plate']) 이라 0.5 이상 개수도 같이 보여 준다.
"""
import argparse, os, sys

sys.path.insert(0, os.path.expanduser('~/limo_run/ulib'))
import cv2
import numpy as np
from ultralytics import YOLO

M = os.path.expanduser('~/limo_run/models')
DEFAULT = ['기존1118=%s/white_disposable_plate_wrist_1118.pt' % M, '새2차=%s/white_disposable_plate_wrist_1207_held.pt' % M, '1차=%s/round1_white_disposable_plate_wrist_1205_held.pt' % M]
CONF, MIN_AREA = 0.25, 0.12


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('images', nargs='+')
    ap.add_argument('--models', nargs='+', default=DEFAULT)
    ap.add_argument('--out', default='.')
    ap.add_argument('--device', default='cpu')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    models = [(m.split('=', 1)[0], YOLO(m.split('=', 1)[1])) for m in a.models]
    items = []
    for s in a.images:
        label, path = (s.split('=', 1) if '=' in s and not os.path.exists(s) else (os.path.basename(s), s))
        im = cv2.imread(path)
        if im is None:
            print('!! 읽을 수 없음:', path)
            continue
        items.append((label, path, im))
    print('신뢰도 기준 %.2f, 화면 %d %% 이상이면 쥠 (LIMO 와 같은 규칙). 밝기 V = 평균 밝기 (시범 영상 약 79, 12/05 LIMO 61~63, 12/07 LIMO 159)\n' % (CONF, MIN_AREA * 100))
    print('%-14s %-5s | ' % ('사진', 'V') + ' | '.join('%-30s' % n for n, _ in models))
    rows, verdict = [], {}
    for label, path, im in items:
        v = float(cv2.cvtColor(im, cv2.COLOR_BGR2HSV)[..., 2].mean())
        cells, tiles = [], []
        for name, m in models:
            r = m.predict(im, imgsz=640, conf=0.05, device=a.device, verbose=False)[0]
            bx = sorted([(float(b.conf), [int(x) for x in b.xyxy[0]]) for b in r.boxes], reverse=True)
            ok = [(c, (x2 - x1) * (y2 - y1) / (640.0 * 480)) for c, (x1, y1, x2, y2) in bx if c >= CONF]
            big = max(ok, key=lambda t: t[1], default=None)
            held = big is not None and big[1] >= MIN_AREA
            top = bx[0][0] if bx else 0.0
            word = ('쥠' if held else '빈손') if label.split('_')[0] in ('쥠확인', '모델끝', '집은뒤') else ('검출' if big else '없음')     # 스캔·접근 사진은 쥠/빈손 판정 대상이 아님
            cells.append('최고 %.2f · 큰상자 %s · %s · ≥0.5 %d개' % (top, ('%.2f/%d%%' % (big[0], 100 * big[1])) if big else '-', word, sum(1 for c, _ in bx if c >= 0.5)))
            verdict[(label, name)] = (held, big, top)
            t = im.copy()
            for c, (x1, y1, x2, y2) in bx:
                col = (0, 255, 0) if c >= 0.5 else (0, 200, 255) if c >= CONF else (0, 0, 255)
                cv2.rectangle(t, (x1 + 2, y1 + 2), (x2 - 3, y2 - 3), col, 3)
                cv2.putText(t, '%.2f' % c, (x1 + 8, max(y1 + 26, 26)), cv2.FONT_HERSHEY_SIMPLEX, 0.8, col, 2)
            cv2.putText(t, '%s | %s' % (name, label), (6, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
            tiles.append(cv2.resize(t, (400, 300)))
        print('%-14s %-5.0f | ' % (label[:14], v) + ' | '.join('%-30s' % c for c in cells))
        rows.append(np.hstack(tiles))
    if rows:
        path = os.path.join(a.out, 'held_compare.jpg')
        cv2.imwrite(path, np.vstack(rows))
        print('\n비교 그림 (초록 0.5↑, 주황 0.25↑, 빨강 그 아래):', path)
    # 쥠 확인 프레임 한 줄 요약 (이름이 '쥠확인' 인 것)
    for (label, name), (held, big, top) in verdict.items():
        if label.startswith('쥠확인'):
            print('>> 쥠 확인 프레임, %-8s: %s (최고 conf %.2f, 큰 상자 %s)' % (name, '쥠으로 인식' if held else '빈손으로 봄 (인식 못 함)', top, ('conf %.2f · 화면 %d%%' % (big[0], 100 * big[1])) if big else '없음'))


if __name__ == '__main__':
    main()
