#!/usr/bin/env python3
"""아주 작은 손 라벨 도구 (자동 라벨 확인·고치기, distractor 추가용). OpenCV 창 하나, 추가 설치 없음.

  python3 label_tool.py ~/ts_furniture_data/real/20261123/150454            # autolabel/labels 를 초안으로 열고 고친 것을 같은 곳에 저장
  python3 label_tool.py <폴더> --only-review                                 # autolabel.json 의 review 표시 장 + 라벨 없는 장만
  python3 label_tool.py <폴더> --labels <다른 라벨 폴더>

조작: 마우스 끌기 = 새 상자 (지금 클래스), 0/1/2 = 클래스 holder/table/distractor (선택한 상자가 있으면 그 상자를 바꿈),
      오른쪽 클릭 = 그 자리 상자 선택, x = 선택(없으면 마지막) 상자 지우기, c = 모두 지우기,
      스페이스/n = 저장하고 다음, b = 저장하고 이전, e = 이 장을 '빈 배경'으로 저장(빈 라벨), s = 건너뛰기(저장 안 함), q = 저장하고 끝.
라벨 규칙 (README '실물 사진 추가 안내' 4): 보이는 부분만, 판 + 다리를 한 상자로, 위 식기는 넣지 않음.
"""
import argparse
import glob
import json
import os

import cv2

NAMES = ['holder', 'table', 'distractor']
COL = [(0, 0, 255), (0, 200, 0), (255, 0, 0)]


def load(path, w, h):
    out = []
    if os.path.exists(path):
        for ln in open(path):
            p = ln.split()
            if len(p) >= 5:
                c, cx, cy, bw, bh = int(p[0]), *map(float, p[1:5])
                out.append([c, (cx - bw / 2) * w, (cy - bh / 2) * h, (cx + bw / 2) * w, (cy + bh / 2) * h])
    return out


def save(path, boxes, w, h):
    with open(path, 'w') as f:
        for c, x0, y0, x1, y1 in boxes:
            x0, x1 = sorted((max(0, x0), min(w - 1, x1)))
            y0, y1 = sorted((max(0, y0), min(h - 1, y1)))
            if x1 - x0 < 3 or y1 - y0 < 3:
                continue
            f.write(f'{c} {(x0 + x1) / 2 / w:.6f} {(y0 + y1) / 2 / h:.6f} {(x1 - x0) / w:.6f} {(y1 - y0) / h:.6f}\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dir')
    ap.add_argument('--labels', default=None, help='기본 <dir>/autolabel/labels')
    ap.add_argument('--only-review', action='store_true')
    a = ap.parse_args()
    d = os.path.expanduser(a.dir)
    lab_dir = os.path.expanduser(a.labels or os.path.join(d, 'autolabel', 'labels'))
    os.makedirs(lab_dir, exist_ok=True)
    imgs = sorted(f for f in glob.glob(os.path.join(d, 'f_*.*')) if f.endswith(('.jpg', '.png')) and '_depth' not in f)
    if a.only_review:
        js = os.path.join(d, 'autolabel', 'autolabel.json')
        fr = json.load(open(js))['frames'] if os.path.exists(js) else {}
        imgs = [f for f in imgs if fr.get(os.path.basename(f).rsplit('.', 1)[0], {}).get('review')
                or fr.get(os.path.basename(f).rsplit('.', 1)[0], {}).get('unlabeled')]
    if not imgs:
        print('사진 없음')
        return
    st = dict(cls=0, drag=None, sel=None, cur=None)
    i = 0

    def on_mouse(ev, x, y, flags, _):
        if ev == cv2.EVENT_LBUTTONDOWN:
            st['drag'] = (x, y)
            st['cur'] = (x, y)
        elif ev == cv2.EVENT_MOUSEMOVE and st['drag']:
            st['cur'] = (x, y)
        elif ev == cv2.EVENT_LBUTTONUP and st['drag']:
            x0, y0 = st['drag']
            if abs(x - x0) > 3 and abs(y - y0) > 3:
                st['boxes'].append([st['cls'], min(x0, x), min(y0, y), max(x0, x), max(y0, y)])
                st['sel'] = len(st['boxes']) - 1
            st['drag'] = None
        elif ev == cv2.EVENT_RBUTTONDOWN:
            hit = [k for k, b in enumerate(st['boxes']) if b[1] <= x <= b[3] and b[2] <= y <= b[4]]
            st['sel'] = hit[-1] if hit else None

    cv2.namedWindow('label', cv2.WINDOW_NORMAL)
    cv2.setMouseCallback('label', on_mouse)
    while 0 <= i < len(imgs):
        img = cv2.imread(imgs[i])
        h, w = img.shape[:2]
        lab = os.path.join(lab_dir, os.path.basename(imgs[i]).rsplit('.', 1)[0] + '.txt')
        st['boxes'], st['sel'] = load(lab, w, h), None
        step = 0
        while step == 0:
            vis = img.copy()
            for k, (c, x0, y0, x1, y1) in enumerate(st['boxes']):
                cv2.rectangle(vis, (int(x0), int(y0)), (int(x1), int(y1)), COL[c], 3 if k == st['sel'] else 1)
                cv2.putText(vis, NAMES[c], (int(x0), max(12, int(y0) - 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, COL[c], 1)
            if st['drag'] and st['cur']:
                cv2.rectangle(vis, st['drag'], st['cur'], COL[st['cls']], 1)
            cv2.putText(vis, f"{i + 1}/{len(imgs)} {os.path.basename(imgs[i])}  class={NAMES[st['cls']]}  {'(saved)' if os.path.exists(lab) else '(no label)'}",
                        (5, h - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            cv2.imshow('label', vis)
            k = cv2.waitKey(30) & 0xFF
            if k in (ord('0'), ord('1'), ord('2')):
                st['cls'] = k - ord('0')
                if st['sel'] is not None:
                    st['boxes'][st['sel']][0] = st['cls']
            elif k == ord('x') and st['boxes']:
                st['boxes'].pop(st['sel'] if st['sel'] is not None else -1)
                st['sel'] = None
            elif k == ord('c'):
                st['boxes'] = []
            elif k in (ord(' '), ord('n')):
                save(lab, st['boxes'], w, h)
                step = 1
            elif k == ord('b'):
                save(lab, st['boxes'], w, h)
                step = -1
            elif k == ord('e'):
                save(lab, [], w, h)
                step = 1
            elif k == ord('s'):
                step = 1
            elif k == ord('q'):
                save(lab, st['boxes'], w, h)
                cv2.destroyAllWindows()
                return
        i = max(0, i + step) if step < 0 else i + step
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
