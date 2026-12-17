#!/usr/bin/env python3
"""가구 YOLO 평가: (1) 따로 둔 시뮬 장면(val)의 클래스별 mAP, (2) 라벨 없는 실물 사진에 돌려 그림 저장 (사람이 눈으로 확인).

사용: ~/lerobot-venv/bin/python eval_yolo.py --model ~/ts_furniture_data/models/furniture_v1.pt \
        [--data ~/ts_furniture_data/dataset/data.yaml] [--real img1.jpg img2.jpg ...] [--out ~/ts_furniture_data/eval_v1]
실물 사진에 라벨(YOLO txt)이 생기면 build_dataset.py --real-val 로 val 에 넣고 (1)로 같이 잰다.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.expanduser('~/label_review_1119/pylib'))
import cv2  # noqa: E402
from ultralytics import YOLO  # noqa: E402

COL = [(0, 0, 255), (0, 200, 0), (255, 0, 0)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', required=True)
    ap.add_argument('--data', default=os.path.expanduser('~/ts_furniture_data/dataset/data.yaml'))
    ap.add_argument('--real', nargs='*', default=[])
    ap.add_argument('--out', default=os.path.expanduser('~/ts_furniture_data/eval'))
    ap.add_argument('--conf', type=float, default=0.3)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    m = YOLO(a.model)
    if a.data:
        r = m.val(data=a.data, imgsz=640, batch=32, device=0, plots=False, verbose=False, project=a.out, name='val', exist_ok=True)
        print(f'sim val: mAP50 {r.box.map50:.3f}  mAP50-95 {r.box.map:.3f}  P {r.box.mp:.3f}  R {r.box.mr:.3f}')
        # 라벨이 없는 클래스(실물 평가용에는 distractor 없음)는 ap_class_index 에 안 나옴
        for j, i in enumerate(r.box.ap_class_index):
            print(f'  {m.names[int(i)]:10s} AP50 {r.box.ap50[j]:.3f}  AP50-95 {r.box.ap[j]:.3f}  P {r.box.p[j]:.3f}  R {r.box.r[j]:.3f}')
    for p in a.real:
        im = cv2.imread(p)
        res = m.predict(im, imgsz=640, conf=a.conf, verbose=False)[0]
        txt = []
        for c, s, b in zip(res.boxes.cls.cpu().numpy(), res.boxes.conf.cpu().numpy(), res.boxes.xyxy.cpu().numpy()):
            c = int(c)
            cv2.rectangle(im, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), COL[c], 2)
            cv2.putText(im, f'{m.names[c]} {s:.2f}', (int(b[0]), max(12, int(b[1]) - 4)), 0, 0.5, COL[c], 1)
            txt.append(f'{m.names[c]}:{s:.2f}')
        name = p.replace('/', '_').strip('_')
        cv2.imwrite(os.path.join(a.out, name), im)
        print(f'real {p}: {" ".join(txt) or "-"}')


if __name__ == '__main__':
    main()
