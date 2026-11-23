#!/usr/bin/env python3
"""몸통 카메라 가구 YOLO 학습 (holder / table / distractor). 손목 YOLO 학습 스크립트(rpt-wrist-yolo)와 같은 방식:
~/lerobot-venv 의 torch(cu128) + ~/label_review_1119/pylib 의 ultralytics 8.4 (설치 없이 경로만 추가).

사용: ~/lerobot-venv/bin/python train.py [--data ~/ts_furniture_data/dataset/data.yaml] [--epochs 40] [--name v1]
결과: ~/ts_furniture_data/runs/<name>/weights/best.pt, 그리고 ~/ts_furniture_data/models/furniture_<name>.pt (+ .onnx)

시뮬 -> 실물 차이를 줄이려고 색·밝기 증강(hsv)을 세게, 흐림·잡음은 자동 촬영에서 이미 넣었다.
다리 색에 기대지 않게 (11/23 리드: 종이컵 다리는 파랑·노랑·빨강·흰색·무늬가 섞여 있고 아무 때나 바뀌며 식탁·식기함이 같은 컵을 씀):
  색상 돌리기 hsv_h 0.5 (색상환 거의 전체), 채널 바꾸기 bgr 0.3, 흑백 gray 0.15 (ultralytics 8.4 에 흑백 증강이 없어 RandomHSV 뒤에 붙임).
  시뮬 자동 촬영은 다리 컵 색을 다리마다 무작위로 (furniture_capture.py CUP_COLORS + 절반은 아무 색).
좌우 뒤집기는 켜고, 위아래 뒤집기는 끈다 (카메라 높이가 고정이라 가구는 늘 지평선 근처에 있음).
"""
import argparse
import os
import shutil
import sys

sys.path.insert(0, os.path.expanduser('~/label_review_1119/pylib'))
from ultralytics import YOLO  # noqa: E402
from ultralytics.engine import trainer as _T  # noqa: E402
import pandas as _pd  # noqa: E402

# (rpt-wrist-yolo 와 같은 우회: 이 ultralytics 판의 results.csv 읽기가 polars 를 요구함)
_T.BaseTrainer.read_results_csv = lambda self: _pd.read_csv(self.csv).to_dict(orient='list') if self.csv.exists() else {}

ROOT = os.path.expanduser('~/ts_furniture_data')


def add_gray(p):
    """RandomHSV 뒤에 p 확률로 흑백 (색 없이도 판 모양·다리 사이 빈 곳으로 알아보게)."""
    if p <= 0:
        return
    import random
    import cv2
    from ultralytics.data import augment as _A
    orig = _A.RandomHSV.__call__

    def call(self, labels):
        labels = orig(self, labels)
        if random.random() < p:
            g = cv2.cvtColor(labels['img'], cv2.COLOR_BGR2GRAY)
            labels['img'] = cv2.cvtColor(g, cv2.COLOR_GRAY2BGR)
        return labels
    _A.RandomHSV.__call__ = call


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', default=os.path.join(ROOT, 'dataset', 'data.yaml'))
    ap.add_argument('--weights', default=os.path.join(ROOT, 'yolo11n.pt'))
    ap.add_argument('--epochs', type=int, default=40)
    ap.add_argument('--imgsz', type=int, default=640)
    ap.add_argument('--batch', type=int, default=32)
    ap.add_argument('--name', default='v1')
    ap.add_argument('--hsv-h', type=float, default=0.5)
    ap.add_argument('--bgr', type=float, default=0.3)
    ap.add_argument('--gray', type=float, default=0.15, help='학습 사진을 흑백(3채널)으로 바꿀 확률')
    ap.add_argument('--fraction', type=float, default=1.0, help='데이터 일부만 (빠른 점검용)')
    a = ap.parse_args()
    add_gray(a.gray)
    m = YOLO(a.weights)
    m.train(data=a.data, epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, device=0, workers=4, seed=20261122,
            project=os.path.join(ROOT, 'runs'), name=a.name, exist_ok=True, plots=False, patience=15,  # plots 는 polars 가 없어 끔
            optimizer='AdamW', lr0=0.001, warmup_epochs=2, cos_lr=True,
            hsv_h=a.hsv_h, hsv_s=0.8, hsv_v=0.5, bgr=a.bgr, fraction=a.fraction, degrees=2, translate=0.15, scale=0.5, shear=1.0,
            fliplr=0.5, flipud=0.0, mosaic=1.0, close_mosaic=8, mixup=0.05, erasing=0.2)
    best = os.path.join(ROOT, 'runs', a.name, 'weights', 'best.pt')
    os.makedirs(os.path.join(ROOT, 'models'), exist_ok=True)
    dst = os.path.join(ROOT, 'models', f'furniture_{a.name}.pt')
    shutil.copy(best, dst)
    try:
        onnx = YOLO(dst).export(format='onnx', imgsz=a.imgsz, opset=12, simplify=False, dynamic=False)
        print('onnx', onnx)
    except Exception as e:  # onnx 패키지가 없으면 .pt 만
        print('onnx export skipped:', e)
    print('model', dst)


if __name__ == '__main__':
    main()
