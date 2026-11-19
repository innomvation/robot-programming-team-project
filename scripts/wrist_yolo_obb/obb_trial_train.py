"""OBB 예비 시험 학습: yolo11n-obb 에서 시작, 에폭 15(기존 30의 절반), 시드 고정.
사용: python obb_trial_train.py <obj> <imgsz> <data.yaml> <yolo11n-obb.pt> <project_dir>
"""
import sys, os
sys.path.insert(0, os.path.expanduser('~/label_review_1119/pylib'))
from ultralytics import YOLO
from ultralytics.engine import trainer as _T
import pandas as _pd
_T.BaseTrainer.read_results_csv = lambda self: _pd.read_csv(self.csv).to_dict(orient='list') if self.csv.exists() else {}
obj, imgsz, data, w, proj = sys.argv[1], int(sys.argv[2]), sys.argv[3], sys.argv[4], sys.argv[5]
YOLO(w).train(data=data, epochs=15, imgsz=imgsz, batch=4 if imgsz == 960 else 8, device=0, workers=2, seed=20261118,
              deterministic=True, amp=True, patience=0, project=proj, name=f'{obj}_{imgsz}', exist_ok=True, plots=False,
              optimizer='AdamW', lr0=0.0005, warmup_epochs=1, hsv_v=0.5, hsv_s=0.5, degrees=10, translate=0.2, scale=0.5,
              fliplr=0.5, mosaic=1.0, close_mosaic=5, erasing=0.3)
