import sys, os
sys.path.insert(0, '/home/hyeokshin-kwon/label_review_1119/pylib')
from ultralytics import YOLO
from ultralytics.engine import trainer as _T
import pandas as _pd
_T.BaseTrainer.read_results_csv = lambda self: _pd.read_csv(self.csv).to_dict(orient='list') if self.csv.exists() else {}
L=os.path.expanduser('~/label_review_1119')
m = YOLO(L+'/start_weights/plate_1118.pt')
m.train(data=L+'/dataset_v2/plate_hn/data.yaml', epochs=30, imgsz=640, batch=8, device=0, workers=2, seed=20261121, deterministic=True, amp=True, patience=0,
        freeze=10, project=L+'/runs', name='plate_ft1121_hn', exist_ok=True, plots=False, verbose=False,
        optimizer='AdamW', lr0=0.0002, warmup_epochs=1, hsv_v=0.5, hsv_s=0.5, degrees=10, translate=0.2, scale=0.5, fliplr=0.5, mosaic=1.0, close_mosaic=5, erasing=0.3)
