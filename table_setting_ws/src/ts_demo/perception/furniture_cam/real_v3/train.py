from ultralytics import YOLO
import os, csv
from ultralytics.engine.trainer import BaseTrainer
def _read_csv(self):                      # polars 대신 파이썬 기본 csv (학습 기록 표를 모델 파일에 넣을 때만 씀)
    try:
        rows=list(csv.DictReader(open(self.csv)))
        return {k.strip():[float(r[k]) for r in rows] for k in rows[0]}
    except Exception:
        return {}
BaseTrainer.read_results_csv=_read_csv
m=YOLO(os.path.expanduser('~/ts_furniture_data/models/furniture_v2_y8.pt'))
m.train(data=os.path.abspath('data_ft.yaml'), epochs=30, imgsz=640, batch=24, device=0, workers=4, seed=28,
        optimizer='AdamW', lr0=0.0005, lrf=0.05, warmup_epochs=2, patience=0,
        hsv_h=0.015, hsv_s=0.6, hsv_v=0.5, translate=0.15, scale=0.6, fliplr=0.5, degrees=3.0, perspective=0.0003, mosaic=1.0, close_mosaic=8, erasing=0.3,
        plots=False, project=os.path.abspath('runs'), name='v3_real1126', exist_ok=True, verbose=False)
