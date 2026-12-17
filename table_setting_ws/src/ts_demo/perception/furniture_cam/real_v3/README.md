# 본체 카메라 가구 YOLO v3 (실물 사진 재학습)

LIMO 본체 카메라 컬러 영상에서 **식기함(holder)·식탁(table)·헷갈리는 물체(distractor)** 를 찾는 YOLOv8n 모델.
`furniture_cam` 노드(`ts_demo/scripts/furniture_cam.py`)가 이 모델로 LIMO 에서 실시간으로 식기함·식탁을 인식한다.

## 쓰임 (시연판)
- 처음(11/22~23)에는 깊이 카메라 기하와 YOLO 를 합쳐 판정했다 (`furniture_fusion.py`).
- Jetson CPU 부하 때문에 12/14~15 부터 깊이·적외선·점구름을 끄고 **컬러 영상 YOLO 만** 쓴다 (PR #70, #78).
- 위치 맞추기와 도킹은 라이다가 맡는다 (출발 자리 V자 모서리, 도킹 옆 간격).

## 모델
- `models/furniture_v3_real1126_y8.pt` (6.5 MB, YOLOv8n, 입력 640)
- v2(Webots 사진 학습)에서 시작해 실물 사진으로 30 epoch 다시 학습 (11/26 촬영, 11/28 학습). 설정은 `args.yaml`, `train.py`.
- 실물 사진: 학습 122장 / 시험 91장 (LIMO `~/ts_demo/rec` 에서 모은 본체 카메라 사진, 라벨은 `make_labels.py`)

| 기준 (검증, 마지막 epoch 30) | 값 |
|---|---|
| precision | 0.875 |
| recall | 0.779 |
| mAP50 | 0.885 |
| mAP50-95 | 0.811 |

전체 기록은 `results.csv`.

## 파일
| 파일 | 하는 일 |
|---|---|
| `train.py` | v2 에서 이어 학습 (ultralytics) |
| `data_ft.yaml` | 클래스 3개, 학습·검증 사진 목록 |
| `make_labels.py` | 실물 사진 자동 라벨 (사람이 격자로 검토) |
| `evaluate.py` | 시험 사진에서 v2 와 v3 비교 (맞음·뒤바뀜·놓침·헛것) |
| `misses.py` | 놓친 사진 모아 보기 |
| `run_onnx.py` | ONNX 로 바꾼 모델 실행 (OpenCV DNN, ultralytics 없는 곳) |

사진과 라벨(약 1천 장)은 용량 때문에 저장소에 넣지 않았다.

## 남은 확인
- 시연 때 LIMO 에 들어간 모델 파일이 이 v3 와 같은지는 LIMO 를 켤 때 md5 로 확인한다. 다르면 LIMO 쪽 파일로 바꾼다.
