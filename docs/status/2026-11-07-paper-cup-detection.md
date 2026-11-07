# 무늬 없는 흰 종이컵 객체 탐지 모델: 첫 번째 학습 기록

## 무엇을 만들었나

사진 속 무늬 없는 흰 종이컵의 위치에 사각형을 표시하는 YOLO 객체 탐지 모델이다. 학습 대상은 클래스 하나(`0: plain_white_paper_cup`)이다. 결과 모델은 `training_runs/paper_cup_yolo11n_01/weights/best.pt`이다. 이 모델 하나로 의자나 식탁을 탐지하도록 학습한 것은 아니다.

## 데이터 준비

상위 `paper_cup_detection_dataset_v1`에 양성 326장과 음성 390장, 총 716장을 사용했다. 양성에는 종이컵 위치를 표시한 YOLO 형식 라벨이 있고 총 박스는 696개이다. 음성에는 탐지 목표가 없다는 뜻으로 빈 라벨 파일이 있다.

| 용도 | 양성 | 음성 | 합계 |
| --- | ---: | ---: | ---: |
| train: 모델 학습 | 264 | 312 | 576 |
| valid: 학습 중 검증 | 31 | 39 | 70 |
| test: 학습 후 시험 | 31 | 39 | 70 |

양성 이미지는 Roboflow White Paper Cups Dataset v3에 포함된 기존 라벨을 사용했고, 음성은 Openverse에서 수집하여 검수했다. 출처와 라이선스는 데이터셋의 `manifest.csv`와 `negative_attribution.csv`를 참고한다. 양성의 일부는 같은 촬영 장면을 변형한 이미지이고 원본 split을 그대로 유지했으므로 세 분할에 비슷한 장면이 있을 수 있다.

## 학습 환경과 순서

1. GPU와 `table-yolo` 환경을 확인했다. GPU는 NVIDIA GeForce RTX 5070 Ti, Python 3.11.18, PyTorch 2.11.0+cu128, Ultralytics 8.4.192였다.
2. 이전 젓가락 실험에 보관된 사전 학습 YOLO11n 가중치 `pretrained_yolo11n.pt`를 시작점으로 사용했다. 그 젓가락 탐지 결과 모델의 `best.pt`가 아니다.
3. 아래 명령을 PowerShell 스크립트 `papercup/train_paper_cup.ps1`에서 실행했다. 실시간 출력은 `training.log`에, 실행 환경과 시작·종료 시간 및 해시는 `command_and_environment.txt`에 저장했다. 전체 기본 설정은 결과 폴더의 `args.yaml`에 남아 있다.

```powershell
C:\Users\User\anaconda3\envs\table-yolo\Scripts\yolo.exe detect train model=C:\Users\User\Desktop\RobotProgramming_project\chopsticks\chopsticks_detection_training_v1\pretrained_yolo11n.pt data=C:\Users\User\Desktop\RobotProgramming_project\papercup\paper_cup_detection_dataset_v1\data.yaml epochs=100 imgsz=640 batch=8 device=0 workers=0 seed=20261107 deterministic=True patience=20 amp=True plots=True project=C:\Users\User\Desktop\RobotProgramming_project\papercup\training_runs name=paper_cup_yolo11n_01 exist_ok=False
```

`epochs=100`은 최대 학습 반복 횟수, `imgsz=640`은 입력 이미지 크기, `batch=8`은 한 번에 처리하는 이미지 수, `device=0`은 첫 번째 GPU다. `workers=0`은 데이터 로더의 별도 작업 프로세스를 쓰지 않는 설정이고, `seed`와 `deterministic=True`는 재현성을 높이기 위한 설정이다. `patience=20`은 검증 성능이 20에포크 동안 개선되지 않을 때 학습을 조기 종료하고, `amp=True`는 혼합 정밀도를 사용한다. `plots=True`는 그래프를 만든다.

4. 2026-11-07 16:26:16부터 16:35:46까지 실행했다. 최대 100에포크로 설정했으나 62에포크가 가장 좋은 결과였고, 이후 20에포크 동안 개선이 없어 82에포크에서 정상 조기 종료했다. 종료 코드는 0이다. `best.pt`는 62에포크에서 선택한 모델이고 `last.pt`는 마지막 에포크 모델이다.
5. 학습 후 `best.pt`를 원본 데이터셋의 test 분할에서 아래 명령으로 추가 평가했다. 출력은 `test_evaluation.log`, 그림은 `validation_runs/paper_cup_test_01`에 있다.

```powershell
C:\Users\User\anaconda3\envs\table-yolo\Scripts\yolo.exe detect val model=C:\Users\User\Desktop\RobotProgramming_project\papercup\training_runs\paper_cup_yolo11n_01\weights\best.pt data=C:\Users\User\Desktop\RobotProgramming_project\papercup\paper_cup_detection_dataset_v1\data.yaml split=test imgsz=640 batch=8 device=0 workers=0 plots=True project=C:\Users\User\Desktop\RobotProgramming_project\papercup\validation_runs name=paper_cup_test_01 exist_ok=False
```

## 결과

| 평가 대상 | 이미지 수 | 실제 박스 수 | 정밀도 P | 재현율 R | mAP50 | mAP50-95 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 학습 종료 후 best.pt의 validation 평가 | 70 | 70 | 0.971 | 0.971 | 0.981 | 0.820 |
| best.pt의 test 평가 | 70 | 83 | 0.958 | 0.928 | 0.970 | 0.790 |

정밀도는 종이컵이라고 예측한 것 중 맞은 비율, 재현율은 실제 종이컵 중 찾아낸 비율이다. mAP50은 박스가 실제 위치와 일정 수준 이상 겹치는지를 기준으로 한 탐지 성능이고, mAP50-95는 겹침 기준을 여러 단계로 엄격하게 바꾸어 평균한 값이다. 이 수치는 위 데이터 분할에 대한 점수다.

## 파일과 해석 주의

- 학습에 사용할 결과 모델: `training_runs/paper_cup_yolo11n_01/weights/best.pt`
- 에포크별 수치: `training_runs/paper_cup_yolo11n_01/results.csv`
- 학습 그래프: `training_runs/paper_cup_yolo11n_01/results.png`
- 전체 출력과 설정: 이 폴더의 `training.log`, `command_and_environment.txt`, 결과 폴더의 `args.yaml`
- 테스트 출력: 이 폴더의 `test_evaluation.log`

두 평가 분할에 학습 이미지와 같은 장면이나 그 변형이 들어갔을 가능성이 있으므로 위 점수는 독립적인 실물 성능을 보장하지 않는다. 실제 사용할 흰 종이컵과 LIMO 카메라로 새로운 배경·조명·거리에서 촬영한 이미지 및 영상으로 따로 시험해야 한다. 학습된 모델은 이미지 속 박스를 찾으며, 실제 파지용 3D 좌표를 자동으로 제공하지는 않는다.
