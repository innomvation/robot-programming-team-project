# 일회용 접시 탐지 모델 학습 기록 — 2026-11-10

## 요청과 이번 실행의 범위

기존 양성 이미지 303장과 음성 이미지 약 400장으로 객체 탐지 모델을 학습하고 ROS 2 인식 노드를 작성한다. 추가 이미지 수집은 중단된 상태를 유지한다. 학습은 기존 종이컵 모델과 동일한 계열인 YOLO11n 사전학습 가중치에서 시작하는 단일 실행이다. 젓가락/종이컵 모델을 재학습하거나 의자·식탁 모델을 대체하지 않는다.

## 데이터가 실제로 의미하는 것

클래스 ID 0의 이름은 `white_disposable_plate`다. 양성 303장 중 원본 장면은 203개, 이전 작업에서 만든 증강본은 100장이다. 299장에는 이전 데이터 구축 스크립트의 색상 보정이 적용돼 있다. 일회용 접시 출처를 유지했지만 종이·폼·칸막이 접시 등도 포함돼 있다. **흰색 플라스틱 접시만 엄격히 구별하는 데이터셋으로 해석하면 안 된다.**

이전 답변에서 “라벨 완료 303장”이라고 보고한 것은 라벨 파일이 있다는 뜻이었다. 메타데이터상 303장 전부 `YOLO-World draft` 자동 라벨이다. 수작업 박스 교정이 끝난 정답이라는 의미가 아니다. 이번에는 사용자가 지정한 이 303장을 그대로 사용하며, 형식·좌표·짝맞춤을 검사한다. 그 결과가 좋아도 자동 라벨의 시각적 오류가 없어졌다는 뜻은 아니다.

일반 접시 출처의 이미지 197장과 라벨은 앞선 작업에서 `quarantine_non_disposable_positives`로 이동·보관했다. 이번 학습은 그 폴더를 읽지 않는다. 음성은 객체가 없는 이미지로 빈 TXT를 사용하며, `negative`라는 별도 클래스를 만들지 않는다.

## 파일 위치

```text
C:\Users\User\Desktop\RobotProgramming_project\dish\
  prepare_plate_training.py
  train_plate.py
  check_plate_node.py
  plate_training_dataset_303pos_400neg_v1\
    data.yaml
    manifest.csv
    audit_report.json
    images\train, valid, test
    labels\train, valid, test
  training_records\plate_yolo11n_01\
    train_plate_executed.py
    command_and_environment.json
    training.log
    status.json
    node_checks.json
    summary.json                         # 학습/평가 완료 시 생성
    test_metrics.json                    # 최종 시험 완료 시 생성
    negative_test_predictions_conf_0.5.json
  training_runs\plate_yolo11n_01\
    args.yaml
    results.csv
    results.png
    weights\best.pt
    weights\last.pt
  training_runs\plate_yolo11n_01_test\    # 최종 시험 그림
  training_runs\plate_yolo11n_01_preview\ # 실제 참고 사진/시험 사진 예측
  codes\
    yolo_plate.py
    README.md
    models\white_disposable_plate_best.pt
```

## 1. 환경 확인

기존 `table-yolo` Conda 환경을 사용한다. 실제 확인한 환경은 Python 실행 파일 `C:\Users\User\anaconda3\envs\table-yolo\python.exe`, PyTorch `2.11.0+cu128`, Ultralytics `8.4.192`, CUDA `12.8`, GPU `NVIDIA GeForce RTX 5070 Ti`다. 정확한 Python·라이브러리·가중치 해시는 `command_and_environment.json`에 기록된다.

확인에 사용한 명령:

```powershell
nvidia-smi
& 'C:\Users\User\anaconda3\envs\table-yolo\python.exe' -c "import torch, ultralytics, inspect; from ultralytics.engine.model import Model; print('torch',torch.__version__,'ultralytics',ultralytics.__version__,'cuda',torch.cuda.is_available()); print('cuda_version',torch.version.cuda); print('model_root',inspect.getfile(Model)); print('gpu',torch.cuda.get_device_name(0)); print('mem',torch.cuda.mem_get_info()); print('test', (torch.ones(4,device='cuda')*2).tolist())"
```

## 2. 학습용 복사본 구성과 검사

실행 명령:

```powershell
& 'C:\Users\User\anaconda3\envs\table-yolo\python.exe' 'C:\Users\User\Desktop\RobotProgramming_project\dish\prepare_plate_training.py'
```

정확한 구현은 `prepare_plate_training.py`에 저장돼 있다. 원본 데이터셋의 양성 303장을 전부 복사하고 음성은 출처 비율을 유지하며 `seed=20261110`으로 400장을 선택한다. 원본과 증강본을 함께 둔 기존 세트 구분을 유지한다.

| 세트 | 양성 | 음성 | 전체 | 라벨 상자 |
| --- | ---: | ---: | ---: | ---: |
| train | 240 | 320 | 560 | 382 |
| valid | 36 | 40 | 76 | 52 |
| test | 27 | 40 | 67 | 37 |
| 전체 | 303 | 400 | 703 | 471 |

각 이미지가 열리는지, 이미지와 TXT가 짝맞는지, 양성 TXT는 비어 있지 않은지, 음성 TXT는 비어 있는지, 클래스가 0인지, 좌표가 정규화 범위에 들어가는지, 이미지 SHA256이 목록과 일치하는지 검사했다. 같은 `source_group + source_ref` 또는 동일 파일 해시가 세트 사이에 중복되는 경우는 0이다. 비슷한 상품 사진·같은 촬영 환경까지 완전히 독립이라는 보장은 없으므로 실물 성능은 별도 시험해야 한다.

`data.yaml`:

```yaml
path: C:/Users/User/Desktop/RobotProgramming_project/dish/plate_training_dataset_303pos_400neg_v1
train: images/train
val: images/valid
test: images/test
names:
  0: white_disposable_plate
```

## 3. 학습 실행

실제 실행 명령:

```powershell
& 'C:\Users\User\anaconda3\envs\table-yolo\python.exe' 'C:\Users\User\Desktop\RobotProgramming_project\dish\train_plate.py'
```

실행한 Python 코드 전체는 `train_plate.py`와 실행 시 복사한 `training_records\plate_yolo11n_01\train_plate_executed.py`에 저장돼 있다. 기존 이름의 실행 결과가 있으면 덮어쓰지 않고 중단한다.

사전학습 파일:

```text
C:\Users\User\Desktop\RobotProgramming_project\chopsticks\chopsticks_detection_training_v1\pretrained_yolo11n.pt
```

호출의 핵심은 다음과 같다. 실제 경로·설정의 최종 기록은 `args.yaml`과 `command_and_environment.json`이 기준이다.

```python
model = YOLO(str(PRETRAINED))
model.train(
    data=str(DATA), epochs=100, imgsz=640, batch=4, device=0,
    workers=0, seed=20261110, deterministic=True, patience=20,
    amp=True, plots=True, cache=False,
    project=str(ROOT / 'training_runs'),
    name='plate_yolo11n_01', exist_ok=False,
)
```

| 설정 | 의미 |
| --- | --- |
| YOLO11n | 사전학습된 가벼운 탐지 모델에서 시작 |
| epochs=100 | 학습 데이터 전체를 최대 100회 반복 |
| imgsz=640 | 비율을 보존한 리사이즈/패딩으로 학습 입력 구성 |
| batch=4 | 한 번에 4장의 데이터를 처리해 GPU 메모리 사용 제한 |
| device=0 | 첫 번째 NVIDIA GPU 사용 |
| workers=0 | Windows에서 별도 데이터 로더 프로세스 생성 최소화 |
| seed=20261110 | 무작위 순서와 데이터 변형의 시드 기록 |
| deterministic=True | 가능한 연산에서 재현성을 우선 |
| patience=20 | 검증 성능 개선이 20에폭 동안 없으면 조기 종료 |
| amp=True | 혼합 정밀도 사용 |
| plots=True | 손실·성능 곡선 및 검증 그림 저장 |
| cache=False | 이미지 전체를 RAM에 올리지 않음 |

CPU 스레드는 2개, interop 스레드는 1개로 제한한다. 기하/색상 증강과 optimizer 등의 추가 기본값은 설치 버전의 `args.yaml`에 전부 남는다. 학습 중 stdout/stderr는 `training.log`에 저장하고, 각 에폭의 최근 지표는 `status.json`에 기록한다. `results.csv`에는 에폭별 수치가 누적된다.

설치된 Ultralytics가 AMP 정밀도 검사 용도로 `yolo26n.pt`를 일회성으로 다운로드했다. 로그에 실제 학습용으로 사용하지 않는다고 표시돼 있으며, 이번 학습의 시작 가중치는 지정한 `pretrained_yolo11n.pt`다. 이미지 접근이 느리다는 라이브러리 경고가 있었으나 로컬 데이터로 학습을 정상 완료했다. 학습/검증 데이터 검사에서 손상 파일은 0개였다.

학습의 순서는 이미지/라벨 읽기 → 배치별 이미지 변형 → 예측 → 정답 박스와 오차 계산 → 역전파로 가중치 수정 → 한 에폭 종료 → valid 세트로 성능 평가다. valid 평가를 기준으로 `best.pt`를 저장한다. test 세트는 이 최적 모델이 정해진 뒤 평가한다.

## 4. 완료 후 평가와 배포 파일

`train_plate.py`가 다음 과정을 자동 실행한다.

1. `best.pt`를 다시 열어 `detect` 모델 및 `{0: 'white_disposable_plate'}`를 확인한다.
2. test 67장으로 Precision, Recall, mAP50, mAP50-95를 계산하고 `test_metrics.json`에 기록한다.
3. 사용자의 참고 사진과 시험 양성 10장의 예측 영상/상자 TXT를 preview 폴더에 저장한다. 참고 사진은 학습에 포함됐으므로 독립적인 성능 증거로 해석하지 않는다.
4. 시험 음성 40장에서 `confidence=0.5`일 때 이미지별 오탐 수를 따로 기록한다.
5. 최적 모델을 `codes\models\white_disposable_plate_best.pt`로 복사하고 SHA256을 저장한다.
6. 실제 완료 에폭·소요 시간·최종 지표를 `summary.json`에 저장한다.

Precision은 출력한 탐지 중 정답의 비율, Recall은 정답 중 찾아낸 비율이다. mAP50은 IoU 0.5에서의 평균 정밀도이며, mAP50-95는 더 엄격한 여러 IoU 기준의 평균이다. 이 값은 해당 데이터와 자동 라벨에 대한 결과이며 새로운 LIMO 영상의 보장된 성공률이 아니다.

## 5. 인식 노드

`codes\yolo_plate.py`는 기존 종이컵 노드의 카메라 구독 → YOLO 추론 → 박스 영상 발행 구조를 따른다. 노드 이름은 `plate_detector`다. 출력은 `/perception/plate/annotated` 및 `/perception/plate/detections`이며, 의자·식탁/젓가락/종이컵 노드와 별도로 실행한다.

`detections`는 `std_msgs/String` 안의 JSON으로 시각·프레임 ID·이미지 크기·클래스·신뢰도·픽셀 박스·픽셀 중심을 전달한다. 3D 위치나 집기 동작은 포함하지 않는다. 모델 경로·토픽·confidence·입력 크기·장치를 ROS 파라미터로 변경할 수 있다.

실행 방법은 `codes\README.md`를 참고한다. Python 구문과 JSON 변환 검사는 다음 명령으로 실행한다.

```powershell
& 'C:\Users\User\anaconda3\envs\table-yolo\python.exe' 'C:\Users\User\Desktop\RobotProgramming_project\dish\check_plate_node.py'
```

Windows 학습 환경에는 ROS 2가 없으므로 이 검사를 ROS 카메라 구독/발행 통합 시험으로 표현하지 않는다. 실물 Ubuntu/LIMO에서 실제 입력 토픽과 추론 속도를 확인해야 한다.

## 최종 결과

학습은 2026-11-10 01:30:03(KST)에 시작해 모델 복사 및 시험을 포함한 실행을 02:13:27에 완료했다. 학습 호출 소요 시간은 약 43분 18초다. `results.csv` 기준 **100에폭**을 완료했고 최적 에폭도 100이다. 조기 종료 없이 지정한 최대 에폭까지 진행했다. 실제 학습에 사용한 코드 원본은 `train_plate_executed.py`에 보존돼 있다.

| 지표 | best 검증(valid) | 최종 시험(test) |
| --- | ---: | ---: |
| Precision | 96.09% | 97.36% |
| Recall | 100.00% | 99.71% |
| mAP50 | 99.07% | 99.08% |
| mAP50-95 | 96.14% | 92.50% |

시험 데이터는 양성 27장과 음성 40장, 정답 박스 37개다. 시험 음성 40장에서 confidence 0.5를 넘는 탐지는 0장이었다. 이것은 이 40장에 대한 결과이며 모든 음성 이미지에서 오탐이 없다는 의미가 아니다.

배포 모델 크기는 5,501,914 bytes(약 5.25 MiB)이며 SHA256은 다음과 같다.

```text
91e7ceba930bcfcd04d9af27740614216a67aecaba62653a76486fcebf9b99fb
```

복사한 모델과 `weights/best.pt`의 해시 일치, 모델 종류/클래스, 실제 CPU 추론, 노드의 JSON 변환을 확인했다. 사용자의 참고 사진 1.jpg에서는 1개 박스, 2.jpg에서는 8개 박스가 출력됐다. **8개 박스가 곧 접시 8장이라는 뜻은 아니다.** 겹친 접시 사진에서 넓은 묶음 박스와 개별 박스가 동시에 나타났고, 상단의 접시 외 물체로 의심되는 영역에도 추가 박스가 보였다. 단일 접시 박스는 대상을 잘 감쌌다. 이 사진들은 학습에 포함됐기 때문에 독립적인 실물 성능 검증 자료가 아니다. 추가 학습은 실행하지 않았다.

추가 확인 명령과 구현:

```powershell
& 'C:\Users\User\anaconda3\envs\table-yolo\python.exe' 'C:\Users\User\Desktop\RobotProgramming_project\dish\verify_plate_artifacts.py'
```

정확한 확인 코드는 `verify_plate_artifacts.py`, 결과는 `node_checks.json` 및 `node_payload_examples_real_cpu.json`에 있다. ROS 2 런타임/실제 카메라 토픽/LIMO 실물 시험은 이 Windows 환경에서 수행하지 않았다.

기록 표시 수정: Ultralytics가 학습 후 최종 검증에서도 동일한 콜백을 호출해 터미널에 `EPOCH 101/100`이 한 번 표시됐다. 실제 학습 이력은 100행이며 101회 학습한 것이 아니다. 완료 상태의 `epoch`을 100으로 바로잡았고 재실행용 `train_plate.py`에는 최종 검증을 별도 구분하는 수정도 반영했다. 당시 실행 코드 사본·가중치·원시 학습 이력은 그대로 보존했다.
