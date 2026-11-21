# 접시 목표 표시 ACT 모델 (2026-11-20, 시험용)

> **TEST_ONLY — 처리 경로 시험용 모델이다. 실물 적용 준비가 끝난 모델이 아니다.**
> 로봇에 정책을 보내 폐루프로 돌려 본 적이 없다. 아래 "실물 LIMO 시험 전 반드시 읽을 것"을 먼저 본다.

접시 1개, 접시 2개(화면 왼쪽 접시 집기), 접시 2개+컵 장면의 시범으로 학습한 OMX-F용 ACT 정책이다.
목표 접시에만 **초록 박스·중심점 표시가 들어간 영상**을 입력으로 받아, 집기→들기→이동 자세까지의 관절 명령을 낸다.

## 파일

이 폴더 전체가 LeRobot `pretrained_model`이다. **`model.safetensors` 하나만 가져가면 쓸 수 없다.**
전처리·후처리 설정과 정규화 통계가 같이 있어야 한다.

| 파일 | 설명 |
| --- | --- |
| `model.safetensors` | 가중치 약 197 MB. **Git LFS**로 저장돼 있다. |
| `config.json` | 정책 구조(ACT, ResNet18 백본, chunk 100) |
| `policy_preprocessor*`, `policy_postprocessor*` | 입력 정규화·출력 역정규화 |
| `train_config.json` | 학습 설정 기록. 안의 Windows 경로는 학습 PC의 기록일 뿐이며 로드에는 쓰이지 않는다. |

```bash
sha256sum model.safetensors
# 기대값: c3ac6becbae82db1e0aaba9593aebb390900f8fb20d02a692cba7c88de22cb31
```

## 입출력 형식 (config.json 기준)

| | 키 | 모양 |
| --- | --- | --- |
| 입력 영상 | `observation.images.camera1` | 3×480×640, RGB, 0~1 |
| 입력 상태 | `observation.state` | 6 (joint1~joint5, gripper_joint_1, 팔로워 실제 각도, rad) |
| 출력 | `action` | 6, chunk_size 100 (리더 목표 명령에 해당) |

영상 키가 `camera1`이다. 다른 문서의 `observation.images.wrist`가 아니다.
`scripts/act_server.py`는 `input_features`에서 'image'가 들어간 키를 자동으로 찾아 쓰므로 이 점은 맞는다.

## 학습 요약

- 학습 35개 영상(20,767프레임), 시험 4개(2,403프레임). 접시 1개 15+2, 접시 2개 왼쪽 18+2, 접시+컵 섞임 2+0(학습+시험).
- ACT 20,000스텝, batch 8, LeRobot 0.7.0, RTX 5070 Ti. 마지막 학습 손실 0.073(정규화 공간 값, 성공률 아님).
- 시험 영상 4개 오프라인 오차: 바로 다음 명령 MAE 0.054 rad, 1초 앞까지 평균 0.076 rad. 현재 자세 유지 기준 약 0.082 rad보다 작다.
- 오프라인 오차는 **녹화된 사람 시범의 프레임을 넣고 녹화 명령과 비교한 값**이다. 접시를 쥐는지, 왼쪽 접시를 고르는지, 안전하게 이동 자세를 유지하는지는 검증하지 않았다.
- 학습 35개 중 18개, 시험 4개 중 2개만 목표 표시가 의도한 종료 지점까지 안정적으로 이어졌다. 나머지는 추적이 끊겨 표시가 사라진다. 집기 성공도 사람이 개별 확정하지 않았다.
- 자세한 기록: `docs/status/2026-11-21-plate-models.md`

## 다른 Ubuntu PC에서 로드 확인 (로봇 불필요)

```bash
git clone https://github.com/innomvation/robot-programming-team-project.git
cd robot-programming-team-project
git checkout feature/plate-act-yolo-models
git lfs install && git lfs pull          # LFS가 없으면 model.safetensors가 133바이트 포인터 파일로 남는다
sha256sum table_setting_ws/src/ts_imitation/models/plate_target_act_35x20k/model.safetensors

# 환경: Python 3.12, lerobot 0.7.0 (학습 PC 기준 torch 2.11.0+cu128)
pip install 'lerobot[dataset,training]==0.7.0'

python3 table_setting_ws/src/ts_imitation/scripts/check_act_model.py \
  table_setting_ws/src/ts_imitation/models/plate_target_act_35x20k --device cuda   # GPU 없으면 cpu
```

- 가짜 입력(회색 영상, 관절 0)으로 한 번 추론하고 입력 키, 출력 모양 `(1, 100, 6)`, 값 범위를 출력한다. 로드·추론 경로만 확인한다.
- 이 PC(Windows, RTX 5070 Ti)에서는 위 스크립트가 정상 동작했다(첫 호출 약 413 ms). 다른 Ubuntu/ROS 2 환경에서의 동작은 아직 확인하지 않았다.
- 첫 실행 때 torchvision이 ResNet18 ImageNet 가중치를 내려받으려 할 수 있다. 인터넷이 없으면 캐시를 미리 준비한다(미확인).

## 실물 LIMO 시험 전 반드시 읽을 것

1. **실시간 목표 표시기가 아직 없다.** 이 모델은 목표 접시에 초록 박스·중심점이 그려진 영상으로 학습했다.
   저장소에는 녹화 후 영상을 정제하는 `scripts/curate_target_episode.py`만 있고, 실시간 카메라 영상에
   같은 표시를 넣는 노드는 없다. 표시 없는 원본 카메라 영상을 그대로 넣으면 학습 때와 입력이 달라지고,
   어느 접시를 집을지 모델이 알 수 없다. 표시 규칙(YOLO로 왼쪽 접시 선택, 박스 폭 40~50% 이상 3프레임 지속 시 표시 종료)도 실시간 쪽에서 같게 맞춰야 한다.
2. **폐루프 시험 이력이 없다.** 오프라인 MAE만 있고 로봇이 이 정책으로 움직인 적이 없다.
   기존 `act_client.py`가 이 모델의 입력(`camera1`, 표시가 들어간 영상)과 맞는지도 확인하지 않았다.
3. **TEST_ONLY 데이터로 학습했다.** 목표 표시가 끊긴 영상이 학습 35개 중 17개 포함돼 있다. 이 모델의 실물 성공률은 알 수 없다.
4. **안전 절차를 지킨다.** 권혁신 입회 아래, 같은 배치에서 시작 영상·관절 상태를 확인한 뒤
   `DRY_RUN`(명령만 출력) → 6초 제한 실행 → 전체 실행 순서로만 진행한다. 서버 응답 1초 없음, 카메라 0.3초 지연,
   팔 상태 0.2초 지연 등 `act_client.py`의 안전 중단 규칙을 끄지 않는다.
5. **OMX 어깨(ID12)** 에 과부하 증상(빨간 LED, 힘 빠짐)이 보고된 적이 있다. 팔을 편 채 오래 두지 않고 접힌 자세를 우선한다.
6. 시작 자세가 학습 시범의 범위와 영상 시점 안인지 확인한다. 식기함 윗면 16cm, LIMO 바퀴 5cm 간격 등 시범 배치와 맞춘다.
