# 접시 모델 2종 저장소 반영 (2026-11-21)

다른 Ubuntu PC와 LIMO에서 시험할 수 있게, 로컬 학습 결과 중 접시 모델 두 개를 저장소에 올렸다.

## 올린 것

| 모델 | 위치 | 크기 | 비고 |
| --- | --- | ---: | --- |
| 접시 탐지 YOLO11n (11/19) | `table_setting_ws/src/ts_perception/models/plate_yolo11n_100e_best.pt` | 5.3 MB | 단일 클래스(class 0). SHA256 `d515ab69…cdb915` |
| 접시 목표 표시 ACT (11/20) | `table_setting_ws/src/ts_imitation/models/plate_target_act_35x20k/` | 약 197 MB | `model.safetensors`만 Git LFS. SHA256 `c3ac6bec…22cb31` |
| ACT 로드 점검 | `table_setting_ws/src/ts_imitation/scripts/check_act_model.py` | | 가짜 입력으로 로드·추론만 확인, 로봇 미사용 |

각 모델 폴더의 README에 학습 조건, 데이터 구성, 검증 수치, 한계를 적었다.

## 결과 요약

- YOLO: 검증 61장(촬영 회차 분리) 정밀도 97.8%, 재현율 100%, mAP50 98.6%, mAP50-95 93.7%.
- ACT: 학습 35개·시험 4개 영상, 20,000스텝. 시험 4개 다음 명령 MAE 0.054 rad, 1초 앞 평균 0.076 rad.
- 두 수치 모두 오프라인 평가다. 실물 LIMO 탐지율, 집기 성공률, 왼쪽 접시 선택 성공률은 측정하지 않았다.

## 결정과 한계

- GitHub 단일 파일 100MB 제한 때문에 ACT 가중치만 Git LFS로 올렸다. 저장소에 `.gitattributes`가 새로 생긴다. 이 저장소는 이전에 LFS를 쓰지 않았으므로 팀과 합의가 필요하다. LFS가 없는 환경에서 clone하면 `model.safetensors`가 포인터 파일로만 남으므로 `git lfs pull`이 필요하다.
- ACT 모델은 **TEST_ONLY**다. 목표 표시가 끊긴 영상이 학습 35개 중 17개 포함돼 있고, 집기 성공을 개별 확정하지 않았다.
- 학습 때 입력은 목표 접시에 초록 박스가 그려진 영상이었다. **실시간으로 같은 표시를 넣는 노드가 아직 없다.** 표시 없이 원본 카메라 영상을 넣으면 학습과 입력이 달라져 목표를 구분할 수 없다.
- ACT 영상 입력 키는 `observation.images.camera1`이다.
- 기존 `act_client.py`와 이 모델의 호환, ROS 2 실제 카메라에서의 YOLO 동작, Jetson에서의 속도는 확인하지 않았다.
- 실물 시험은 권혁신 입회, `DRY_RUN` → 6초 → 전체 순서로만 한다. OMX 어깨(ID12) 과부하 증상이 있었으므로 팔을 편 채 오래 두지 않는다.

## 다음 확인

1. 실시간 목표 표시기(YOLO로 왼쪽 접시 선택 → 같은 개체 추적 → 학습과 같은 종료 조건) 구현.
2. 표시가 끊긴 학습 영상 17개와 시험 영상 2개를 검수해 새 데이터 버전으로 재학습.
3. 접시+컵 혼합 장면의 독립 시험 영상 확보.
