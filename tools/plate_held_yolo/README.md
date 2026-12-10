# 쥔 접시 YOLO (12/05~12/10) 도구

설명과 결과는 `docs/status/2026-12-10-plate-held-yolo.md`. 모델 파일 (`.pt`) 과 학습 이미지는 저장소에 없다.

| 파일 | 내용 |
|---|---|
| `DEPLOY_REQUEST_1210.md` | LIMO 손목 노드의 접시 모델 교체 요청서 (바꿀 곳, 영향 범위, 확인 순서, 되돌리기) |
| `eval_held_frames.py` | LIMO 사진을 접시 YOLO 여러 개로 재서 나란히 비교 (읽기 전용, LIMO 와 같은 쥠 규칙: conf ≥ 0.25 이고 가장 큰 상자가 화면 12 % 이상). 노트북 CPU 로 돈다 |
| `test_plate_held_newmodel.sh` | **팔이 움직인다.** 접시 집기 1회 → 쥠 확인 프레임·스캔·접근 시작 사진을 LIMO 에서 읽기만 해서 가져옴 → 세 모델로 비교. `PRECHECK_ONLY=1` (팔 안 움직임), `ANALYZE_ONLY=<폴더> RID=<id>` (분석만) 모드가 있다 |
| `retrain/` | 학습용 PC 에 보낸 재학습 패키지의 스크립트와 요청서 (기록용, 경로는 당시 환경 기준) |

## 의존 (저장소 밖)
- `~/limo_run/test_pick.sh` (접시 집기 시험, 팔을 먼저 올림). 이 저장소에는 없다.
- `eval_held_frames.py` 는 ultralytics 를 `~/limo_run/ulib` (`pip --target` 설치본, venv 는 안 건드림) 에서, 모델을 `~/limo_run/models/` (11/18, 1차, 2차) 에서 찾는다. `--models 이름=경로 ...` 로 바꿀 수 있다.
- LIMO 접속은 `tailscale ssh` (스크립트 안 주소).

## 재학습 (`retrain/`)
| 파일 | 내용 |
|---|---|
| `REQUEST_1207.md` | 2차 재학습 요청서 (규칙·단계·합격 기준 1~5) |
| `merge_addon.py` | 기존 세트에 추가 세트를 합침 (`--apply` 전에는 점검만) |
| `train_plate_held.py` | 11/18 과 같은 설정으로 학습 |
| `eval_plate_held.py` | 묶음 A~H 평가와 합격 판정 (G, H 는 참고) |
| `make_bright_v2.py` 외 | 추가 세트 만들기 (밝은 사본, 라벨 도구). 라벨은 림 가장자리 RANSAC 자동 + 눈 확인 |
