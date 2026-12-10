# 접시 YOLO 교체 요청 — 쥔 접시 인식 (2026-12-10)

LIMO 손목 노드의 접시 모델을 새 모델 1개로 바꿔 달라는 요청입니다. **아직 LIMO 에는 아무것도 바꾸지 않았습니다** (읽기만 했습니다).

## 1. 왜 바꾸나

- ACT 실행기가 접시를 쥐고 든 뒤 손목 노드 `held_check` 로 "쥠" 을 확인합니다 (접시는 그리퍼 값으로 쥠을 모르기 때문).
- 지금 LIMO 의 접시 모델 `white_disposable_plate_wrist_1118.pt` 는 **쥔 접시를 못 봅니다** (11/18 학습 때 쥔 장면을 안 넣었음). 그래서 "빈손" 으로 판정 → 실행기가 그리퍼를 열고 접어서 **접시가 떨어집니다.**
- 실물 4번 중 4번 같은 실패 (12/05 ×2, 12/07, 12/10). 12/10 쥠 확인 프레임에서 기존 모델 conf 0.00.

## 2. 바꿀 것

1. **모델 파일 1개 추가**: `model/white_disposable_plate_wrist_1207_held.pt` → LIMO 컨테이너 `physical_ai_server` 의 `/tmp/wy_yolo/models/`
   - sha256 `7a1fcb58b7b06d01d59fe79eb0fe803334a202de166917241859d3cceac338ed`
   - 같은 클래스 (0번 `white_disposable_plate`), YOLO11n, 학습 설정은 11/18 과 같음 (ultralytics 8.4.192 로 학습, LIMO 의 8.4.215 에서 노트북 CPU 로 불러와 확인).
2. **코드 한 줄**: `/root/ts_vision/scripts/wrist_vision_node.py:51`
   `'plate': ('white_disposable_plate_wrist_1118.pt', 640),`
   → 다른 물체처럼 환경변수로 (기본값은 지금 파일 그대로 두면 되돌리기가 쉽습니다):
   `'plate': (os.environ.get('WV_PLATE_MODEL', 'white_disposable_plate_wrist_1118.pt'), 640),`
   그리고 `WV_PLATE_MODEL=white_disposable_plate_wrist_1207_held.pt` 로 노드를 다시 시작.
3. **손목 노드 재시작** (지금은 PID 180, `/opt/venv/bin/python -u /root/ts_vision/scripts/wrist_vision_node.py`). 저장소 `tools/limo_patches/README.md` 에 적힌 방법대로: `wrist_vision.sh stop` → `WV_PLATE_MODEL=white_disposable_plate_wrist_1207_held.pt WV_DEV=/dev/video2 RB_DOMAIN=53 wrist_vision.sh start`. **`deploy_wrist_vision.sh` 는 쓰지 말 것** (저장소의 오래된 파일로 LIMO 파일을 덮어씀).

### 영향 범위 (중요)
노드는 `'plate'` 모델을 **하나만** 올립니다 (Orin Nano 메모리 때문에 물체마다 갈아 끼움). 그래서 쥠 확인만 새 모델로 하고 나머지는 옛 모델로 두려면 모델을 번갈아 올려야 해서 권하지 않습니다. **교체하면 접시 스캔·접근·식기 목록 표시 (`ObjectMarkers`) 에도 새 모델이 쓰입니다.**

## 3. 확인한 것

| 확인 | 결과 |
|---|---|
| 트레이너 평가 (시험 세트 A) | 검출 72/73·오탐 0/42, 기존 모델과 같음 |
| 쥔 접시 검증 27장 | 27/27 (기존 모델 8/27) |
| 노트북 CPU 로 평가를 직접 다시 돌림 | README 수치와 전부 일치 |
| **LIMO 12/10 실물 쥠 확인 프레임 (학습에 안 씀, 밝기 V 71)** | **새 모델 0.84·화면 54 % → 쥠** (기존 0.00, 1차 모델 0.55) |
| LIMO 12/05 어두운 쥠 2장 (학습에 안 씀) | 0.86 / 0.80 (기존 0.01 / 0.02) |
| LIMO 스캔·접근 시작 사진 14장 + 12/10 3장 (접시 찾기) | 모두 접시 0.76~0.92 (스캔 기준 0.5 이상) |

그림: `evidence/` (`held_compare_1210_new_pick.jpg` 등, 열 순서 = 기존 1118 / 새 / 1차 모델).

## 4. 확인 못 한 것 / 위험

- **밝은 조건**: 12/07 에는 쥠 확인 프레임 밝기가 V 159 (12/05 약 62, 12/10 71) 였고 그때 1차 모델은 0.14 로 놓쳤습니다. 새 모델은 그 프레임 (+변형 8장) 을 **학습에 썼기 때문에** 0.82 가 나오는 건 일반화 증거가 아닙니다. 새로 집은 밝은 프레임에서는 시험하지 못했습니다. 방 조명은 12/07 과 같다고 하니 **카메라 노출이 바뀐 것으로 의심** (추정). 노출이 왜 바뀌는지 같이 봐 주시면 좋겠습니다.
- **LIMO GPU 에서 새 모델 추론은 안 해 봄** (노트북 CPU 에서만). 노드는 `half=True, device=0` 로 부르는데 같은 구조라 문제 가능성은 낮지만 시험 전까지는 모릅니다.
- **오탐·conf 변화** (노트북, 실물 사진): 쥔 컵 사진에서 접시로 0.38 (화면 72 %) 오탐 1건 (스캔 기준 0.5 미만), 접시 근접 사진 (모델 시작 자세) 은 기존 0.80~0.88 에서 0.15~0.27 로 낮아짐. 접시는 접근 끝에 YOLO 를 안 쓰고 (`refine False`) 스캔 단계는 0.5 기준이라 지금 흐름에는 영향 없어 보이지만 **확실하지 않습니다.**
- 12/02 패치 (`object_markers_plate_in_cup`, 접시 상자의 80 % 이상이 방금 찍은 컵 상자 안이면 버림) 가 새 모델의 컵 오탐 (0.38) 에도 걸릴지는 모릅니다. 위 컵 오탐은 쥔 컵 사진이라 스캔의 엎은 컵과는 다른 장면입니다.
- 식기 목록 표시 (`ObjectMarkers`), 같은 클래스라 쥔 접시가 식기함 접시 찾기를 방해하는지는 **확인 못 했습니다.**
- 쥠으로 판정된 뒤 이어지는 단계 (운반·놓기) 는 이번 시험들이 모두 쥠 확인에서 막혀 실물로 못 봤습니다. 쥠 판정이 되면 **접시를 쥔 채 운반 자세로 서 있습니다** (손으로 받치고 `bash ~/limo_run/reset.sh`).
- 모델 폴더 `/tmp/wy_yolo` 는 컨테이너 안 `/tmp` 라 컨테이너를 새로 만들면 사라집니다 (원본 백업: 호스트 `~/ts_models/wy_yolo_backup_1118`). 새 모델도 같은 곳에 백업이 필요합니다.

## 5. 적용 뒤 확인 순서

1. (팔 안 움직임) 노드 로그에서 새 모델이 올라오는지, `plate` 스캔 사진에서 접시가 잡히는지 확인.
2. (팔 움직임, 허락 후) `bash ~/limo_run/test_plate_held_newmodel.sh` 를 다시: `cam_held.held` 가 **True** 이고 접시를 쥔 채 서 있는지. 이 스크립트는 같은 사진을 세 모델로 다시 재서 비교도 해 줍니다.
3. 쥠 확인 프레임의 밝기 V 와 판정을 **매번 기록** (`/tmp/ts_vision/<rid>_held*.jpg`). V 130 이상에서 "빈손" 이 나오면 알려 주세요.

## 6. 되돌리기

`WV_PLATE_MODEL` 을 지우고 (또는 1118 파일명으로) 노드 재시작. 기존 파일은 지우지 않으니 바로 돌아갑니다. 임시로 쥠 확인만 끄려면 실행기 환경변수 `ACT_CAM_HELD=0` (실행기 재시작 필요, 요청별 옵션은 없음; 쥠 판단이 아예 없어짐).

## 7. 파일

- `model/white_disposable_plate_wrist_1207_held.pt` — 새 모델
- `evidence/` — 비교 그림, 트레이너 평가 (`eval_after_trainer.md`)
- 재학습 요청·결과: `~/Downloads/plate_yolo_retrain_request_1207`, `~/Downloads/plate_held_1207_result`
