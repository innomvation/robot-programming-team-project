# 몸통 카메라로 식기함·식탁 알아보기 (`furniture_cam`)

**결론:** LIMO 몸통 카메라(RGB + 깊이)로 식기함·식탁·헷갈리는 물건을 마커 없이 알아보는 노드 `scripts/furniture_cam.py` 를 만들었다.
깊이 기하(변 길이·진짜 끝·다리·위 물건)와 Webots 자동 촬영 사진으로 학습한 YOLO 를 합쳐 `/ts/furniture/camera_detections` 에 JSON 으로 낸다.
라이다를 대신하지 않고, 라이다로 애매한 경우(긴 변 60 ≈ 61, 다리가 안 보임)에 표를 보태는 **추가 단서**다.
시뮬에서만 확인했고, 실물 숫자는 아직 없다 (아래 "한계").

## 왜 이렇게 만들었나 (확인한 사실)
- 몸통 카메라 높이는 바닥에서 **약 0.175 m** (시뮬 LimoOmx: base_link 0.145 + 0.03). 11/19 실물 깊이 한 장에서 바닥 평면을 맞추면 약 0.19 m, 아래로 약 3.8° 기울어 있었다 (한 장뿐이라 확인 필요).
- 식기함 윗면 0.167 m, 식탁 0.162 m → 윗면은 카메라와 거의 같은 높이라 **윗면 평면은 몇 줄밖에 안 보인다.** 그래서 깊이 기하는 윗면 대신 "윗면 높이 띠(0.115~0.185 m)" 의 점 = 판의 앞 옆면을 쓴다.
- 실물 깊이(DaBai)는 검은 판의 양 끝을 잃는다: 같은 사진에서 컬러 폭 165 px 인 판이 깊이에서는 135 px. 그래서 깊이 끝을 컬러 경계로 늘려 본다 (늘린 구간의 깊이가 비어 있을 때만).

## 구성
| 파일 | 하는 일 |
|---|---|
| `scripts/furniture_depth.py` | 깊이 기하 (ROS 없음, numpy + OpenCV). 바닥 평면 다시 맞추기 → 띠 점 덩어리 → 직사각형 방향·변 길이 → 변 끝 검사 → 등록 치수로 확률 |
| `scripts/furniture_cam.py` | ROS 2 노드. 컬러·깊이·camera_info·TF 를 받아 깊이 기하 + YOLO 를 합쳐 JSON 발행 |
| `perception/furniture_cam/sim/` | 학습 사진 자동 촬영 월드·컨트롤러(`run_capture.sh`), 노드 시험 월드·launch·채점(`run_sim_test.sh`) |
| `perception/furniture_cam/train/` | `build_dataset.py`(시뮬 + 실물 묶기), `train.py`, `eval_yolo.py`, `eval_depth.py` |

큰 파일은 git 밖: 데이터·모델은 `~/ts_furniture_data/` (`capture/s*`, `dataset/`, `runs/`, `models/furniture_v1.pt`·`.onnx`).

## 실행
```bash
# 노드 (실물·시뮬 같음). 기본 모델 ~/ts_furniture_data/models/furniture_v1_y8.pt (torch + ultralytics 필요 -> 이 PC 는 ~/lerobot-venv 파이썬).
# .pt 를 못 읽으면 같은 이름 .onnx 를 OpenCV DNN(4.7 이상)으로, 그것도 안 되면 깊이 기하만으로 돈다 (yolo: "off").
source /opt/ros/jazzy/setup.bash
~/lerobot-venv/bin/python table_setting_ws/src/ts_demo/scripts/furniture_cam.py --ros-args -p use_sim_time:=true
python3 table_setting_ws/src/ts_demo/scripts/furniture_cam.py --ros-args -p model:=none   # 깊이 기하만 (시스템 파이썬)
# 시뮬 시험 (시연과 다른 ROS_DOMAIN_ID 78, Webots 포트 1271): LIMO 를 한 바퀴 돌리며 정답과 비교
LAYOUT=0 bash table_setting_ws/src/ts_demo/perception/furniture_cam/sim/run_sim_test.sh
```
매개변수: `color_topic`(/camera/color/image_raw), `depth_topic`(/camera/depth/image_raw), `info_topic`(/camera/color/camera_info),
`compressed`(false, true 면 color_topic + /compressed), `base_frame`(base_link), `target_frames`(['map','odom'] 중 먼저 되는 것),
`model`, `conf`(0.3), `rate`(3 Hz), `floor_z`(-0.145, 바닥 맞추기 시작값), `debug_image`(true: /ts/furniture/camera_debug 를 누가 구독할 때만 그림).
토픽 이름은 시뮬(limo_sensors.py)과 실물이 같다. 깊이는 컬러에 맞춘(aligned) 16UC1 mm 여야 한다 (실물 Orbbec 기본 설정).

## 출력 형식 (`/ts/furniture/camera_detections`, std_msgs/String, JSON)
```json
{"stamp": 12.34, "frame": "base_link", "target_frame": "odom", "yolo": "onnx", "proc_ms": 40.1,
 "floor": {"n": [-0.066, 0.014, 0.998], "d": 0.165, "inliers": 13299},
 "detections": [{
   "id": 0, "cls": "holder", "score": 0.91, "probs": {"holder": 0.91, "table": 0.06, "other": 0.03},
   "source": "both",
   "yolo": {"cls": "holder", "score": 0.88, "bbox": [280, 186, 446, 232]},
   "center": [2.15, -0.20], "center_known": false, "yaw": 1.52,
   "center_target": [..], "yaw_target": .., "faces_target": [..],
   "size": {"a": 0.602, "b": null, "a_bounded": true, "b_bounded": false},
   "faces": [{"p0": [2.0, 0.1], "p1": [2.0, -0.5], "length": 0.602, "ends": ["bounded", "bounded"]}],
   "geom": {"probs": {..}, "sides": [{"length": 0.602, "ends": ["bounded", "bounded"], "bounded": true}, ..],
            "top_h": 0.166, "legs": 2, "solid_low": false, "items_above": 120, "items_h": 0.09, "n_pts": 411, "range": 1.87,
            "pix": [287, 190, 421, 207]}
 }]}
```
- `cls`: holder / table / distractor / **unknown** (가장 큰 확률이 0.7 미만). 러너는 `unknown` 을 "모름" 으로 다루고 `probs` 를 표로 쓴다.
- `source`: both(깊이 + YOLO 짝), depth(깊이만), yolo(YOLO 만: 위치는 상자 아래 가운데를 바닥 평면에 내린 대략값, 크기 없음).
- `size.a/b`: 직사각형 두 축의 보인 길이 (m). `*_bounded=true` 면 그 변의 양 끝이 다 '진짜 끝' 이라 길이를 잰 것, false 면 보인 만큼(이보다 길 수 있음), null 이면 그 축은 안 보임(대개 깊이 방향).
- `faces`: 카메라 쪽 옆면 선분 (base_link). 라이다 직선처럼 주차 기준으로 쓸 수 있다. `ends` 값: bounded(진짜 끝) / clipped(화면·3 m 밖) / occluded(앞 물체에 가려짐) / continues(물체가 더 이어짐) / unknown / unseen.
- `center`: 두 변 다 쟀으면 직사각형 가운데(`center_known=true`). 한 변만 쟀으면 가장 그럴듯한 클래스의 다른 변 길이만큼 카메라 반대쪽으로 민 추정값.
- `yaw`: 직사각형 첫 축(a)의 방향 (base_link, π 주기). `*_target` 은 `target_frame` 으로 바꾼 값 (TF 가 있을 때만).
- `geom.top_h`: 윗면 높이 추정 (바닥 기준). 식기함·식탁 차이(5 mm)는 못 가른다. `legs`: 다리 띠 점 덩어리 수, `solid_low`: 밑이 막힘, `items_above`: 판 위로 솟은 점 수.

## 센서 셋 합치기: 크기 증거가 맞을 때만 인정 (11/23, `scripts/furniture_fusion.py`)
**결론:** YOLO 가 holder/table 이라고 해도 **깊이나 라이다가 잰 크기가 그 클래스와 맞을 때만** 인정한다. 어긋나면 `class: "unknown"` 과 이유.
11/22 의 '확률 곱하기' 는 YOLO 0.9 가 깊이의 '0.45 m 변' 을 뒤집어 90x45 판을 holder 라고 했다 (근본 원인). 이제 크기 어긋남은 YOLO 가 못 뒤집는다.

| 센서 | 맡는 것 | 약점 (다른 센서가 메움) |
|---|---|---|
| YOLO (몸통 컬러) | 무엇처럼 보이나, 식기함↔식탁 고르기, 사진 속 위치 | 크기를 모름 → 깊이·라이다가 막음 |
| 깊이 (몸통 깊이) | 보인 변 길이, 윗면 높이 0.14~0.184 m, **밑이 비었나 (종이컵 다리 사이 빈 곳)** | 검은 판 끝 손실·0.3 m 안 없음 → 라이다·YOLO |
| 라이다 (/scan 0.111 m) | 판 옆면 윤곽 길이, 직각 모서리, 시뮬은 다리 직사각형 (짧은 변 40 vs 61) | 65x61 상자와 식탁을 못 가름 (판 옆면에 걸림), 겉모습 모름 → 깊이 '밑이 막힘'·YOLO |

판정 (`gate`): 어긋남(contra) 하나라도 → unknown. 아니면 가르는 크기(40, 65, 라이다 확정)가 맞으면 strong(인정), 60≈61 처럼 못 가르는 크기만 맞으면 weak(YOLO 가 가르고 신뢰도 x0.85), 크기 증거가 없으면 인정 안 함(`no_size_evidence`).
어긋남: 잰 변이 그 클래스 변보다 3.5 cm 넘게 길거나 8 cm 넘게 짧음(실물 깊이는 짧게 나옴), 보인 길이만으로 이미 너무 김, 윗면 높이가 판 높이 밖, **밑이 바닥까지 막힘 + 다리 없음(상자)**, 라이다가 다른 클래스로 확정.
깊이 덩어리가 YOLO 상자 폭의 70 % 미만만 덮으면 깊이의 '잰 변' 을 최소 길이로만 쓴다 (실물 검은 판에서 조각을 양 끝 잰 변으로 냄, tbl_now 0.289 m).
**색을 쓰지 않는다:** 판정 근거는 크기·윗면 높이·밑의 빈 곳뿐이다. 종이컵 다리 색(파랑·노랑·빨강·흰색·무늬, 식탁·식기함 공용, 아무 때나 바뀜)은 YOLO 학습 증강으로만 다룬다 (아래 "미세 학습").

추가 출력 필드 (검출마다): `class`(= `cls`), `yolo_conf`, `depth_size`{sides, top_h}, `lidar`[{kind, how, sides}], `agree`, `fused_conf`(= `score`), `reason`[], `decided_by`[depth/lidar/yolo], `evidence`{depth, lidar}, `cls_prev`(11/22 방식 결과).
노드 매개변수 추가: `scan_topic`(/scan, '' = 끔), `lidar_x`(0.103), `gate`(true).

**같은 장면 예전 vs 새 판정** (`train/eval_fusion_frames.py`, 시뮬 시험 월드에서 2 장/초 저장한 같은 사진을 두 방식으로):
| 물체 | 예전: holder/table 이라고 한 수 | 새: holder/table 이라고 한 수 |
|---|---|---|
| 90x45 판 (배치 0, 21 검출) | holder 11, table 3 | 0 |
| 61x30 판 (배치 1, 23) | holder 14 | holder 2 (61 변 weak + YOLO) |
| 80x60 판 (배치 1, 30) | holder 6, table 5 | 0 |
| 65x61 막힌 상자 (배치 2, 21) | table 3 | 0 (이유: 밑이 막힘) |
| 60x40 막힌 상자 (배치 2, 25) | table 2 | 0 |
| 진짜 식기함 (배치 0/1/2) | 49/52, 21/23, 47/50 맞음 | 50/52, 23/23, 49/50 |
| 진짜 식탁 (배치 0/1/2) | 12/26, 28/51, 13/27 맞음 (holder 오답 3/8/5) | 24/26, 49/51, 25/27 (오답 0) |
라이다 없이 깊이만으로 gate 하면 오검출은 똑같이 막지만 진짜 식기함도 52 중 3 장만 인정한다 (YOLO 상자에 깊이 '잰 변' 이 드묾) → 라이다가 사실상 필요.
ROS 노드 실시간 시험 (`run_sim_test.sh`, 11/22 수치 → 11/23): 90x45 판 holder 19/31 → 0/31, 식탁 맞음 16/35 → 33/37, 식기함 64/69 → 52/53.
**실물 사진 8 장 (11/23, 라벨 없음, 눈으로 확인):** 식기함 v01_m97·h113·h040 → holder (0.80·0.77·0.78; 라이다 모서리 애매 + YOLO), 같은 자리 식탁 tbl_now → table (0.79; 라이다 모서리가 식탁만 맞음).
아주 가까운 식기함(v02·v03, 깊이 없음) → unknown (0.60). 뒤 선반의 검은 하드 케이스는 깊이 '밑이 막힘, 다리 0' (식기함·식탁이면 contra).
**한계:** 카메라가 밑을 못 보고 (깊이 없음) 라이다가 식탁 크기라고 하고 YOLO 도 table 이면 상자를 못 막는다 → 러너는 카메라 `agree=true` + 깊이 `evidence.depth != None` 일 때만 새 등록을 허락하기를 권한다.

## 실물 사진 모으기 (`capture_real.py`, 읽기 전용)
rosbridge(ws://100.74.196.60:9091)로 몸통 컬러(`/camera/color/image_raw/compressed`) + 컬러에 맞춘 깊이(`/camera/depth/image_raw`) + camera_info + 같은 순간의 `/scan` + `/odometry/filtered` 를 구독만 해서 저장한다.
보내는 메시지는 subscribe/unsubscribe 뿐 (코드에서 다른 op 를 막음). 시스템 python3 로 돌고 추가 설치 없음.
```bash
cd table_setting_ws/src/ts_demo/perception/furniture_cam
python3 capture_real.py --note "식기함 주변, 형광등"          # 1 장/초, Ctrl+C 로 끝 -> ~/ts_furniture_data/real/<날짜>/<시각>/
python3 capture_real.py --manual                              # Enter 마다 1 장, q 로 끝
python3 capture_real.py --rate 2 --max 300                    # 300 장 모이면 끝
```
장마다 `f_000001.jpg`, `f_000001_depth.png`(16 bit mm), `f_000001.json`(시각·K·scan·자세). 11/23 시험: 10 장, 컬러-깊이 짝 0~116 ms, 장당 약 160 KB.

## 자동 라벨 (`autolabel.py`) 과 손 라벨 (`label_tool.py`)
라이다 판별(`geom_detect`, 실행기와 같은 것)로 종류가 확정된 특징(다리 직사각형·직각 모서리, 한 변만은 안 씀)을 odom 에 모아 3 장 넘게 같은 자리면 '등록 가구'.
그 시간대의 사진마다 가구 3D 상자(판 크기 x 바닥~윗면)를 카메라로 투영해 YOLO 라벨을 쓴다. 가구를 손으로 옮겨도 무리를 '본 시간대' 로 나눠 옛 자리를 그리지 않는다.
깊이로 그 자리 '밑이 막힘' 표가 '다리 보임' 표보다 많은 무리는 상자로 보고 뺀다 (라이다만으로는 65x61 상자를 식탁으로 등록함).
```bash
python3 autolabel.py ~/ts_furniture_data/real/<날짜>/<시각> --profile real [--export ~/ts_furniture_data/real/train/<이름>]
~/lerobot-venv/bin/python autolabel.py <폴더> --profile real --yolo ~/ts_furniture_data/models/furniture_v1_y8.pt   # YOLO 와 어긋나는 장 review 표시
python3 label_tool.py <폴더> --only-review      # 검사 필요·라벨 없는 장만 손으로 (끌기 = 상자, 0/1/2 = 클래스, 스페이스 = 저장·다음)
```
시뮬 검증 (정답 월드와 비교, 배치 0/1/2): 정답 상자 55/51/54 중 IoU 0.5 넘음 100/100/98 %, 틀린 상자 0 (한 변 무리를 버리기 전에는 40x40 상자를 식기함으로 7 장 틀림).
주의: 시뮬은 odom 이 완벽하고 라이다가 다리를 본다. 실물 라이다는 판 옆면을 보므로 모서리 특징으로만 등록되고, 실물 11/23 10 장(정지)에서는 확정 특징 0 → 로봇을 움직여 여러 각도에서 찍어야 한다.
distractor 는 자동 라벨이 안 된다 (라이다로 이름을 못 붙임). 상자 없는 장은 기본으로 라벨을 안 쓴다 (화면에 등록 안 된 가구가 있을 수 있어서). 가구가 없게 찍은 세션만 `--empty-as-negative`.

## 미세 학습 계획 (v2, 실물 사진이 모인 뒤)
1. **데이터:** 시뮬 6,794 장(+ 다리 색 무작위로 다시 촬영한 것) + 실물 자동 라벨. 실물은 `--real-repeat 5` 로 비중을 올린다.
2. **평가용 실물은 따로:** 다른 날·다른 배치·다른 컵 색으로 찍은 세션 하나 이상(목표 100 장)을 통째로 평가용으로 두고 학습에 안 넣는다 (같은 세션 앞뒤 장을 나누면 점수가 부풀려짐). 평가용은 `label_tool.py` 로 사람이 전부 확인.
   헷갈리는 물건 평가용: 검은 하드 케이스·종이 상자(65x61 근처 포함)·의자를 찍은 세션 (가구 없음 → `--empty-as-negative`).
3. **목표 수치:** 실물 평가용 mAP50 ≥ 0.85 (holder·table 각각), 헷갈리는 물건 세션에서 YOLO holder/table 오검출 장 비율 ≤ 5 %, gate 뒤 오인정 0.
4. **다리 색에 기대지 않기:** 학습 증강 `hsv_h 0.5`(색상환 거의 전체), `hsv_s 0.8`, `bgr 0.3`(채널 바꾸기), 흑백 15 % (`train.py` 기본값). 시뮬 촬영은 컵 색을 다리마다 무작위(절반은 아무 색). 실물은 컵 색을 바꿔 가며 찍는다.
   점검: 평가용 실물을 흑백·채널 바꾼 사본으로도 mAP50 를 재서 원본과 0.05 넘게 차이 나면 색에 기대는 것.
5. 명령: `python3 train/build_dataset.py --train s1 s2 s3 s5 s6 --val s4 --real-train real/train/<세션...> --real-val real/val/<세션> --real-repeat 5` → `~/lerobot-venv/bin/python train/train.py --weights ~/ts_furniture_data/models/furniture_v1_y8.pt --name v2 --epochs 30`.

## 러너에 붙일 때 (다른 세션이 할 일, 제안)
1. 라이다 `geom_detect` 후보와 `center_target`(map/odom) 이 0.3 m 안이면 같은 가구로 보고, 라이다가 '애매(60≈61)' 일 때 `probs` 를 곱해 가른다.
2. `cls` 가 holder/table 이고 `score ≥ 0.8` 이 3 장 연속이면 등록 후보로 (라이다 3 장 일치 규칙과 같은 방식).
3. `faces` 의 bounded 변은 길이를 믿어도 된다 (시뮬 중앙 오차 약 1 cm). bounded 가 아닌 변으로 크기를 판단하지 않는다.
4. 카메라 결과만으로 등록하지 않는다. 11/23 부터는 `agree` 가 true 이고 `class` 가 holder/table 일 때만 표로 쓴다 (크기 증거 gate). 라이다로 새 등록할 때도 카메라가 그 자리를 보면 `agree=true` 를 요구하면 상자 오등록(11/23 15:07)을 막는다.

## 실물 사진 추가 안내 (리드·팀원용)
시뮬만으로 학습한 YOLO 는 실물에서 틀릴 가능성이 크다(질감·조명·검은 판 반사). 실물 사진을 조금만 넣어도 크게 나아지는 것이 보통이라 아래만큼 찍기를 권한다.
1. **어떻게 찍나:** `capture_real.py` (위). LIMO 몸통 카메라 그대로 640x480, 깊이·라이다·자세도 같이 저장되어 자동 라벨이 된다. 사람 손으로 든 휴대폰 사진은 높이·화각이 달라 쓰지 않는다.
2. **얼마나:** 처음 **300 장** (식기함 보이는 것 120, 식탁 120, 둘 다 없거나 의자·상자만 60). 늘리면 600 장. 학습 400, 평가 100 처럼 **날짜·장소를 나눠** 평가용을 따로 둔다 (같은 영상의 앞뒤 장을 학습·평가에 나누면 점수가 부풀려짐).
3. **무엇을 바꿔 가며:** 거리 0.4~3 m, 정면·비스듬·모서리, 판 일부만 보임(화면 끝), 위에 식기 있음/없음, 조명(낮·밤·형광등), 다른 방, 의자·상자·사람 다리가 같이 보이게.
4. **라벨 규칙:** 클래스 0 holder(식기함), 1 table(식탁), 2 distractor(낮은 상자·의자·통 등 헷갈리는 것). **보이는 부분만** 감싼다 (가려진 부분을 상상해 늘리지 않음). 판 + 다리를 한 상자로, 위에 놓인 식기는 상자에 넣지 않는다. 너무 작은 것(높이 10 px 미만)은 빼도 된다.
5. **도구:** 먼저 `autolabel.py` (라이다 자동 라벨), 검사 필요 장만 `label_tool.py` 로. 많이 고쳐야 하면 X-AnyLabeling(`~/xanylabeling-venv`).
6. **폴더:** `~/ts_furniture_data/real/train/{images,labels}`, `~/ts_furniture_data/real/val/{images,labels}` → `python3 train/build_dataset.py --train s1 s2 s3 s5 s6 --val s4 --real-train real/train --real-val real/val --real-repeat 5` → `train.py --name v2`.

## 결과 (2026-11-22)
모두 시뮬이다. 실물 숫자는 라벨 있는 실물 사진이 생긴 뒤에 다시 잰다.

**1. YOLO (`furniture_v1_y8.pt`, YOLOv8n 640, 40 에폭)** — 학습 6,794 장(자동 촬영 씨앗 1·2·3·5·6), 평가 600 장(씨앗 4, 학습에 없는 장면).
| 클래스 | AP50 | AP50-95 |
|---|---|---|
| holder | 0.914 | 0.864 |
| table | 0.918 | 0.864 |
| distractor | 0.900 | 0.784 |
| 전체 | 0.911 | 0.837 |
YOLO11n(`furniture_v1.pt`)도 거의 같았지만(0.914 / 0.844) 주의(attention) 층 때문에 OpenCV DNN 이 ONNX 를 못 읽어서 기본은 v8n 으로 했다.
`.onnx` 는 OpenCV 4.7 이상에서만 돈다 (이 PC 시스템 OpenCV 4.6 은 실패, `~/lerobot-venv` 의 4.13 은 CPU 44 ms).

**2. 깊이 기하만** (`eval_depth.py`, 같은 평가 600 장, 2.7 m 안·1500 px 이상 보이는 가구 239 개)
| | 깨끗한 시뮬 깊이 | 실물처럼 망가뜨린 깊이 (`--real-noise`) |
|---|---|---|
| 가구 후보를 찾음 | 99.6 % | 93.3 % |
| 결정(확률 0.7 이상)한 수 / 그중 맞음 | 76 / 96 % | 80 / 89 % |
| 양 끝을 잰 변: 4 cm 안 | 89 % (중앙 오차 0.3 cm) | 75 % (90 % 지점 16 cm) |
| 가운데 오차 (결정했거나 두 변 다 잼) | 중앙 0.8 cm | 중앙 1.1 cm |
| 오검출 (헷갈리는 물건을 식기함·식탁으로 결정) | 1 / 950 | 2 / 810 |
→ 깊이는 **결정을 적게 하지만 결정하면 거의 맞는다** (결정 못 하는 대부분은 한 변 60 ≈ 61 이거나 끝이 잘림).

**3. 합치기** (`eval_fused.py`, 같은 600 장, 가구 528 개)
| | 맞음 | 틀림 | 모름 | 못 찾음 |
|---|---|---|---|---|
| 깊이만 | 13.8 % | 0.6 % | 76.5 % | 9.1 % |
| YOLO 만 | 82.8 % | 5.1 % | 11.6 % | 0.6 % |
| 합침 | 80.9 % | 5.3 % | 13.3 % | 0.6 % |
| 합침 (깊이 망가뜨림) | 74.4 % | 6.2 % | 18.8 % | 0.6 % |
시뮬에서는 YOLO 가 학습 분포 그대로라 합쳐도 더 좋아지지 않는다. 합치기의 몫은 (a) 미터 단위 크기·위치, (b) 0.73 m 넘는 변이 잰 물체는 YOLO 가 뭐라 해도 식기함·식탁이 아니라고 막는 것, (c) 실물에서 YOLO 가 약해질 때의 대비다.

**4. ROS 노드 시뮬 시험** (`run_sim_test.sh`, ROS_DOMAIN_ID 78, LIMO 를 원점에서 한 바퀴 + 0.4 m 앞에서 한 바퀴, 3 Hz, 처리 중앙 26 ms)
- 식기함: 배치 0 에서 69 장 중 64 장 holder, 5 장 모름. 배치 1 에서 35 장 중 29 장 holder. 잰 긴 변 0.596 m (정답 0.60), 가운데 오차 중앙 0.5~0.7 cm.
- 식탁: 35 장 중 16 장 table, 7 장 holder, 12 장 모름 (배치 1: 57 장 중 28 / 13 / 16). 잰 변 0.650 m, 가운데 오차 0.9 cm.
- 헷갈리는 판 0.90x0.45 (짧은 변만 보임): YOLO 와 합치면 31 장 중 19 장을 holder 라고 함 (**문제**). 깊이만 쓰면 30 장 모두 모름.
  0.61x0.30 판도 43 장 중 14 장 holder. 0.80x0.60 판은 변 0.794 를 재서 대부분 막았지만 43 장 중 10 장은 막지 못함(그 장은 그 변 끝이 안 잡힘).
- 의자: 거의 distractor. 어느 물체에도 안 걸린 holder/table 주장 0 건.

**5. 실물 사진 (라벨 없음, 눈으로만)**: 11/19 로그의 몸통 사진 17 장. 판이 보이는 13 곳 중 약 10 곳을 holder 로 감쌌고 table 이라고 한 적은 없다
(어느 쪽이 식탁인지 기록이 없어 클래스 정답은 모름). 아주 가까이에서 판 일부만 보인 2 장은 놓치거나 distractor 로 봤고, 작은 빨간 물건에 holder 오검출이 있었다.
같은 날 깊이 한 장: 깊이만으로는 판 앞면이 0.50 m(끝 손실), 컬러 경계로 늘리면 0.602 m → 식기함·식탁 애매로 나왔다 (실제가 어느 쪽인지 확인 필요).

## 한계·주의 (시뮬 → 실물)
1. **YOLO 는 시뮬 사진만으로 학습했다.** 무늬·조명·종이컵 무늬·검은 판 반사가 실물과 다르다. 위 실물 17 장 확인은 라벨 없는 눈대중이라 정확도 숫자가 아니다. 실물 사진 300 장 이상을 넣고 다시 학습하기 전까지 YOLO 단독 결과로 등록하지 않는다.
2. YOLO 는 크기를 잘 모른다: 같은 검은 판에 종이컵 다리면 크기가 달라도 holder 라고 하는 경향 (위 4번). **러너는 깊이 기하가 같은 클래스를 지지할 때만**(`geom.probs[cls] ≥ 0.5` 이고 양 끝 잰 변이 있음) 등록 근거로 쓰는 것을 권한다.
3. 식기함 긴 변 0.60 과 식탁 짧은 변 0.61 은 깊이로도 가를 수 없다 (1 cm). 다른 변이 보이거나 YOLO·위 물건이 있어야 갈린다.
4. 실물 깊이 잡음 모델(`--real-noise`)은 실물 깊이 **한 장**을 보고 만든 추정이다. 실물 깊이로 다시 재야 한다 (특히 검은 판 끝 손실, 먼 바닥 사라짐).
5. 실물 카메라 TF(base_link → camera_color_optical_frame)가 맞지 않으면 위치가 그만큼 밀린다. 높이·기울기는 매 장 바닥을 다시 맞춰 메우지만 앞뒤·좌우 위치는 TF 를 믿는다. 이 시험 월드에는 그 TF 가 없어 노드가 시뮬 기본값을 썼다 (실물은 LIMO 런치가 냄, 확인 필요).
6. 0.3 m 보다 가까우면 깊이가 없다 (DaBai 범위 0.3~3 m). 주차 직전의 아주 가까운 판은 YOLO 만 남는다.
7. 노드는 GPU 가 있는 데스크탑(`~/lerobot-venv` python, .pt)에서 시험했다. LIMO 안에서 돌릴 때는 손목 YOLO 처럼 torch 컨테이너가 필요하다 (확인 필요).
