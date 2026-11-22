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

## 러너에 붙일 때 (다른 세션이 할 일, 제안)
1. 라이다 `geom_detect` 후보와 `center_target`(map/odom) 이 0.3 m 안이면 같은 가구로 보고, 라이다가 '애매(60≈61)' 일 때 `probs` 를 곱해 가른다.
2. `cls` 가 holder/table 이고 `score ≥ 0.8` 이 3 장 연속이면 등록 후보로 (라이다 3 장 일치 규칙과 같은 방식).
3. `faces` 의 bounded 변은 길이를 믿어도 된다 (시뮬 중앙 오차 약 1 cm). bounded 가 아닌 변으로 크기를 판단하지 않는다.
4. 카메라 결과만으로 등록하지 않는다. YOLO 만 holder 라고 하고 깊이가 지지하지 않으면(`geom` 이 null 이거나 `geom.probs[cls] < 0.5`) 등록 근거로 쓰지 않는다 (아래 한계 2).

## 실물 사진 추가 안내 (리드·팀원용)
시뮬만으로 학습한 YOLO 는 실물에서 틀릴 가능성이 크다(질감·조명·검은 판 반사). 실물 사진을 조금만 넣어도 크게 나아지는 것이 보통이라 아래만큼 찍기를 권한다.
1. **어떻게 찍나:** LIMO 몸통 카메라 그대로(`/camera/color/image_raw/compressed`), 640x480. `ros2 run image_view extract_images` 나 rqt 이미지 저장으로 1~2 초에 한 장. 사람 손으로 든 휴대폰 사진은 높이·화각이 달라 쓰지 않는다.
2. **얼마나:** 처음 **300 장** (식기함 보이는 것 120, 식탁 120, 둘 다 없거나 의자·상자만 60). 늘리면 600 장. 학습 400, 평가 100 처럼 **날짜·장소를 나눠** 평가용을 따로 둔다 (같은 영상의 앞뒤 장을 학습·평가에 나누면 점수가 부풀려짐).
3. **무엇을 바꿔 가며:** 거리 0.4~3 m, 정면·비스듬·모서리, 판 일부만 보임(화면 끝), 위에 식기 있음/없음, 조명(낮·밤·형광등), 다른 방, 의자·상자·사람 다리가 같이 보이게.
4. **라벨 규칙:** 클래스 0 holder(식기함), 1 table(식탁), 2 distractor(낮은 상자·의자·통 등 헷갈리는 것). **보이는 부분만** 감싼다 (가려진 부분을 상상해 늘리지 않음). 판 + 다리를 한 상자로, 위에 놓인 식기는 상자에 넣지 않는다. 너무 작은 것(높이 10 px 미만)은 빼도 된다.
5. **도구:** X-AnyLabeling(`~/xanylabeling-venv`, 손목 YOLO 때 쓴 것) 이나 labelImg 로 YOLO txt 저장. 먼저 `eval_yolo.py --real` 이나 노드 결과 상자를 초안으로 쓰고 사람이 고치면 빠르다.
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
