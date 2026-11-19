# LIMO 팔(OMX-F) 파트 인계 — 11/19 한 일과 앞으로 할 일

팔 파트를 이어받는 팀원용 문서다. 결론부터 쓰고, 확인한 사실과 추측("확인 필요")을 나눈다.
자세한 기술 설명은 `docs/setup/arm_daemon.md` (9-1 ~ 9-25절) 에 있다. 코드 브랜치는 `feature/arm-daemon` 이다.

## 한 줄 요약
- **종이컵 집기·놓기는 실물에서 된다.** 가르친 두 컵 자리 자동 루틴 10/10, 식탁 놓기 4회 됨(1회는 놓은 뒤 컵이 떨어짐, 원인 미확인), 가르친 자리에서 6.2 cm 떨어진 컵도 1번에 집었다.
- **접시·숟가락·젓가락은 아직 못 집는다.** 쥐기 자세를 아직 가르치지 않았다.
- **팔이 닿는 거리는 팔 축에서 약 33~36 cm 다.** 식기함 먼 쪽(접시 줄)은 LIMO 가 다가가야 한다.

## ▶ 다음에 LIMO 를 켤 때 먼저 할 일 (11/19 밤 기준)
1. **9092 판 다시 올리기 (아직 LIMO 에 안 올라감):** 저장소의 `scripts/rb9092.sh` (rosapi_9092 허용, 커밋 60d297c) 를 LIMO `~/ts_sim/scripts/rb9092.sh` 와 컨테이너 `physical_ai_server:/root/rb9092.sh` 에 복사한다. 그다음 `rb9092.sh stop` → `RB_ADDR=<Tailscale 주소> rb9092.sh start` 를 한다 (또는 `limo_boot.sh restart-arm`). 안 하면 데스크탑 MCP 의 토픽 목록 묻기가 막힐 수 있다.
2. **안전 끄기 `--kill`·`restart-arm` 실물 시험 (리드 옆):** `bash ~/ts_sim/scripts/limo_boot.sh restart-arm` 1회. 끄기 직전과 다시 켠 뒤의 관절값 차이(낙하량)가 0.03 rad 안인지 본다. 내려놓기만은 11/19 21:40 에 확인했다.
3. **반대쪽 옆면 scan·집기 실물 확인 (리드 옆, 메인과 시간 맞춤):** 같은 컵 2개를 두고 이쪽 scan → 반대쪽 옆면 scan 을 한다. 같은 컵의 odom 위치 차이가 몇 cm 안인지 보고, 반대쪽에서 `get object_id` 를 1회 한다.

---

## 1. 지금 구조 (어디서 무엇이 도나)

LIMO (Jetson, Tailscale 100.74.196.60). 11/19 부터 **ROS 도메인 53** (팀 전용, 다른 팀 LIMO 는 0).

| 컨테이너 | 도는 것 | 하는 일 |
|---|---|---|
| `open_manipulator` | 팔 드라이버 (`omx_f_follower_ai.launch.py`) | 모터 6개(ID 11~16)를 읽고 움직임 |
| `open_manipulator` | 팔 데몬 `arm_daemon.py` | 모든 팔 명령의 입구. 관절 한계·몸통 충돌·속도·온도를 검사한 뒤에만 움직인다 |
| `physical_ai_server` | 손목 카메라 노드 `wrist_vision_node.py` | 손목 카메라 + YOLO 로 찾기, 집기, 놓기, 식기 목록 |
| `physical_ai_server` | 팔 rosbridge 9092 (`rb9092.sh`) | 데스크탑 MCP·도구용 웹소켓 (허용 목록 있음, Tailscale 에서만) |

- **켜기:** LIMO 를 켜면 crontab `@reboot` 이 `~/ts_sim/scripts/limo_boot.sh` 를 돌려 위 4개를 스스로 켠다.
- **팔 쪽만 다시 켜기:** `bash ~/ts_sim/scripts/limo_boot.sh restart-arm` (안전하게 내려놓고 끈 뒤 다시 켬).
- **실행기·Nav2·음성·앱 rosbridge 9093:** 메인 담당이다. 팔에는 `/ts/arm/vision_req` 로 명령한다.

### 주요 토픽 (도메인 53)
| 토픽 | 방향 | 내용 |
|---|---|---|
| `/ts/arm/vision_req` | 보냄 | 손목 노드 명령 (JSON). `get`, `place`, `scan`, `overview_pick`, `overview_place` 등 |
| `/ts/arm/vision` | 받음 | 위 명령의 결과 (id 로 짝짓기, 5 Hz 로 되풀이) |
| `/ts/arm/vision_events` | 받음 | 쥠·놓음·팔 빠짐 순간 알림 (실행기가 주행을 겹치는 데 씀) |
| `/ts/arm/status` | 받음 | 데몬 상태 5 Hz: 관절값, 그리퍼, 바쁨, **모터 온도(alarm.temp_c)** |
| `/ts/arm/objects` | 받음 | 식기 목록 JSON 2 Hz: id(`paper_cup#3`), 위치(odom), 상태, 팔이 닿는지, 사진 위 상자 |
| `/ts/arm/scan_photo` | 받음 | 마지막 전체 보기 사진 (나중에 구독해도 받음) |
| `/ts/arm/object_markers` | 받음 | RViz 용 식기 도형 |

### 자주 쓰는 명령 (데스크탑에서)
```bash
cd ~/rpt-armd/table_setting_ws/src/ts_webots_sim/scripts
bash limo_arm.sh check                      # 컨테이너·드라이버·데몬·9092·손목 노드 확인 (팔 안 움직임)
bash limo_arm.sh v scan                     # 식기함 한 장 찍고 목록 채우기 (팔이 잠깐 뻗었다 접힘)
bash limo_arm.sh v get object_id=paper_cup#1   # 그 컵 집기
bash limo_arm.sh v overview_place preset=cup_1 object=cup   # 쥔 컵을 식기함 cup_1 자리 근처에 놓기
bash limo_arm.sh stop                       # 팔 멈춤
```
`limo_arm.sh v` 는 `ssh -t` 를 써서 터미널이 없는 곳(Claude 등)에서는 안 된다. 그럴 때는 LIMO 안에서 `docker exec physical_ai_server python3 /root/ts_vision/scripts/vision_cli.py <명령>` 을 쓴다.

---

## 2. ⚠ 꼭 지킬 안전 규칙
1. **LIMO 전원을 끄기 전에** LIMO 에서 `bash ~/ts_sim/scripts/arm_safe_stop.sh` 를 돌린다. "내려놓기 도착" 이 뜬 뒤에 끈다. 그냥 끄면 모터 힘이 빠져 팔이 떨어진다.
2. **팔 드라이버를 손으로 죽이지 않는다.** 다시 켤 때는 `limo_boot.sh restart-arm` 만 쓴다.
3. **팔은 리드가 옆에 있을 때만 움직인다.** 메인(실행기·바퀴)과 시간이 겹치지 않게 먼저 알린다.
4. **팔을 뻗은 채 오래 두지 않는다.** ID12(어깨) 과부하 이력이 있다. 온도 경보는 45 °C 경고, 55 °C 멈춤·접기, 52 °C 이하로 식으면 풀린다.
5. **쥔 채로 접지 않는다.** 접은 모양은 손이 몸 쪽으로 당겨져 컵이 LIMO 에 부딪힌다. 데몬이 막고 있다.
6. LIMO 의 `wego_ws` 는 수정하지 않는다. apt/dpkg 는 쓰지 않는다. 프로세스는 PID 로만 끈다. 올리기 전에 `~/ts_backup/` 에 백업한다.

---

## 3. 11/19 에 한 일

### 3-1. 종이컵 집기 (전체 보기 방식)
- **방식:**
  1. 팔을 식기함 위 '전체 보기 자세'로 보내 손목 사진 한 장을 찍는다.
  2. YOLO 로 컵을 찾고, 보정 식(렌즈 왜곡 + 화면→바닥)으로 바닥 x, y 를 구한다.
  3. 리드가 손으로 가르친 쥐기 자세를 그만큼 옮긴다 (IK, 숙임·손목 각도는 그대로).
  4. 컵 위 14 cm 에서 수직으로 내려간다.
  5. **쥐기 직전 사진을 가르친 기준 사진과 비교한다.** 8 mm 안이면 쥔다.
  6. 그리퍼 값으로 쥠을 판정하고, 수직으로 높이 든 뒤 운반 자세로 간다.
- **결과:**
  - 두 컵 자동 루틴 10/10 이다.
  - 쥠 판정 기준은 그리퍼 0.10 이다 (0.30 이면 쥔 컵을 빈손으로 오판).
  - 놓을 때 꾹 누르지 않게 1.5 cm 위에서 그리퍼를 연다.
- **블랙박스:** 손목 영상을 4 장/초로 메모리에 담아 두었다가, 실패하거나 놓을 때 그 구간을 GIF 로 남긴다 (`/tmp/ts_vision/clips/`).
- **YOLO 엔진:** 손목 YOLO 를 FP16 TensorRT 엔진으로 바꿨다. 검출은 같고 처리 시간은 절반(컵 38 → 20 ms)이다.

### 3-2. 식기함 어디서든 집기 (오늘 밤)
- **`scan`:** 팔이 식기함 위에서 한 장 찍고 스스로 접힌다. 네 모델(컵·접시·숟가락·젓가락)로 찾은 물체에 id 를 붙인다.
- **id 유지:** 같은 물체는 같은 id 를 유지한다. 3 cm 안이면 같은 물체로 보고, LIMO 를 다시 주차해 밀렸으면 10 cm 안에서 가장 가까운 쌍으로 본다.
- **`get object_id=paper_cup#1`:**
  1. 그 컵을 다시 찾는다.
  2. 가장 가까운 가르친 쥐기 자세를 그 자리로 옮겨 쥔다.
  3. 쥐기 직전 확인이 어긋나면 손-눈 보정으로 보정량을 구해 다시 시도한다.
  - 옆 물체가 8 cm 안이면 집지 않는다.
  - 팔이 안 닿으면 LIMO 가 옆면을 따라 얼마나 가야 하는지(`along_x_m`)를 알려 준다.
- **실물 결과:** 가르친 자리에서 6.2 cm 떨어진 컵을 **첫 시도에 쥐고 놓았다** (57 s + 37 s).
- **오인식:** 컵 모델이 접시를 컵으로 잡았다 (0.7). 그래서 접시 모델이 접시로 본 자리의 '컵'은 버리게 했다.

### 3-3. 앱·RViz 연동
- **새 토픽:** `/ts/arm/objects` (목록 + 사진 위 상자), `/ts/arm/scan_photo` (사진), `/ts/arm/object_markers` (RViz) 를 만들었다. 프레임은 odom 이다.
- **폰 앱 흐름 (메인·앱 세션과 합의):** 앱 → 9093 `/ts/fetch` → 실행기 → 팔. 앱은 팔에 직접 명령하지 않는다.

### 3-4. 기반·안전
- **Jazzy 포팅:** 메인이 했다. 팔은 그대로 Jazzy 컨테이너에서 돈다.
- **팀 전용 도메인 53:** 팔 쪽 드라이버·데몬·9092·손목 노드를 모두 바꿨다.
- **모터 온도:** 드라이버 설정(xacro)에 온도·하드웨어 오류 항목을 넣어 읽기 시작했다. 11/19 밤 기준 ID12 34 °C 다.
- **`arm_safe_stop.sh`:** 끄기 전에 팔을 받침 바로 위 자세로 천천히 내려놓는다. 실물 1회 도착을 확인했다.
- **9092 막기:** 보내기는 팔 입구 4개만 허용하고, Tailscale 주소에서만 받는다. 학교 와이파이에서는 붙지 못한다.

---

## 4. 앞으로 할 일 (우선순위 순)

| # | 할 일 | 왜 | 확인 방법 |
|---|---|---|---|
| 1 | **LIMO 를 켜면 9092 판 다시 올리기** (`rb9092.sh` → 컨테이너 `/root/rb9092.sh`, stop/start) | rosapi 서비스 이름을 고친 판이 아직 안 올라감 → MCP 토픽 목록이 막힐 수 있음 | MCP `get_topics` 가 됨 |
| 2 | **`limo_boot.sh restart-arm` 실물 1회** | `--kill` 경로와 끈 뒤 팔이 얼마나 떨어지는지 아직 안 봄 | 끈 뒤 관절 변화 0.03 rad 안 |
| 3 | **컵 9칸 격자 시험** | 가르친 자리에서 먼 곳도 되는지, 위치 오차가 얼마인지 | 식기함 9칸 × 각 3회 `scan` → `get object_id`, 성공 수와 쥐기 직전 어긋남(mm) 기록 |
| 4 | **손-눈 보정량 방향 확인** | 쥐기 직전 확인이 어긋났을 때 넣는 보정이 실물에서 아직 안 쓰임 | 컵을 일부러 1~2 cm 밀어 두고 2번째 시도가 맞게 가는지 |
| 5 | **YOLO 한 모델로 다시 학습** (컵·접시·숟가락·젓가락·수저통) | 컵 모델이 접시를 컵으로 봄, 모델 바꾸기에 몇 초씩 걸림. 김정후와 협의 | 같은 사진에서 오인식 0, 한 번에 전부 검출 |
| 6 | **접시 쥐기 자세 가르치기** | 지금 컵만 집음. 접시는 테두리를 잡아야 함 (11/18 시험: dx +4 cm) | 접시 `get` 5회 |
| 7 | **숟가락·젓가락 집기** | 수저통 안 수저는 지금 인식 안 됨. 방향(긴 축)도 필요 | 방향 상자(OBB) 또는 minAreaRect → 손목 회전 |
| 8 | **잡기 시간 줄이기** | 지금 컵 하나 잡기 50~60 s, 목표 10~20 s | 보기·내려가기 속도와 확인 대기 시간 줄여 같은 성공률 유지 |
| 9 | **놓은 뒤 컵이 떨어진 원인** | 식탁 놓기에서 1회 놓은 뒤 컵이 떨어짐. 식탁 놓기는 처짐 보정이 없음 | 블랙박스 GIF 로 원인 확인 |
| 9-1 | **반대쪽 옆면 scan·집기 확인** | 리드 결정: 먼 컵은 반대쪽에서 집음 | 같은 컵 2개를 양쪽에서 scan → odom 위치 차이가 몇 cm 안인지, 반대쪽에서 get 1회 |
| 10 | (선택) **마지막 쥐기만 모방학습(ACT)** | 교수님 추천 "IK 로 근처까지 + 모방학습 마지막". 위가 다 되면 그때 | 컵 위 5~8 cm 에서 시연 20~30개 |

### 정해야 할 것 (리드)
- ID12 최소 한계를 넓혀 끌 때 낙하를 완전히 없앨지 (과부하 이력 때문에 11/02 에 좁힘).
- ~~식기함 배치~~ → **결정 (11/19 리드):** 옆으로 먼 컵(`along_x_m` 없음)은 실행기가 식기함 반대쪽 긴 옆면으로 돌아가서, 거기서도 식기함이 LIMO 왼쪽에 오게 들어가 집는다. 팔 쪽은 지금 자세·보정을 그대로 쓴다. 보정식은 LIMO 기준이라 판 높이가 같고 주차 간격이 비슷하면 맞는다. 반대쪽에서 다시 `scan` 한 뒤 목록에서 다시 고른다.

---

## 5. 파일 위치
- **코드:** `table_setting_ws/src/ts_webots_sim/scripts/`
  - 데몬: `arm_daemon.py`, `arm_traj.py`, `arm_cli.py`
  - 손목: `wrist_vision_node.py`, `object_markers.py`, `visual_req.py` (쥐기·놓기 경로), `omx_ik.py` (IK)
  - LIMO 도구: `limo_boot.sh`, `arm_safe_stop.sh`, `rb9092.sh`, `limo_arm.sh`, `vision_cli.py`
- **가르친 자세·보정 (LIMO 컨테이너 `/root/ts_vision/config/visual_teach/`):**
  - `cup_1_taught.json`, `cup_2_taught.json`: 쥐기 자세 + 기준 사진 상자
  - `overview_ref.json`: 전체 보기 자세 + 화면→바닥 식
  - `wrist_cam_calib.json`: 렌즈
  - `hand_eye.json`: 손-눈
  - 저장소 사본은 일부만 있으니 LIMO 쪽이 기준이다 (확인 필요: 저장소로 옮길지).
- **팔 드라이버 설정 (ROBOTIS 컨테이너, 저장소 밖):** `open_manipulator:/root/ros2_ws/src/open_manipulator/open_manipulator_description/ros2_control/omx_f.ros2_control.xacro`. 온도 항목을 넣었다. 컨테이너를 새로 만들면 다시 넣어야 한다.
- **백업:** LIMO `~/ts_backup/` (날짜·시각 폴더)
- **실물 기록:** 데스크탑 `~/limo_logs/` (실패 run 폴더, scan 사진 `scan_1119/`)
