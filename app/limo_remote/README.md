# LIMO 리모컨 앱 (안드로이드)

휴대폰·갤럭시 탭에서 LIMO 에 **주문을 보내고, 비상 정지를 누르고, 진행 상태와 실시간 위치를 보는** 앱이다.
LIMO 의 앱 전용 rosbridge(ROS 토픽을 웹소켓으로 열어 주는 프로그램, 포트 9093)에 직접 붙는다.
같은 와이파이 또는 같은 Tailscale 에 있으면 된다.

## 화면
| 부분 | 하는 일 |
|---|---|
| 맨 위 연결 줄 | 초록=연결됨, 노랑=연결 중, 빨강=끊김. 끊기면 0.5·1·2·2…초 간격으로 저절로 다시 붙는다. 톱니바퀴 = 연결 설정 |
| 진행 상태 카드 | 맨 위에 LIMO 가 방금 한 말(`/ts/say`), 그 아래 상태·물건·단계 한 줄, 진행 막대. 진행 중인데 상태 번호(`seq`)가 5초 넘게 안 늘면 빨간 경고 |
| 실시간 위치 | 위에서 본 지도: LIMO(파랑, 앞 방향 화살표)·지나온 길·라이다 점·식기함(주황)·식탁(초록)·목적지(보라, 점선). 아직 가까이서 안 맞춘 가구는 점선 테두리 |
| 새 주문 | 테이블 1~2, 인원 1~2 타일 → "보내기" → 확인 창에서 한 번 더 확인 → `/ts/order` |
| LIMO 가 한 말 | 최근 30개 말풍선 |
| 비상 정지 | 화면 맨 아래에 항상 보이는 큰 빨간 버튼. **확인 창 없이** 바로 `/ts/demo/stop` 을 0.1초 간격으로 3번 보냄 |

- 앱이 켜져 있는 동안 화면이 꺼지지 않는다 (시연 중 정지 버튼이 사라지지 않게).
- 끊겨 있을 때 정지를 누르면 다음 재시도를 기다리지 않고 바로 다시 붙어 보고, 2초 안에 붙으면 그때 정지를 보낸다. 그래도 안 붙으면 "못 보냄 — LIMO 를 직접 멈추세요" 가 빨갛게 뜬다.
- **앱이 끊겨도 LIMO 는 멈추지 않는다** (실행기 결정: 시연장 와이파이가 자주 끊겨서). 그래서 버튼 아래에 "LIMO 본체 정지 버튼도 있어요" 를 적었다.
- 휴대폰 다크 모드를 따르고, 갤럭시 탭 가로(폭 720dp 이상)에서는 두 칸으로 나뉜다.

## 토픽 약속
기준 문서: 실행기 `feature/limo-demo-runner` 의 `docs/setup/limo_demo_runner.md` "리모컨 앱과 붙기". 형식이 바뀌면 그 문서를 먼저 고친다.

| 토픽 | 타입 | 방향 | 앱이 받는 간격 |
|---|---|---|---|
| `/ts/order` | std_msgs/String `"1번 테이블 1명"` | 앱 → LIMO | — |
| `/ts/demo/stop` | std_msgs/Empty | 앱 → LIMO | — |
| `/ts/demo/assign` | std_msgs/String (JSON) | 앱 → LIMO | — (식탁 번호 지정, 예비) |
| `/ts/demo/status` | std_msgs/String (JSON) | LIMO → 앱 | 받는 대로 (실행기가 1초마다 + 단계가 바뀔 때) |
| `/ts/say` | std_msgs/String | LIMO → 앱 | 받는 대로 |
| `/ts/demo/scene` | std_msgs/String (JSON) | LIMO → 앱 | 0.5초 |
| `/odometry/filtered` | nav_msgs/Odometry | LIMO → 앱 | 0.2초 (5 Hz) |
| `/scan` | sensor_msgs/LaserScan | LIMO → 앱 | 0.5초 (2 Hz) |

빠른 토픽은 rosbridge 의 `throttle_rate`·`queue_length 1` 로 줄여 받는다 (와이파이·Jetson 부하).

### 주문 `/ts/order`
시뮬 `scenario_runner.py`·BT `order.py` 와 같은 문장. 실행기는 **지금 1번 테이블 1명만** 차리고, 다른 주문·실행 중 주문은 거절한 뒤 이유를 상태로 보낸다. 그래서 앱의 기본 선택은 1번·1명이다.

### 상태 `/ts/demo/status`
```json
{"state": "running", "step": "pick", "item": "cup", "result": "", "message": "컵 집는 중",
 "order": "1번 테이블 1명", "table": 1, "people": 1, "done": ["plate"], "failed": [], "left": ["cup", "spoon", "chopsticks"],
 "error": "", "rejected": "", "seq": 57, "t": 1763000000.0}
```
- `state`: idle(대기)·running(진행 중)·done(완료)·failed(실패)·stopped(정지됨). **전체 결과는 `state`**, `result` 는 물건 하나의 결과(ok·fail)
- `step`: holder·pick·table·place·home, `item`: plate·cup·spoon·chopsticks
- 진행 막대 = (`done` + `failed`) ÷ (`done` + `failed` + `left`). 세 칸이 없으면 물건·단계 순서로 대신 계산
- 끊김 판단 = `seq` 가 늘었는지 (같은 내용이 반복돼도 살아 있으면 늘어남)
- JSON 이 아닌 글자를 보내도 앱은 그 글자를 그대로 보여 준다

### 지도 `/ts/demo/scene`
```json
{"frame": "home", "home": {"x": 0, "y": 0, "yaw": 0}, "robot": {"x": 1.2, "y": 0.4, "yaw": 0.3},
 "furniture": [{"id": "holder", "kind": "holder", "x": 1.6, "y": 1.35, "yaw": 0, "w": 0.6, "h": 0.4, "confirmed": true},
               {"id": "table1", "kind": "table", "x": 2.9, "y": -1.1, "yaw": 0, "w": 0.65, "h": 0.61, "confirmed": false}],
 "goal": {"name": "holder_plate", "x": 1.6, "y": 0.85, "yaw": 0}, "path": [[1.2, 0.4], [1.6, 0.85]], "seq": 12, "t": 1763000000.0}
```
- 좌표는 **출발 자리(home) 기준** (x 앞, y 왼쪽, m, yaw rad). `w` 긴 변, `h` 짧은 변
- `/odometry/filtered` 는 odom 기준이라 원점이 home 과 다를 수 있다. 앱은 `robot`(home 기준)과 같은 때의 odom 자세를 비교해 둘을 맞춘 뒤 그린다 (5 Hz 로 부드럽게 움직이면서도 가구와 어긋나지 않게)
- `confirmed: false` (아직 가까이서 모서리까지 맞추지 않은 가구) 는 점선 테두리
- 식탁: `id` (tA·tB 처럼 번호와 무관), `number` (1·2, 없으면 null → "?"), `number_by` (map·app·auto → 번호 옆에 "맵"·"앱"·"자동", 번호 없으면 null. map = 미리 저장한 맵의 번호로 기본),
  `merged: true` = 두 식탁을 붙여 하나로 본 것 (번호는 작은 번호, 지도에 "합쳐짐", 없어진 번호의 주문 버튼은 비활성). 인원은 합쳐도 1·2
- 기본은 미리 정해진 지도(식탁 번호 고정). 번호 지정은 예비 기능

### 식탁 번호 지정 `/ts/demo/assign` (예비)
std_msgs/String JSON. 지도에서 식탁을 눌러 하나씩 `{"table1":"tA"}`, "한꺼번에 지정" `{"table1":"tA","table2":"tB"}`,
"자동 번호" `{"auto": true}` (실행기가 LIMO 에서 가까운 식탁부터 1·2번).
상태의 `table_assign` = `{"needed": 번호 없는 식탁 있음, "default": 자동 규칙으로 붙은 번호 있음}` 일 때만 안내 띠와 "자동 번호·한꺼번에 지정" 버튼이 보인다 (평소 고정 지도에서는 숨김).
실행기 `feature/limo-demo-runner` 60affca 의 `scene_json`·`set_status` 출력과 같은 JSON 으로 시험한다 (`MapDataTest.RunnerFormatTest`).

## LIMO 쪽: 앱 전용 rosbridge 9093
설정 파일과 켜고 끄는 명령은 **Jazzy 포팅 브랜치**(`feature/limo-jazzy-port`)가 한 곳에서 관리한다.
- 설정: `limo_jazzy/apps/rosbridge_app.launch.py` (허용 목록)
- 켜기·끄기: `limo_jazzy/docker/limo_jazzy.sh app-bridge-up | app-bridge-down | app-bridge-log` (`ts_apps` 컨테이너 안, `boot` 에도 들어 있음)
- 절차: `docs/setup/limo_jazzy_port.md` 9-5·9-6·9-7

포트 정리: 9091 = 센서 컨테이너(모든 토픽, 개발용), 9092 = 팔, **9093 = 앱 전용**. 앱은 9093 만 쓴다.
9093 에서 앱이 보낼 수 있는 것은 `/ts/order`·`/ts/demo/stop` 뿐이고, 바퀴·팔 토픽과 서비스·액션은 막힌다.
rosbridge 는 비밀번호가 없어 같은 와이파이의 누구나 주문·정지는 보낼 수 있다 → 앱에서 주문은 한 번 더 확인받는다.

## 빌드
데스크탑에 Android SDK(`~/Android/sdk`, 플랫폼 35·빌드 도구 35)와 JDK 21 이 있어야 한다.
```bash
cd app/limo_remote
echo "sdk.dir=$HOME/Android/sdk" > local.properties     # 처음 한 번
./gradlew assembleRelease                                # → app/build/outputs/apk/release/app-release.apk (약 7 MB)
./gradlew testDebugUnitTest                              # 주문 문장·상태·지도 형식·좌표 맞추기 시험
```
팀 안에서만 쓰는 앱이라 release 도 디버그 키로 서명했다 (스토어에 올리지 않음).

## 시연 준비 순서 (실물, 리드 입회)
1. LIMO 를 출발 자리에 세우고 자리 기록: `demo.sh pose home`
2. **맵 저장**: 식기함·식탁을 시연 배치대로 놓고 `demo.sh map save` (지금 보이는 가구를 맵 파일로, 읽기만 — 바퀴·팔 안 움직임). 확인은 `demo.sh map show`.
   식탁 번호는 이 맵에서 정해진다 (앱 지도에 번호 옆 "맵"). 배치를 바꾸면 다시 저장
3. 앱 전용 rosbridge: `limo_jazzy.sh app-bridge-up` (boot 에 들어 있어 보통은 이미 켜져 있음)
4. 실행기 주문 대기: `demo.sh serve` (DRY, 명령 안 보냄) → 확인 뒤 `demo.sh serve --live`
5. 휴대폰 앱: 연결 설정에 LIMO IP·9093 → 초록 "연결됨", 지도에 식기함·식탁 번호가 맵대로 보이는지 확인 → 주문
명령 위치·자세한 것은 실행기 `docs/setup/limo_demo_runner.md` (feature/limo-demo-runner c9be746) 가 기준.

## LIMO 없이 시험
```bash
bash app/limo_remote/limo/run_desktop_test.sh test   # 앱 rosbridge 9093 + 가짜 LIMO 띄우고 Kotlin 연결 시험
bash app/limo_remote/limo/run_desktop_test.sh        # 띄워만 둠: 휴대폰 앱에 데스크탑 IP(또는 Tailscale IP)와 9093
```
- rosbridge 설정은 저장소의 `limo_jazzy/apps/rosbridge_app.launch.py` 를 그대로 쓴다. 포팅 브랜치가 dev 에 합쳐지기 전에는 `APP_BRIDGE_LAUNCH=<그 파일 경로>` 로 지정한다.
- 가짜 LIMO(`fake_limo.py`)는 실행기와 같은 상태·지도 JSON 을 보낸다. 5 x 4 m 방에 식기함·식탁 2개가 있고, 1·2번 테이블 1명 주문을 받아 물건 4개마다 식기함 → 식탁을 실제로 오가며 자세·라이다를 보낸다. 다른 주문과 실행 중 주문은 거절한다.
- odom 원점을 일부러 home 과 다르게 보내서 앱의 좌표 맞추기를 시험한다.
- ROS 는 `ROS_DOMAIN_ID=88` + `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` + `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` 로 이 컴퓨터 안에서만 돈다. 진짜 LIMO 에는 아무것도 가지 않는다.
- 연결 시험(`RosBridgeLiveTest`): 주문이 가짜 LIMO 에 닿음 · 진행 중 상태를 받음 · 정지가 닿음 · 끊긴 뒤에는 보내기가 실패로 돌아옴 · 다시 연결됨.
- 신뢰성 시험(`RosBridgeReliabilityTest`·`RosBridgeReconnectNowTest`): 시험 안에 중계기를 끼워 와이파이 끊김을 흉내 낸다. 11/19 데스크탑 결과:

| 확인 | 결과 |
|---|---|
| 비상 정지 3번이 모두 도착 | 3/3 |
| 정지를 누르고 `stopped` 상태를 받기까지 | 0.30 s |
| 선이 끊긴 것을 알아채기 | 즉시 (수 ms) |
| 풀린 뒤 다시 붙기 | 0.55 s |
| 조용한 끊김(답 없음)을 알아채기 | 3.9 s (ping 2 s) |
| 끊긴 채 정지를 눌렀을 때 바로 다시 붙기 | 0.02 s |
| 다시 붙은 뒤 상태 구독·주문 보내기 | 살아 있음 |

  가짜 LIMO 와 같은 컴퓨터라 와이파이 지연은 빠져 있다. 실물에서는 와이파이 지연만큼 더 걸린다 (확인 필요).

## 휴대폰에 설치
**지금 판과 설치 상태 (11/19 밤, 데스크탑 끄기 전)**
- 최신 APK: 데스크탑 `~/limo_remote_dist/limo-remote-0.8.apk` (versionName 0.8, versionCode 8, 커밋 f1ab5f2 빌드)
- 휴대폰(갤럭시 S21)에 깔린 것: 0.8 중 **목표 보내기까지(318818b)**. 그 뒤 '물체 골라 배달' 화면(d412abc)·상태 cmd 고침(300f66f)·
  실패 이유 한국어(f1ab5f2)는 무선 디버깅이 끊겨 **아직 안 깔림** → 다음에 위 APK 를 아래 A 또는 B 로 덮어 깔 것
- 0.8 에서 더한 것: RViz 마커·/plan·위치 추정 가구 그리기(frame_id 대로, /ts/localizer/map_to_odom), LIMO 중심 지도·두 손가락 줌,
  라이다 뺌, 길게 눌러 목표(/goal_pose)·위치 맞추기(/initialpose), 물체 골라 배달(/ts/fetch, /ts/fetch/status, /ts/arm/objects, /ts/arm/scan_photo)

**A. 파일로 (가장 쉬움)**
1. APK(`app/build/outputs/apk/release/app-release.apk`, 약 7 MB)를 휴대폰으로 보낸다 (메신저·메일·클라우드 아무거나).
2. 휴대폰에서 파일을 연다. "출처를 알 수 없는 앱" 이 막으면 안내대로 그 앱에 설치 허용을 켠다 (처음 한 번).
3. 이미 깔려 있으면 덮어써서 설정(LIMO 주소)이 그대로 남는다.

**B. 무선 디버깅으로 데스크탑에서 바로 (자주 고칠 때)**
1. 휴대폰: 설정 → 휴대전화 정보 → 소프트웨어 정보 → 빌드번호 7번 → 개발자 옵션 → **무선 디버깅** 켜기
2. "페어링 코드로 기기 페어링" 을 눌러 뜨는 **6자리 코드와 그 창의 IP:포트**를 데스크탑에서 (창을 띄운 채로, 코드가 금방 바뀜):
   ```bash
   ~/Android/sdk/platform-tools/adb pair <휴대폰IP>:<페어링 창 포트> <6자리 코드>
   ~/Android/sdk/platform-tools/adb devices          # 같은 와이파이면 저절로 붙음 (mDNS). 안 보이면 무선 디버깅 첫 화면의 IP:포트로 adb connect
   ~/Android/sdk/platform-tools/adb install -r app/build/outputs/apk/release/app-release.apk
   ```
   Tailscale IP 로 페어링해도 되지만, 실제 연결은 같은 와이파이의 mDNS 로 붙었다 (11/19, 갤럭시 S21). 휴대폰을 재시작하면 다시 페어링.

**처음 켤 때**: 연결 설정 창에 LIMO IP 와 포트 9093. 데스크탑 가짜 LIMO 로 볼 때는 데스크탑 IP(또는 Tailscale IP)와 9093.

## 남은 일
1. 실물 LIMO 에서 `app-bridge-up` 뒤 휴대폰으로 연결·지도 확인 (리드 입회 때)
2. 실행기 2번 테이블·2명 지원은 실행기 60affca 에 들어감 → 실물에서 앱 주문으로 확인
3. 갤럭시 탭 가로 화면 확인
