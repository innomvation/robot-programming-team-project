# LIMO 안에서 BT 돌리기 (11/25)

데스크탑 없이 LIMO 혼자 태블릿 주문(`/ts/order`)을 받아 끝까지 하려고, BT 를 LIMO 의 `ts_apps` 컨테이너 안에서 돌린다.

LIMO 에 놓는 모양 (`~/ts_demo/bt/`, 컨테이너 안에서도 같은 경로):

| 경로 | 무엇 |
|---|---|
| `run_bt_limo.sh` | 이 폴더의 실행 스크립트. `limo_jazzy.sh bt-up` 이 부른다 |
| `py_bt_ros/` | BT 실행 틀 (`~/py_bt_ros` 사본) |
| `ts_task_manager/` | 이 패키지 (scenarios, config, scripts) |
| `ws/install/` | `ts_interfaces` 빌드 결과 (컨테이너 안에서 `colcon build --packages-select ts_interfaces`) |
| `pylib/pygame/` | 이 폴더의 pygame 대역. `ts_apps` 에는 pip·pygame 이 없고, py_bt_ros 는 화면을 안 켜도 `pygame.time.Clock` 으로 tick 간격을 맞춘다 |

- 출발 자리·홈 = 주문을 받은 순간의 LIMO map 자리 (LIMO 를 출발 자리에 두고 주문).
- 가구 지도에 식기함·주문한 식탁이 없으면 `FindFurniture` 가 `/ts/find_furniture` (rpt-demo `ts_demo/nav2/ts_furniture_finder.py`) 를 부른다.
- 흉내 팔 서버 (`mock_servers.py`) 는 **기본으로 켜지 않는다** (11/26: 예전 `MOCK_ARM` 기본값 1 때문에 실물에서 흉내 서버가 같이 켜졌음). 팔 없이 주행만 시험할 때만 `MOCK=1 bash run_bt_limo.sh` 로 직접 켜고, 그때 로그에 큰 경고가 찍힌다. `MOCK_ARM` 은 무시한다.
- BT 단계 `/ts/phase` (`drive`·`arm`·`idle`, transient_local): Nav2 쪽 `ts_dock_detector` 는 `arm` 동안 라이다 계산을 쉰다. 팔 쪽은 `drive` 동안 쉴 수 있다.
- Jetson CPU: 파이썬 TF 수신기를 쓰지 않는다 (map 자리 = `/ts/localizer/map_to_odom` ∘ odom). 노드마다 타이머를 만들지 않는다.

## 진짜 팔 다리 (11/26)

- `run_bt_limo.sh` 는 `MOCK=1` 이 아니면 `ts_task_manager/scripts/ts_arm_bt_bridge.py` 를 같이 켠다 (로그 `/tmp/ts_arm_bridge.log`). 다리는 BT 가 부르는 `/ts/find_object`·`/ts/pick_object`·`/ts/place_object`·`/ts/fold_arm`·`/ts/carry_arm`·`/ts/check_setting`·`/ts/relocalize` 를 하민 팔 데몬·손목 노드의 JSON (`/ts/arm/vision_req`, `/ts/arm/traj`, `/ts/arm/status` …) 으로 바꾼다. 흉내 서버와 같은 이름이라 둘은 절대 같이 켜지 않는다.
- 팔 모드: `ARM_OFF=1` = 팔 끔 (팔에 아무것도 안 보내고 주행만), `SKIP_PICK=1` = 집기·놓기 건너뜀 (scan 은 진짜 팔로, 식탁·홈까지). 켤 때 `=== BT 팔 모드: …` 줄이 찍힌다.
- 팔 데몬 잠금: `arm_daemon.yaml` 의 `lock_name_prefixes` (`/ts/pick_object` …) 와 `lock_nodes` (`space_bt_bridge`) 때문에 BT 가 켜져 있으면 팔 데몬이 궤적을 거부한다 (`locked`). 다리는 이 경우 이유와 함께 실패하고, 이미 주행 자세면 접기만 성공으로 본다. 진짜 팔로 집으려면 하민과 정해 팔 컨테이너의 데몬을 `ARMD_LOCK_NAME_PREFIXES=` `ARMD_LOCK_NODES=` 로 켜야 한다 (확인 필요).
- 시험: `scripts/test_bridge.sh` (가짜 팔 `fake_arm_daemon.py` 가 진짜 팔 JSON 약속을 말함).
