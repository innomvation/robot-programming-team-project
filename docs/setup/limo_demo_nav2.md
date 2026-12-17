# 시연 실행기 주행을 Nav2 로 (11/19, 리드 지시)

**결론:** 실행기(`demo_runner.py`)는 "어디에 설지(목표 자세)"만 정하고, 가는 길과 장애물 피하기, 막혔을 때 다른 길 찾기는 Nav2 가 한다.
마지막 평행 주차(간격 3 cm)와 줄 맞추기는 지금처럼 실행기가 닫힌 고리로 한다. 설정 `nav.backend: nav2 | legacy` 로 켜고 끈다 (기본 legacy).

## 왜 바꾸나 (11/19 실물 실패)

`~/limo_logs/20261119_151842_live/`: 식기함을 찾으러 빈 쪽으로 가다가 앞 0.53 m 사무용 의자 다리에서 깊이 정지. "막힘 → 지도에 넣고 다른 길"을 4번 했지만 매번 같은 목표·같은 길이었다.
코드를 보니 원인은 두 가지였다.

1. 예전 지역 지도(`OccGrid`)는 **라이다만** 넣는다. 의자 다리(바닥 위 0~10 cm)는 라이다 높이 아래라 지도에 안 들어가고, 깊이 카메라 정지만 걸린다. 그래서 다시 계산해도 같은 길이 나온다.
2. 깊이 정지는 남은 이동 거리와 상관없이 앞 0.6 m 를 본다 (그날 남은 거리 0.17 m).

같은 장면을 가짜 세상에서 그대로 재현했다 (아래 시험). Nav2 는 라이다 + 깊이 점구름을 3D voxel costmap 에 넣고 1 Hz 로 길을 다시 계산하므로, 의자 다리가 지도에 들어가 오른쪽으로 돌아간다.

## 고른 구성과 근거

| 부분 | 고른 것 | 근거 (출처) |
|---|---|---|
| 지역 계획기 | MPPI (`DiffDrive`, 20 Hz, batch 1000, 시각화 끔) 앞에 RotationShim (길과 45° 넘게 틀어지면 먼저 제자리 회전) | 아래 "MPPI 와 DWB", Rotation Shim 문서 [13] |
| 전역 계획기 | NavFn (A*) | Jazzy `nav2_bringup` 기본값 [2] |
| 지역 costmap | `odom` 틀 rolling 3 x 3 m, 0.05 m, VoxelLayer (라이다 + 깊이), 등록 가구 StaticLayer, inflation 0.40 m | REP-105: `odom` 은 끊김 없이 이어져 가까운 감지·행동에 맞음 [6], VoxelLayer = 점구름 3D 장애물 [4] |
| 전역 costmap | `map` 틀 rolling 10 x 10 m, 정적 지도 없음, 같은 층들 | Nav2 GPS 튜토리얼 `nav2_no_map_params.yaml` 이 같은 방식 (정적 지도 없이 rolling 전역 costmap) [5] |
| 위치 추정 | 실행기가 가구로 고친 자세(`anchor`)를 `map->odom` TF 로 20 Hz | REP-105: 위치 추정 부품이 `odom->base_link` 를 받아 `map->odom` 을 낸다 [6]. 벽 지도·AMCL 은 못 씀 (벽 없는 강의실) |
| 막혔을 때 | BT: 1 Hz 다시 계산 + 복구(지역 costmap 지우기 → 3 s 기다림 → 0.15 m 후진). Spin 은 뺌 | Nav2 기본 트리 `navigate_to_pose_w_replanning_and_recovery.xml` 을 따름 [2] |
| 안전 | collision_monitor (라이다 + 깊이, 정지·감속 구역) → 실행기 안전 검사 → `/cmd_vel` | collision_monitor 문서 [7] |

### MPPI 와 DWB 중 MPPI

- LIMO 는 4륜 차동(스키드)이라 옆으로 못 간다. MPPI `motion_model: DiffDrive` 가 바로 이 모델이다 [1]. DWB 도 차동을 지원하지만 Jazzy 기본 설정은 MPPI 다 [2].
- MPPI 는 샘플 궤적 여러 개를 costmap 비용으로 골라 장애물 둘레를 부드럽게 돈다 (Williams 외 2017 [8], Nav2 구현 설명 [9][10]). DWB 는 Dynamic Window 방식 [11] 으로 가볍지만 비평가(critic) 조정이 많이 필요하다.
- **Jetson 부하가 MPPI 의 약점이다.** 문서 수치는 "4세대 i5 에서 100 Hz 넘게" [1] 이고, Jetson Orin 에서 55~60 Hz·코어 반 개는 Eigen 으로 다시 쓴 판(Rolling·Kilted) 수치다. 이 판은 Jazzy 로 백포트되지 않았고, 옛 xtensor 판보다 45~50 % 빠르다 [3]. 그래서 Jazzy 에서는 같은 설정에 대략 코어 1개쯤 든다고 보고 (추정), 주기를 20 Hz 로 낮추고 batch 1000·시각화 끔으로 잡았다. Orin Nano + JetPack 6 에서 MPPI 바이너리가 돈다는 보고는 있다 [12].
- 부하가 실제로 모자라면 같은 costmap·BT 그대로 `FollowPath` 만 DWB 로 바꾸면 된다 (대안).

### 이번에 시험으로 찾은 설정 (근거: 의자 장면 재현)

- VoxelLayer **층 전체** `min_obstacle_height` 기본값이 0.0 (= base_link 높이)이라, 바닥 위 10 cm 아래 의자 다리가 전부 빠졌다. -0.10 으로 둔다.
- 깊이 점구름의 바닥 점으로 지우기(clearing)를 하면, 바닥으로 가는 빔이 5 cm 칸의 낮은 칸을 지나며 의자 다리 표시를 지운다. 그래서 깊이는 바닥 위 4 cm ~ 0.40 m 점만 표시·지우기에 쓴다.
- footprint 패딩 3 cm (0.05 m 칸 양자화). 다리가 제대로 표시된 뒤에는 MPPI 원 근사(`consider_footprint: false`, CPU 적음)와 사각 검사(true)의 몸 여유가 같았다 (0.30 m).
- 후진 없는(`vx_min: 0`) MPPI 에 방향까지 맞추라 하면, 목표가 옆·뒤 가까이 있을 때 거의 0 을 내며 맴돌다 "Failed to make progress" 가 났다 (팔 세션 Humble 시험의 같은 메시지와 같은 꼴일 수 있음).
  그래서 Nav2 는 위치만 맞추고(`yaw_goal_tolerance: 3.14`, GoalAngleCritic 뺌), 앞에 RotationShim 을 두어 길 쪽으로 먼저 돌게 했다. 마지막 방향은 실행기가 odom 닫힌 고리로 돈다.
- 가구에서 막 빠진 자리처럼 지금 자리에서 돌면 몸(+쥔 접시)이 가구에 쓸리면, Nav2 전에 실행기의 예전 규칙(`escape_to_turn`: 돌 수 있는 곳까지 곧게)을 쓴다.
- 도착점(대기점) 둘레가 의자·사람으로 막혔으면 예전 규칙대로 같은 줄로 0.1~0.4 m 뒤로 옮겨 보낸다 (가는 중 새로 보이면 다시 보냄). 몸도 안 들어가면 예전과 같이 '길 없음'(자리 실패, 다음 물건).

## 무엇이 어디로 가나

```
실행기 (목표 자세, 가구 등록, 순서)
  ├─ map->odom TF 20 Hz (anchor)
  ├─ /ts/nav2/scan          (/scan 에서 쥔 물체가 가린 빔·carry_self_r 안 제거)
  ├─ /ts/nav2/depth_points  (본체 깊이 8 칸마다, 최대 4800 점, 5 Hz, optical 틀)
  ├─ /ts/nav2/furniture_map (등록 식기함·식탁 직사각형 OccupancyGrid, 바뀔 때만, transient local)
  └─ NavigateToPose (목표 = 자리 뒤 '줄 맞추는 곳' #pre, map 틀)
Nav2: planner(NavFn) + controller(MPPI) -> cmd_vel_nav -> collision_monitor -> /ts/nav2/cmd_vel
실행기 주행 고리 20 Hz: 멈춤 요청·팔 busy·라이다(+가구 모델) 0.25 m 정지(명령 호를 따라) 검사 -> /cmd_vel
도착 뒤: 실행기가 마지막 방향(odom 닫힌 고리) -> 줄 맞추기 -> 곧게 들어가 3 cm 주차 (예전 그대로)
```

- 가구(식기함·식탁)는 상판이 검고 종이컵 다리 4개 위에 얹혀 있다 (사진 `~/limo_logs/scene_photo_1540.jpg`). 라이다에는 다리만, 깊이에는 검은 상판이 안 보일 수 있다.
  그래서 다리 사이를 지나갈 수 있는 곳으로 보면 안 되므로, 등록한 가구 직사각형 전체를 StaticLayer 로 막힌 칸으로 넣는다. 정해진 맵(`geom.use_map`)이면 시작부터 들어간다.
- Nav2 목표는 가구 앞 대기점(`#pre`, 자리 뒤 `look_m` 1.15~1.35 m 의 같은 줄, 판 끝까지 약 0.45 m 넘게)까지만이다. 그 안쪽은 실행기가 한다.
  goal checker 6 cm·0.25 rad, progress checker 15 s 에 15 cm, inflation 0.40 m 은 이 거리에 맞춘 값이다 (대기점이 inflation 안이지만 막힌 칸은 아님).
- Nav2 가 바퀴에 바로 보내지 않는다. 시간 기준 주행은 없다 (Nav2 명령이 0.3 s 넘게 오래되면 0).
  (11/19 밤부터: map->odom·센서 다리·바퀴 문은 늘 켠 ts_localizer·ts_nav_bridge 가 맡는다. 아래 '표준 Nav2 구조')

## 바꾼 파일

- `table_setting_ws/src/ts_demo/nav2/nav2_params.yaml`, `nav2_demo.launch.py`, `bt/navigate_demo.xml` (새로)
- `table_setting_ws/src/ts_demo/scripts/nav2_client.py` (새로, 실행기 ↔ Nav2)
- `table_setting_ws/src/ts_demo/scripts/fake_ros_world.py` (새로, 시험 전용: 가짜 세상을 ROS 토픽으로)
- `table_setting_ws/src/ts_demo/scripts/test_nav2_scene.py` (새로, 의자 장면 재현)
- `demo_runner.py`: `import nav2_client`, `Runner.__init__` 한 줄, `geo_drive` 첫머리 두 줄 (backend 가 nav2 면 Nav2 로). 나머지 그대로.
- `config/demo_runner.yaml`: `nav:` 블록. `deploy_demo.sh`: 새 파일 복사.

## 시험 (데스크탑 Jazzy, 가짜 세상)

**의자 장면** (`test_nav2_scene.py`, 실행기 `geo_drive` 한 번, `feature/limo-demo-runner` 5c7e337 위로 rebase 한 뒤):

| backend | 결과 | 걸린 시간 | 몸과 의자·식탁 최소 거리 | 지나간 길 |
|---|---|---|---|---|
| legacy | 실패: 같은 경유점 (1.38, -0.32) 으로 6번 다시 가다 "깊이: 앞 0.59 m 에 물체" | 30 s | 0.43 m (출발 자리에서 못 움직임) | y 0 ~ -0.02 |
| nav2 | 도착 (목표까지 4.8 cm, 방향 2.1°) | 30 s | 0.32 m | 오른쪽으로 돌아 y 최저 -0.84 |

실물 로그와 같은 꼴(같은 목표·같은 길 반복)이 legacy 에서 그대로 나왔다. nav2 는 깊이로 본 다리 5개가 costmap 에 들어가 오른쪽 빈 곳으로 돌았다.

**기존 회귀 시험** (`demo_runner.py run --fake`, 1명 4개, 씨앗 1~3, stress 배치, 시계 legacy 3배·nav2 2배):

| 바탕 | backend | 씨앗 1 | 씨앗 2 | 씨앗 3 | 놓은 물건 |
|---|---|---|---|---|---|
| rebase 전 (28f8d12) | legacy | 1/4 (식기함 컵 쪽 줄을 의자가 막음) | 4/4, 771 s | 0, 중단 (주차 직진 중 막힘) | 5/12 |
| rebase 전 (28f8d12) | nav2 | 1/4 (같은 원인, 예전과 같은 '길 없음'으로 처리) | 4/4, 1088 s | 0, 중단 (주차 직진 중 막힘) | 5/12 |
| rebase 뒤 (5c7e337) | legacy | 1/4 (같은 원인) | 0, 중단 (주차 직진 중 막힘) | 0, 중단 (회전 검사 막힘) | 1/12 |
| rebase 뒤 (5c7e337) | nav2 | 0, 중단 (주차 직진 중 막힘) | 0, 중단 (쥔 컵이 라이다 가림, 실행기 규칙) | 1/4, 중단 (주차 직진 중 막힘) | 1/12 |

- **Nav2 이동은 6번 실행에서 35번 모두 도착, 실패 0.** 중단은 모두 실행기 쪽 단계(판 앞 곧게 들어가기, 운반 자세 검사)에서 났고, legacy 도 같은 종류로 중단됐다. 몸이 가구에 닿은 것(가짜 세상 '0 cm 안')은 nav2 씨앗 2 의 판 앞 곧게 들어가기 중 한 번(0.2 cm)이고 Nav2 이동 중에는 없었다.
- rebase 뒤 두 backend 모두 크게 떨어진 것은 `feature/limo-demo-runner` 의 주차 쪽 변경(다른 에이전트 진행 중) 때문으로 보인다 (추정, 같은 단계에서 legacy 도 실패).
- nav2 가 씨앗 2 에서 317 s 더 걸렸다. 속도 상한(0.22 m/s)과 RotationShim 회전, 도착 뒤 실행기 방향 맞추기가 더해진 것으로 보인다 (항목별 시간은 안 쪼갬).
- 시험 중 고친 것: 위 "이번에 시험으로 찾은 설정" 6가지가 모두 이 회귀 시험과 의자 장면에서 나온 것이다.

## 예상 부하 (Jetson Orin Nano 8 GB)

데스크탑(Ryzen 5 7500F)에서 잰 값과, 그로부터의 **추정**이다. LIMO 에서 아직 안 쟀다 (적용 순서 3 에서 잰다).

- Nav2 프로세스(노드 5개를 한 컨테이너에): RSS 약 110~115 MB (x86, 가짜 세상 시험 중 3개 측정). arm64 도 비슷하다고 본다 (추정). 따로 띄우면(노드마다 프로세스) 노드당 수십 MB 씩 더 든다.
- Nav2 CPU: 시계 2배(제어 실제 40 Hz)에서 코어 하나의 11~15 % → 1배(20 Hz)면 약 6~8 %. Orin Nano(A78AE 1.5 GHz)는 코어당 3~4배 느리다고 보면 **코어 하나의 20~30 %** (추정). Jazzy MPPI 는 xtensor 판이라 Eigen 판 수치 [3] 보다 무겁다.
- costmap: 지역 60 x 60 칸, 전역 200 x 200 칸, voxel 8 층 → 수백 KB.
- 실행기 쪽 추가: map->odom TF 20 Hz, 스캔 다시 내기 10 Hz, 깊이 4800 점 5 Hz (numpy), 가구 지도는 바뀔 때만. 깊이는 이미 RosIO 가 받는 메시지를 다시 쓰므로 구독을 늘리지 않는다. 수 % 와 수십 MB 이하로 본다 (추정).
- 오늘 남은 메모리 118 MB 까지 떨어진 적이 있어서, Nav2 를 켜기 전에 `free -m` 으로 300 MB 넘게 남는지 본다. 모자라면 같은 컨테이너의 다른 시험 노드(rviz 등)를 끈다.

## Humble 에서 같은 설정을 쓰면 다른 점 (지금 LIMO 호스트)

- bt_navigator: Humble 은 `plugin_lib_names` 에 BT 노드 라이브러리를 다 적어야 하고 `navigators` 파라미터가 없다. BT XML 은 BehaviorTree.CPP v3 형식이라 `BTCPP_format="4"` 와 `error_code_id`·`WouldAControllerRecoveryHelp` 같은 노드가 없다 → BT 파일을 따로 둬야 한다.
- collision_monitor: Humble 은 `min_points` 대신 `max_points`(그 값 이상이면 동작, 의미가 1 다름), `points` 는 문자열이 아니라 숫자 목록.
- controller_server: `costmap_update_timeout` 이 없다. MPPI 는 Humble 에도 있으나 xtensor 판이고 critic 일부 파라미터(`PathAngleCritic.mode` 등)가 다르다.
- costmap(VoxelLayer, StaticLayer, rolling) 과 실행기 쪽(`nav2_client.py`, NavigateToPose)은 그대로 쓸 수 있다. 결과의 `error_code` 는 Humble 에 없어서 길 없음/막힘 구분이 안 된다 (둘 다 막힘으로 처리됨).
- 팔 세션의 Humble 시험(11/19, 켜는 데 2분, "Failed to make progress" 반복)은 목표가 식탁에 너무 가까웠을 수 있다. 이 판은 대기점까지만 Nav2 로 가고, 노드 5개를 한 프로세스에 넣어 켜는 시간을 줄였다.

## LIMO 적용 순서와 위험

LIMO 에는 이번에 접속하지 않았다. 아래는 Jazzy 컨테이너(`~/rpt-limo-jazzy`, `feature/limo-jazzy-port`, 절차서 9절 ts_apps) 이전이 끝난 뒤의 순서다.

1. 이미지에 `ros-jazzy-navigation2`·`ros-jazzy-nav2-bringup` 이 들어갔는지 확인 (다른 에이전트 작업). 이 설정은 그 밖에 `nav2_rotation_shim_controller`·`nav2_mppi_controller`·`nav2_collision_monitor` 를 쓴다 (모두 navigation2 메타 패키지 안).
2. `deploy_demo.sh` 로 `~/ts_demo/nav2/`·`nav2_client.py` 를 복사. `demo_runner.yaml` 의 `nav.backend` 는 legacy 그대로 두고, 시험할 때만 `nav2` 로 바꾼다 (또는 `TS_NAV_BACKEND=nav2`).
3. ts_apps 컨테이너에서 `ros2 launch ~/ts_demo/nav2/nav2_demo.launch.py` → `ros2 lifecycle get /bt_navigator` 가 active 인지, 켜는 시간·`top` CPU·`free -m` 을 적는다. 실행기가 아직 안 떠서 costmap 이 map->odom 을 기다리는 경고는 정상이다.
   다만 기본값(`initial_transform_timeout` 60 s)이면 그 안에 실행기가 안 뜰 때 global_costmap 활성화가 실패하고 lifecycle_manager 가 bringup 을 멈춘다
   (11/19 LIMO 실측: 켠 뒤 65 s 에 실행기 → planner·behavior·bt_navigator·collision_monitor 가 inactive 로 남음). 그래서 global_costmap 에 3600 s 를 넣었다.
   데스크탑 확인: map->odom 을 75 s 늦게 내도 나온 지 0.4 s 안에 전부 active.
4. 바퀴 안 움직이는 확인: 실행기를 DRY 로 띄우면 Nav2 를 쓰지 않는다 (예전 drive_to). 그래서 실물 첫 시험은 들어 올린 상태 대신, 넓은 곳에서 `--steps holder --items plate` 한 번, 사람이 비상 정지(`/ts/demo/stop`)를 들고.
5. 그다음 의자 장면(오늘 실패한 것)을 실물로: 식기함 가는 길 앞에 사무용 의자, 오른쪽 비움.

위험과 대책:

- **CPU·메모리**: Jetson 에서 MPPI 가 20 Hz 를 못 맞추면 `Control loop missed its desired rate` 가 뜬다 → `batch_size` 를 줄이거나 `controller_frequency`·`model_dt` 를 10 Hz·0.1 로, 그래도 안 되면 `FollowPath` 의 primary 를 DWB 로 (costmap·BT 는 그대로).
- **깊이 오탐**(밝은 바닥): 깊이 점이 costmap 에 바로 들어가므로, 오탐이 있으면 없는 장애물을 피해 돌아간다 (멈추지는 않음). 깊이 오탐 고치기는 다른 에이전트 작업이며, 고친 필터를 `nav2_client._pub_depth` 에도 같이 넣어야 한다.
- **검은 상판**: 상판은 깊이에 안 나올 수 있다. 등록 안 된 가구는 다리만 보여서 다리 사이를 지나갈 수 있는 곳으로 볼 수 있다 → 정해진 맵을 쓰고(시작부터 가구 직사각형이 costmap 에), 찾기 중에도 등록되는 즉시 들어간다.
- **손으로 옮긴 뒤 틀린 odom**: Nav2 는 실행기의 map->odom 을 그대로 믿는다. 출발 위치 맞추기(다른 에이전트 작업)가 먼저 끝나야 한다.
- **Nav2 가 안 떠 있으면** 실행기가 `server_wait_s`(30 s) 뒤 중단한다 (legacy 로 몰래 바꾸지 않음).
- **시계**: Nav2 는 LIMO 시계를 쓴다 (use_sim_time false). 실행기와 Nav2 가 같은 컴퓨터라 시각 차이는 없다.

## 표준 Nav2 구조 (11/19 밤, 리드: "Jazzy Nav2 에서 원래 되는 기능은 LIMO 에서도 그대로")

결론: map->odom·센서 다리·바퀴 문을 실행기 밖의 **늘 켠 노드 두 개**로 옮겼다. 그래서 실행기가 꺼져 있어도 RViz 의 Nav2 기능
(Nav2 Goal, Nav2 패널 출발·일시정지·취소·waypoint, 2D Pose Estimate, 2D Goal Pose, costmap·plan 표시)이 그대로 된다.
예전(목표 대기 모드 `demo.sh goto` + `/ts/nav/goal`)은 실행기가 켜져 있어야만 map->odom 이 나와서 Nav2 가 목표를 거절했다. 그 길은 **예비**로 남긴다.

```
부팅 (limo_jazzy.sh boot): 센서(arm_tf:=true) -> ts_localizer + ts_nav_bridge -> Nav2 -> 음성 -> 앱 rosbridge 9093

ts_localizer (nav2/ts_localizer.py, 위치 추정 = AMCL 자리)
  in : /odometry/filtered, /scan, /initialpose(RViz 2D Pose Estimate), /ts/localizer/correction·furniture(실행기), /ts/nav2/self_mask
  out: /tf map->odom 20 Hz (+0.2 s 미래 시각), /ts/localizer/map_to_odom (PoseStamped 2 Hz, 앱용), /ts/localizer/state, /ts/nav2/furniture_map
ts_nav_bridge (nav2/ts_nav_bridge.py)
  /scan -> /ts/nav2/scan (쥔 물체 가림 제거), 깊이 -> /ts/nav2/depth_points 5 Hz, footprint
  /ts/nav2/cmd_vel (collision_monitor 출력) -> [문] -> /cmd_vel   실행기가 주행 중이면 문을 닫고 실행기가 보냄
Nav2 (nav2_demo.launch.py): /goal_pose·navigate_to_pose·navigate_through_poses·follow_waypoints (표준 입구 그대로)
실행기 (demo_runner.py): 시작할 때 ts_localizer 값을 anchor 로 받고, 가구로 고친 anchor 를 /ts/localizer/correction 으로 넘김.
  사람이 2D Pose Estimate 로 맞추면 그 값을 따라감 (LocLink, scripts/nav2_client.py)
```

### 왜 이렇게 했나 (근거)
- **map->odom 은 위치 추정 노드 하나가 늘 낸다.** REP-105 는 map->odom 을 위치 추정 부품이 낸다고 정한다 (출처 6). Nav2 에서 그 자리는 AMCL 이다.
  우리는 정적 지도가 없어서 AMCL 대신, 실행기의 가구 기반 위치 맞추기(`Runner.motion_track`: 길이를 그대로 잰 변·모서리·다리, 등록 위치 0.3 m·15° 안, 한 장이면 절반만)를
  같은 규칙으로 꺼냈다. 가구 하나만 보이면 그 가구가 옮겨졌을 수 있어서, 실행기가 이번에 확인한 가구이거나 고칠 양이 10 cm·5° 안일 때만 쓴다.
- **20 Hz, 0.2 s 미래 시각.** Nav2 AMCL 은 map->odom 을 `transform_tolerance`(기본 1.0 s) 만큼 미래 시각으로 낸다. 파라미터 설명은
  "Time with which to post-date the transform that is published, to indicate that this transform is valid into the future" 이다 (출처 14).
  그러면 odom->base_link 가 조금 늦어도 map->base_link 를 찾을 수 있다. 우리는 20 Hz 로 내므로 0.2 s 면 충분하다.
- **값이 튀지 않게.** 가구로 고친 값은 초당 0.10 m·6° 까지만 따라간다. 0.30 m·15° 넘게 바뀌면(2D Pose Estimate 등) 바로 바꾼다.
  REP-105 도 map 틀은 끊길 수 있다고 한다. 큰 변화 뒤의 길은 BT 가 1 Hz 로 다시 계산하므로(`RateController hz=1.0`) 1 s 안에 새 길이 된다.
- **/goal_pose 는 Nav2 기본 동작이다.** Jazzy `NavigateToPoseNavigator` 는 `goal_pose` 토픽을 구독해서 "topic-based goal published from rviz" 를 받는다 (출처 15, 소스 navigate_to_pose.cpp 49~52행).
- **waypoint.** Nav2 패널의 waypoint 모드는 `follow_waypoints`(waypoint_follower)를, Nav Through Poses 모드는 `navigate_through_poses` 를 쓴다.
  그래서 둘 다 켰다 (nav2_bringup 기본 설정 그대로, 출처 2). through-poses BT 는 기본 트리에서 Spin 만 뺐다.
- **회복 BT 에 Spin 이 없다.** 가구 옆에서 제자리로 크게 돌면 몸이나 쥔 물체가 가구를 친다 (11/18 식기함을 쓰러뜨림). 그래서 회복은 지역 costmap 지우기, 3 s 기다리기, 0.15 m 후진만 쓴다.
  11/19 20:27 실물에서 제자리 회전이 많았던 것은 Spin 때문이 아니다. RotationShim(길 방향과 45° 넘게 다르면 먼저 돎)과 MPPI 가 돌았고, 'Failed to make progress' 7 번 뒤 그 회복을 되풀이했기 때문이다.
- **바퀴 문(ts_nav_bridge).** Nav2 가 바퀴에 바로 보내지 않는 원칙은 그대로다. 문은 실행기와 같은 규칙으로 막는다: 팔 busy·팔 상태 안 옴, 명령 호를 따라 0.25 m 안의 라이다 점, 명령이 0.3 s 넘게 오래됨, `/ts/demo/stop`(Nav2 목표를 모두 취소함).
  문은 Nav2 명령이 올 때만 /cmd_vel 을 낸다. 그래서 safe_move 같은 다른 명령과 다투지 않는다.

### 11/19 20:27 실물 실패에서 고친 것
| nav2.log 에 나온 것 | 원인 | 고친 것 |
|---|---|---|
| `Extrapolation Error` 136 번 (요청 시각 852.445 고정, 첫 map->odom 852.878) | map->odom 이 실행기가 목표를 받은 뒤에야 나오기 시작했다. 그래서 목표 시각의 TF 가 없었다. 고정 시각으로 찾는 곳은 확인 필요 | ts_localizer 가 부팅 때부터 늘 낸다. 가짜 세상 시험에서 0 번 (아래) |
| `Inconsistent configuration in collision checking` | costmap 은 footprint(사각)인데 MPPI CostCritic 은 `consider_footprint: false`(원). Jazzy cost_critic.cpp 는 둘이 다르면 경고한다 | `consider_footprint: true` 로 몸 모양을 하나로 |
| `Control loop missed its desired rate` 91 번 (5.4~19 Hz) | MPPI batch 1000·50 단계가 Jetson 에서 무겁다. 실행기 파이썬도 같이 돌았다 | batch 600, 40 단계 (2.0 s 앞), 20 Hz 유지 |
| local_costmap `static costmap layer, no map received` | 가구 판(/ts/nav2/furniture_map)을 실행기만 냈다 | ts_localizer 가 늘 낸다 (가구가 없으면 빈 판). 층은 남긴다: MPPI 는 지역 costmap 만 보므로 빼면 라이다에 안 보이는 검은 스커트에 다가간다 |

### 데스크탑 RViz 직접 연결 (Tailscale)
- `bash ~/limo_viz/start.sh` 는 도메인 53, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `ROS_STATIC_PEERS=<LIMO Tailscale IP>`, Fast DDS XML(`nav2/rviz/fastdds_desktop_peers.xml`)로 켜고 `limo_nav2.rviz` 를 연다.
  예전 9091 중계는 `start.sh relay` 로 남겼다.
- `ROS_STATIC_PEERS` 는 Jazzy 공식 기능이다. 세미콜론으로 주소를 나열하고, 다른 컴퓨터끼리는 어느 한쪽에만 있어도 서로 찾는다. 다만 상대가 `OFF` 이면 안 된다 (출처 16).
  LIMO 쪽에도 `TS_STATIC_PEERS`(limo_jazzy.env)로 데스크탑 IP 를 넣었다.
- **고정 피어만 주면 LIMO 노드가 4 개만 보였다.** Fast DDS 는 포트 없는 초기 피어에는 participant ID 0 ~ `maxInitialPeersRange`-1 에만 알린다 (출처 17).
  기본값은 4 이다 (Fast DDS 2.14 `TransportInterface.h` 의 `s_maximumInitialPeersRange = 4`). LIMO 에는 프로세스가 40 개 가까이 있다.
  그래서 데스크탑 XML 에서 64 로 올렸다. 그 뒤 노드 40 개·토픽 138 개가 다 보였다 (11/19 실측). Discovery Server 는 쓰지 않았다: LIMO 의 모든 참여자(팔 컨테이너 포함)를 서버 클라이언트로 바꿔야 하기 때문이다.
- 영상: RViz Image 디스플레이의 Transport Hint 를 `compressed` 로 둬서 `/camera/color/image_raw/compressed` 만 받는다.
  그래도 기본으로는 꺼 두었다. Tailscale 이 DERP(tok) 중계(70 ms)라서 영상을 켜면 다른 토픽까지 1.1~1.5 s 밀린다. 끄면 odom 30 Hz 가 0.05 s, /scan 10 Hz 가 0.14 s 다 (11/19 실측).
- 실물 결과 (11/19 20:52): 데스크탑에서 `/goal_pose`(지금 자리)를 보냈다. 받음 +0.08 s, 길 +0.09 s, 'Goal succeeded' +0.12 s 였고, 외삽 오류 0 번, /cmd_vel 0 개였다.
  부하는 Nav2 컨테이너 47 %·129 MB, ts_nav_bridge 24 %·164 MB, ts_localizer 18 %·175 MB 다 (자세한 것은 limo_jazzy_port.md 13-4).
- 앱(9093)에는 /tf 를 열지 않고 `/ts/localizer/map_to_odom`(2 Hz + 바뀔 때)만 연다. 표준 `tf2_web_republisher` 는 ROS 1 패키지이고 Jazzy 판은 확인 필요다.
  그래서 메시지 하나짜리 작은 토픽을 골랐다. 앱이 필요한 것은 map->odom 하나뿐이기도 하다.

### 보안: 데스크탑이 /cmd_vel 을 보낼 수 있게 됨
- 직접 연결하면 도메인 53 에 붙은 누구나(데스크탑 RViz 포함) `/cmd_vel` 을 낼 수 있다. limo_base 는 `/cmd_vel` 을 그대로 바퀴로 보낸다.
  Nav2 출력은 collision_monitor 와 ts_nav_bridge 문을 지나지만, RViz 의 teleop 패널이나 `ros2 topic pub /cmd_vel` 은 이 문을 지나지 않는다.
- 지금 막고 있는 것: Tailscale 안(사설망)에서만, 도메인 53 에서만 된다. 데스크탑 쪽은 LOCALHOST + 고정 피어라 같은 와이파이의 다른 PC 와는 섞이지 않는다.
  우리 RViz 설정에는 teleop 패널이 없다.
- 근본 해결(남은 일): limo_base 입력을 `/cmd_vel` 대신 문 뒤 토픽(예: `/ts/base/cmd_vel`)으로 remap 하고, ts_nav_bridge·실행기·safe_move 만 그 토픽을 내게 한다.
  센서 launch 와 실행기·safe_move 를 같이 바꿔야 해서 이번에는 하지 않았다.

### 시험 (데스크탑, 가짜 세상)
- `python3 test_nav2_scene.py nav2`: ts_localizer·ts_nav_bridge·Nav2 를 `use_sim_time:=true` 로 같이 띄운다. 결과는 도착(오차 5.2 cm), 몸 최소 간격 0.204 m, `Extrapolation` 0 번, `Inconsistent` 0 번, 주기 놓침 0 번.
  같은 장면을 예전 구조(35e0250)로 돌리면 오차 3.6 cm, 73.7 s 이고, 이번 구조는 107.7 s 다. MPPI 를 가볍게 한 만큼 느리다.
  실물에서 잰 주기를 보고 batch 를 다시 정한다.
- `demo_runner.py run --fake --items plate` (ROS 없는 가짜 세상): 예전 구조와 결과가 같다 (둘 다 seed 1 에서 실패, LocLink 는 ROS 노드가 없으면 안 생김).

## 식기함 자리 (11/19 밤)
식기함 자리는 `holder` 하나다 (예전 `holder_plate`·`holder_cup` 없음). 위치는 옆면 위 앞뒤 위치 s 이고, 처음에는 옆면 가운데로 Nav2 가 출발점까지 데려가고 실행기가 park_side 로 붙는다.
옮겨 서기(팔 reach 만큼 s 바꾸기)는 판 옆에서 실행기가 직접 짧게 움직이므로 Nav2 를 쓰지 않는다. 자세한 흐름은 `limo_demo_runner.md` "식기함 자리 하나".

## 출처

1. Nav2 문서, *Model Predictive Path Integral Controller* (Jazzy): https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/mppi_controller/configuring_mppic/ — "measured to run at 100+ Hz on a modest Intel processor (4th gen i5)", batch "1000 @ 50 Hz or 2000 @ 30 Hz", `model_dt` = 제어 주기, motion_model DiffDrive/Omni/Ackermann.
2. navigation2 1.3.13 (Jazzy) `nav2_bringup/params/nav2_params.yaml` 와 `nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml` (데스크탑 `/opt/ros/jazzy/share/...`, https://github.com/ros-navigation/navigation2/tree/jazzy): 기본 controller `nav2_mppi_controller::MPPIController`, planner NavFn.
3. Open Robotics Discourse, *[Nav2] Speedups in MPPI & Smac Planner* (2025-01-21): https://discourse.openrobotics.org/t/nav2-speedups-in-mppi-smac-planner/41667 — Eigen 판은 Rolling·Kilted 만, 45~50 % 빠름, Jetson Orin 55~60 Hz·코어 반.
4. Nav2 문서, *Costmap 2D* (Jazzy): https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/ — `rolling_window`, VoxelLayer "3D obstacle detection using pointclouds".
5. ros-navigation/navigation2_tutorials, `nav2_gps_waypoint_follower_demo/config/nav2_no_map_params.yaml`: https://github.com/ros-navigation/navigation2_tutorials/blob/master/nav2_gps_waypoint_follower_demo/config/nav2_no_map_params.yaml — 정적 지도 없이 `global_frame: map`, `rolling_window: True`.
6. REP-105, *Coordinate Frames for Mobile Platforms*: https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst — `odom` 은 끊김 없음, `map` 은 끊길 수 있음, 위치 추정 부품이 `map->odom` 을 냄.
7. Nav2 문서, *Collision Monitor* (Jazzy): https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/collision_monitor/ 와 `nav2_collision_monitor/params/collision_monitor_params.yaml`.
8. G. Williams, et al., "Information Theoretic MPC for Model-Based Reinforcement Learning," ICRA 2017 (MPPI).
9. S. Macenski, F. Martín, R. White, J. Ginés Clavero, "The Marathon 2: A Navigation System," IROS 2020.
10. S. Macenski, T. Moore, D. V. Lu, A. Merzlyakov, M. Ferguson, "From the desks of ROS maintainers: A survey of modern & capable mobile robotics algorithms in the robot operating system 2," Robotics and Autonomous Systems, 2023.
11. D. Fox, W. Burgard, S. Thrun, "The dynamic window approach to collision avoidance," IEEE Robotics & Automation Magazine, 1997.
12. ros-navigation/navigation2 이슈 #4380: https://github.com/ros-navigation/navigation2/issues/4380 — Jetson Orin Nano (JetPack 6) 에서 MPPI 바이너리 동작, Eigen 판 Jetson Orin 50~60 Hz·코어 약 60 %.
13. Nav2 문서, *Rotation Shim Controller*: https://docs.nav2.org/configuration/packages/configuring-rotation-shim-controller.html 와 튜토리얼 https://docs.nav2.org/tutorials/docs/using_shim_controller.html — 로봇 방향과 길 방향이 `angular_dist_threshold`(기본 0.785 rad) 넘게 다르면 제자리에서 돈 뒤 주 컨트롤러로 넘김.
14. navigation2 jazzy `nav2_amcl/src/amcl_node.cpp`: https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_amcl/src/amcl_node.cpp — `transform_tolerance` 기본 1.0, "Time with which to post-date the transform that is published, to indicate that this transform is valid into the future", `transform_expiration = stamp + transform_tolerance_`.
15. Nav2 API, *NavigateToPoseNavigator* (Jazzy): https://api.nav2.org/nav2-jazzy/html/classnav2__bt__navigator_1_1NavigateToPoseNavigator.html — `goal_sub_`, `onGoalPoseReceived` "topic-based goal published from rviz". 소스 `nav2_bt_navigator/src/navigators/navigate_to_pose.cpp` (jazzy) 의 `create_subscription<PoseStamped>("goal_pose", ...)`.
16. ROS 2 Jazzy 문서, *Improved Dynamic Discovery*: https://docs.ros.org/en/jazzy/Tutorials/Advanced/Improved-Dynamic-Discovery.html (원문 https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Advanced/Improved-Dynamic-Discovery.rst) — `ROS_STATIC_PEERS` "semicolon (;) separated list of addresses", 다른 컴퓨터 표에서 한쪽만 고정 피어여도 연결.
17. Fast DDS 문서, *SIMPLE Discovery Settings*: https://fast-dds.docs.eprosima.com/en/latest/fastdds/discovery/simple.html — 포트 없는 초기 피어는 "every port ranging from participantID zero to the maxInitialPeersRange", *Configuring Initial Peers* (Wi-Fi): https://fast-dds.docs.eprosima.com/en/latest/fastdds/use_cases/wifi/initial_peers.html. 기본값 4 = Fast DDS 2.14.6 헤더 `fastdds/rtps/transport/TransportInterface.h`.
