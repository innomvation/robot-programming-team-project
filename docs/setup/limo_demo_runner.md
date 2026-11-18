# LIMO 혼자 시연 실행기 (demo_runner)

**결론**: 사람이 조종하지 않고 LIMO 위 프로그램 하나가 "식기함 주차 → 접시 집기 → 식탁 주차 → 놓기 → 복귀"를 하도록, 이미 있는 조각을 잇는 얇은 실행기를 만들었다.
가짜 세상(바퀴·라이다·깊이·팔 흉내)에서는 끝까지 성공했다 (159 s, 두 자리 주차 참 오차 0.3 cm·0.3° 안).
실물은 **아직 한 번도 움직이지 않았다** (11/18 메인 세션이 수동으로 시험 중이라 주행·팔 명령 금지). LIMO 에서는 읽기만 하는 `check`·DRY 까지 확인했다.

## 무엇을 재사용했나
| 조각 | 출처 | 실행기에서 하는 일 |
|---|---|---|
| 라이다 다리 찾기·자세 맞추기 (`detect_legs`, `estimate_pose`, `LidarFeed`) | `feature/aruco-align` (PR #56) `lidar_align.py` | 식기함·식탁 다리 모양으로 위치·방향, 멀리 찾기 |
| 평행 주차 제어기 (`run_align`, `LidarAlignController`) | 같은 PR `align_station.py`, `lidar_align.py` | 들어가기(3 cm·3°) → 마지막 맞추기(1 cm·2°, 최대 2번). 값만 덮어씀 |
| 팔 집기·놓기 | `feature/arm-daemon` `wrist_vision_node.py` (`/ts/arm/vision_req` pick·place) | 손목 카메라로 맞추고 잡기·놓기 (실행기는 요청 한 줄만 보냄) |
| 음성 | `ts_voice` say_node (`/ts/say`) | 시작·막힘·실패·완료 안내 (manifest 에 있는 문장만) |
| 바퀴 자세 | wego `teleop_launch` 의 EKF `/odometry/filtered` | 회전·직진 닫힌 고리 |
| 놓을 점·서는 자리 규칙 | 메인 세션 실물 성공값 (place x 0.078, y −0.32), `scenario_layout.seat_pose` | 설정 값 |

라이다 코드는 이 브랜치에 복사하지 않았다. `deploy_demo.sh` 가 `origin/feature/aruco-align` 에서 그대로 꺼내 LIMO `~/ts_demo/nav/` 에 둔다 (PR #56 이 dev 에 합쳐지면 경로만 바꾼다).
새로 쓴 것: `demo_runner.py`(순서·안전·센서 잇기), `test_demo_fake.py`(가짜 세상), `demo.sh`, `deploy_demo.sh`, 설정 파일.

**안 쓴 것과 이유**
- Nav2: LIMO 에 Nav2·AMCL·slam_toolbox 는 깔려 있지만, 지금 실습실 배치의 지도가 없다 (`wego_2d_nav/maps/map.yaml` 은 다른 방, `~/maps/room_*` 는 11/07 지도). 지도를 만들려면 SLAM 주행이 필요해서 이번에는 "자리 기록 + 라이다·깊이로 자세 고치기"로 갔다. 지도를 만들면 `drive_to` 를 Nav2 로 바꿀 수 있다.
- 팀 BT (`ts_task_manager`, PR #45): Nav2 액션과 ts_interfaces 액션 서버(Jazzy)를 전제로 한다. LIMO 호스트(Humble)에는 py_bt_ros·ts_interfaces 가 없다. 실행기의 단계 이름을 BT 노드와 맞춰 두었다 (GoTo holder → Align → Pick → GoTo seat → Align → Place → GoTo home). 나중에 단계마다 액션 서버로 감싸면 BT 에 붙는다.

## ROS 연결 (11/18 확인)
호스트 Humble 의 센서·바퀴(`/scan /odom /odometry/filtered /cmd_vel /camera/*`)는 `ROS_LOCALHOST_ONLY=1` 에서만 보이고, 컨테이너(Jazzy, Fast DDS 도메인 0)의 `/ts/arm/*` 와 say_node 의 `/ts/say` 는 `ROS_LOCALHOST_ONLY=0` 에서만 보인다.
게다가 `/ts/arm/status` 는 공유 메모리로는 안 오고 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` 일 때만 왔다 (`/ts/arm/vision` 은 둘 다 옴).
그래서 실행기는 **호스트에서** 돌고, 한 프로세스에 rclpy 컨텍스트를 둘 만든다 (`lo` = 1, `net` = 0, 둘 다 UDPv4). 시험: 8 s 동안 scan 70, odom 104, arm status 34, vision 33 개 받음.
컨테이너 안에 두면 `/cmd_vel` 이 안 보이고, docker exec 다리는 늦고 결과 받기가 번거로워서 고르지 않았다.

## 센서 역할 (리드 11/18)
- 라이다 `/scan`: 식기함·식탁 다리(종이컵) 모양으로 위치·방향, 평행 주차 마지막 맞추기, 진행 방향 장애물 정지 (앞면에서 0.25 m, 폭 ±0.13 m)
- 본체 RGB-D (주행에만): 멀리서(0.5~3 m) 다리 찾기 = 깊이 사진에서 바닥 위 3~12 cm 띠를 "가상 스캔"으로 만들어 같은 다리 찾기에 넣음. 1 m 마다 멈춰서 다시 찾아 자세를 고침.
  다가가기 전 목표 확인 = 라이다로 맞춘 다리 자리에 깊이 다리가 있고 컬러가 흰색이어야 주차 (11/18 사고: 라이다 L자 모양을 식탁으로 봄).
  빠른 주행(> 0.06 m/s) 장애물 = 통로 안 0.6 m 까지의 점 + **검은 판은 깊이가 안 나와서** 지평선 근처 가운데가 40 % 넘게 비면 멈춤 (11/18 사진: 벽 6 %, 쓰러진 검은 판 66 %).
- EKF `/odometry/filtered` (바퀴 + IMU): 모든 회전·직진은 이 값으로 닫힌 고리. 시간으로 돌리지 않는다.
- 손목 카메라: 집기·놓기만 (vision node). 실행기는 손목 카메라를 열지 않고, vision node 가 저장한 사진을 로그로 복사만 한다.

## 안전
- 기본 DRY: 바퀴·팔·음성 명령을 안 보낸다. `--live` 일 때만.
- 모든 바퀴 명령은 한 곳(`send`)을 지난다: 멈춤 요청(`/ts/demo/stop`, Ctrl-C) · 전체 시간 900 s · 팔 busy(또는 상태 안 옴) · 라이다/깊이 장애물 검사. 막히면 멈추고 말한 뒤 10 s 기다리고, 안 풀리면 중단.
- 중단 때: 바퀴 0 을 10번, `/ts/arm/stop`.
- 운반 자세 가림: carry 로 집은 뒤, 집기 전·후 스캔을 비교해 쥔 물체가 가린 라이다 각도를 찾는다. 깊이 카메라 시야(±33°) 안이면 그 각도는 라이다에서 빼고 깊이로 보고, 진행 방향(±70°)인데 시야 밖이면 주행하지 않는다.
- 판 옆에서 바로 돌지 않는다: 자리에는 같은 줄 뒤 0.55~0.65 m 에서 들어가고, 떠날 때는 같은 줄로 0.55 m 앞으로 간 뒤 돈다 (판 윗면은 라이다에 안 보임). 후진은 0.2 m 까지만 (뒤는 라이다 시야 ±110° 밖).
- 제자리 회전 전 반지름 0.22 m 안에 라이다 점이 있으면 안 돈다.

## 쓰는 법 (LIMO 호스트)
```bash
# 데스크탑에서 한 번 (LIMO ~/ts_demo 로 복사)
table_setting_ws/src/ts_demo/scripts/deploy_demo.sh

# LIMO 에서. 1) 자리 기록 (사람/메인 세션이 LIMO 를 그 자리에 세운 뒤, 읽기만)
~/ts_demo/scripts/demo.sh pose home
~/ts_demo/scripts/demo.sh pose holder_plate   && ~/ts_demo/scripts/demo.sh teach holder_plate    # 접시 집기에 성공한 자리
~/ts_demo/scripts/demo.sh pose table1_seat1   && ~/ts_demo/scripts/demo.sh teach table1_seat1    # 놓기에 성공한 자리
~/ts_demo/scripts/demo.sh pose via_table      # (필요하면) 가구를 피해 지날 점. 설정 via 에 이름을 넣는다
~/ts_demo/scripts/demo.sh check               # 토픽·기록·지금 보이는 다리·깊이 장애물 판단
# 2) 계획만
~/ts_demo/scripts/demo.sh dry
# 3) 단계별 실제 실행 (하나씩 성공시키며)
~/ts_demo/scripts/demo.sh live --steps holder               # 식기함 주차만
~/ts_demo/scripts/demo.sh live --steps pick --start-at holder_plate
~/ts_demo/scripts/demo.sh live --steps table --start-at holder_plate
~/ts_demo/scripts/demo.sh live --steps place --start-at table1_seat1   # pick_mode: carry 일 때만
~/ts_demo/scripts/demo.sh live                              # 전체
~/ts_demo/scripts/demo.sh stop      # 언제든: 바퀴 0 + 팔 stop
~/ts_demo/scripts/demo.sh log
```
로그: `~/ts_demo/logs/<시각>_live|dry/` 에 `run.log`, `events.jsonl`(단계별 성공·주차 오차·시간), 본체 사진(주행 단계만), 손목 사진(vision node 가 저장한 것 복사).
가짜 세상 시험 (데스크탑, ROS 필요 없음): `TS_NAV_DIR=<lidar_align.py 폴더> python3 demo_runner.py run --fake`

## 가짜 세상 결과 (데스크탑, 11/18)
odom 을 일부러 틀리게 (출발 5 cm·3°, 직진 3 %, 회전 5 %) 하고 돌렸다.
| 단계 | 결과 | 시간 |
|---|---|---|
| 식기함 주차 (0.65 m 뒤 → 들어가기 → 맞추기) | 참 오차 0.1~0.2 cm, 0.2° | 36 s |
| 집기 (carry, 가짜 팔) | 성공 | 1 s |
| 식탁 주차 (경유점 → 1 m 마다 깊이+라이다로 자세 고침 → 주차) | 참 오차 0.2 cm, 0.1° | 43 s |
| 놓기 (가짜 팔) | 성공 | 1 s |
| 복귀 (경유점에서 식기함 다리로 자세 고침) | 출발점과 8.8 cm, 9° 차이 | 55 s |
| 전체 | 성공 | 159 s |

가짜 세상에서 찾은 것: 다리 두 개가 라이다에서 같은 방향으로 겹치는 자리는 `lidar_align` 의 길 검사("다리가 가려짐")에 걸려 주차를 못 한다 → 실물에서 `teach` 뒤 `check` 로 "다리 n/4" 가 3 이상인지 본다.
직선으로 가면 가구를 가로지를 수 있다 → 장애물 정지가 막았고, 경유점(`via`)을 넣어 피했다.

## 실물에서 확인한 것 (읽기만, 11/18 18:2x)
- `check`: 자세·스캔(248 빔)·깊이(640×480)·팔 상태(busy False)·손목 노드 결과 모두 받음. 바닥 높이 = base_link −0.105 m.
- DRY: 시작 자리에서 오른쪽 0.20 m 에 판 같은 직선이 있어 "회전 반지름 0.22 m 안에 점" 으로 회전을 거부하고 10 s 뒤 중단 (의도대로).
- 실행기 CPU 약 38 % (깊이 사진을 계속 받음).

## 남은 일 (확인 필요)
- 자리 기록·다리 가르치기: 메인 세션이 성공한 자리에서 `pose`·`teach` 를 해야 실물 실행을 시작할 수 있다.
- 실물 주행 시험: 식기함 주차만 → 집기 → 식탁 주차 → 놓기 순서로.
- 깊이 "검은 물체" 판단은 사진 2장으로 정한 값이다. 바닥 반사·조명에 따라 잘못 멈출 수 있다.
- 깊이 카메라는 약 0.2 m 보다 가까우면 못 본다. 그래서 느린 주차(0.05 m/s)는 라이다만 본다.
- 판 윗면(16 cm)은 라이다에 안 보인다. 판 옆 회전은 들어가는 거리(approach)·떠나는 거리(depart)로만 막는다 → 실제 배치에서 값 확인.
- `pick_mode: carry` 와 `place` 는 팔 세션이 만드는 중이다. 지금 기본 `put` 은 집고 되놓기라 식탁 쪽 place 는 건너뛴다.
- 컵·숟가락·젓가락: 실행기 순서는 물건 목록만 늘리면 되지만, 팔 쪽 기준(preset)·자리별 놓을 점이 아직 없다.
