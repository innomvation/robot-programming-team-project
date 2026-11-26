# 주행 중 팔 쪽 부하 줄이기 (/ts/phase) — 11/26 유하민

리드 요청: LIMO 부하(load 8~9) 때문에 주행과 팔을 번갈아 쓴다. BT 가 `/ts/phase` (std_msgs/String, transient_local) 로 `drive` / `arm` / `idle` 을 낸다.
대기 중 손목 노드 CPU 48 %, arm_daemon 41 % (리드 측정).

## 바꾼 것 (브랜치 `feature/arm-phase-lean`)

| 프로그램 | `drive` 이고 놀 때 | 그대로 도는 것 |
| --- | --- | --- |
| `arm_daemon.py` | `/joint_states` 구독을 끈다 (위치·그리퍼는 `controller_state` 로 받는다). 경보(`/dynamic_joint_states`)는 1 s 쉬고 한 개 받기를 되풀이한다 (약 1~2 s 마다 한 번). `/ts/arm/status` 는 1 Hz | `controller_state` 구독, 경보 판정·멈춤 규칙, 팔 드라이버(토크)·그립 유지(드라이버가 함) |
| `wrist_vision_node.py` | 카메라는 연 채 5 장/초로 읽고, 블랙박스 사진은 1 장/초 | 요청(`/ts/arm/vision_req`)은 phase 와 상관없이 바로 처리 (처리하는 동안은 원래 속도) |
| `object_markers.py` | 전체 보기 자세에서의 자동 식기 찍기(YOLO)를 쉰다 | 쥔 물체·놓은 물체 마커 |

- 데몬은 `drive` 라도 run·traj 가 오면(바쁨) 0.2 s 안에 모든 구독을 되돌리고, 끝나면 다시 가볍게 한다.
- 모르는 phase 값은 무시한다. `/ts/phase` 를 아무도 안 내면 지금과 똑같이 동작한다 (기본 `arm`).
- 설정: `phase_topic`, `drive_status_hz` (1.0), `drive_alarm_period_s` (1.0) — `arm_daemon.py` DEFAULTS, yaml·`ARMD_<키>` 로 바꿀 수 있다.

## 확인한 것 / 아직 못 한 것

- 노트북에서 데몬의 phase 전환 로직만 가짜 노드로 시험: drive → 구독 끔·경보 표본, 바쁨 → 원래대로, arm → 원래대로, 실행 중 drive → 그대로 (모두 기대대로).
- **실물 미확인**: LIMO 에서 drive 일 때 CPU 가 실제로 얼마나 주는지, 경보 표본이 1~2 s 마다 잘 들어오는지 (`/ts/arm/status` 의 `alarm.age_s`), 쥔 채 주행할 때 그립이 유지되는지 확인 필요.
- 손목 노드의 대기 CPU 48 % 가 카메라 읽기 때문인지 자동 식기 찍기 때문인지는 아직 안 쟀다 (확인 필요).

## 보완 (feature/arm-phase-lean-fix): 쥔 채 주행하면 가볍게 하지 않는다

- 쥔 채 주행 중에도 떨굼을 바로 알아야 하므로, 가볍게는 **빈손일 때만** (`maybe_holding` 이 아니고 직전 결과가 `holding_object: true` 가 아닐 때). 쥐고 있으면 `drive` 라도 구독·status(5 Hz) 그대로.
- `g` 는 `controller_state` 가 새것이고 거기 `gripper_joint_1` 이 있으면 그것, 없으면 `joint_states` (`grip_sample`). `RIO_GRIPPER=arm_joint` 는 `gripper_joint_1` 이 arm_controller 안에 있어 controller_state 에 들어 있을 것으로 보지만 **실물에서 확인 안 함**. action/forward 방식은 `joint_states` 에만 있다.
- 그래서 `joint_states` 는 빈손 + `arm_joint` 일 때만 끄고, 그 밖에는 유지한다. 경보(`/dynamic_joint_states`) 파싱 줄이기는 그대로.
- 빈손 가볍게 때의 status 는 `drive_status_hz` (기본 1.0, 설정 가능).
- 시험: `python3 scripts/check_arm_phase_lean.py` (가짜 상태, ROS 불필요).
