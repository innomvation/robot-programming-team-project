# ts_webots_sim — Webots LIMO + OMX-F (WIP)

Webots LIMO(Jazzy 포팅본) 위에 OMX-F 팔을 단 시뮬. 2026-10-29 가능성 시험, 10-30 주행·팔 폭주 수정.

## 실행 (데스크탑, Jazzy)
- 2자리 세팅(윗끝 집기 + 옆으로 서기 + 방향 맞춰 눕혀 놓기): `bash scripts/check_two_seats.sh` (약 9분, 한 자리만 `SEATS_RUN=1`). 닿는 깊이 계산: `python3 scripts/side_place.py depth 0.97 0 0`
- **11/5 데모(종이컵 1개: 식기함 — LIMO — 식탁, 11-02 변경):** `TRIALS=3 bash scripts/check_cups.sh` (시도당 약 4분, 세 개 모두는 `CUPS_N=3`). 실물: `DRY_RUN=1 bash scripts/run_cups.sh` 먼저, 계획만: `python3 scripts/cups.py check` (아래 "11-02 종이컵 데모")

**Humble에서 종이컵 검사(11/10 확인):** 이 Webots 월드의 LIMO+OMX 팔은 `webots_ros2_driver`·`webots_ros2_control`로 구동하므로, Humble로 빌드한 두 패키지와 [원본 `webots_ros2_limo`](https://github.com/inmo-jang/webots_ros2_limo)(커밋 `68d4fc0`)가 있으면 `ROS_DISTRO=humble TRIALS=1 CUPS_N=1 bash scripts/check_cups.sh`를 실행할 수 있다. 원본 LIMO 패키지를 `~/limo_ws/src`에 복제하고 `/opt/ros/humble`, `~/webots_ros2_ws/install`을 source한 상태에서 `~/limo_ws`의 `colcon build --packages-select webots_ros2_limo`를 먼저 실행한다. 11/10 이 PC(Webots R2025a)에서 **기존 고정 동작**을 두 번 실행해 1회 PASS(놓기 오차 0.3 cm, 팔 링크 충돌 없음), 1회 FAIL(집기 확인 2회 실패)이었다. 실행 가능성만 확인한 결과이며 ACT·실물 성공률이 아니다. 공식 OMX-F Gazebo 패키지와 LIMO의 실제 팔 컨테이너는 저장소의 Jazzy 경로를 계속 따른다.
- (중단) 젓가락 1개 → 자리 1: `TRIALS=3 bash scripts/check_one_chopstick.sh` (설정 파일 `config/environment.yaml`로 월드를 만든다, 시도당 약 5분). 실물: `DRY_RUN=1 bash scripts/run_one_chopstick.sh` 먼저 (아래 "실물 모드"). 11-02부터 **둥근 컵 + 옆 집기** (아래 "11-02 둥근 컵")
- IK로 여러 위치에서 집기: `bash scripts/check_ik_grasp.sh` (약 6분, 위치는 `TRIALS="x,y x,y"`로 바꿀 수 있음). IK만: `python3 scripts/omx_ik.py X Y Z [YAW]` (LIMO 기준 좌표)

```bash
source /opt/ros/jazzy/setup.bash
source ~/webots_ros2_ws/install/setup.bash   # webots_ros2_driver / webots_ros2_control  (설치: 저장소 README "시뮬 설치")
source ~/limo_ws/install/setup.bash          # webots_ros2_limo (Jazzy 패치, table_setting_ws/patches)
ros2 launch table_setting_ws/src/ts_webots_sim/launch/test_launch.py      # 화면 있음, realtime
WEBOTS_GUI=0 WEBOTS_MODE=fast ros2 launch table_setting_ws/src/ts_webots_sim/launch/test_launch.py   # 화면 없이
```
주행: `/diffdrive_controller/cmd_vel` (TwistStamped). 팔: `/arm_controller/joint_trajectory`. 그리퍼: `/gripper_controller/commands` (Float64MultiArray, [g1, g2]).
LIMO 메시(`limo_base.dae`, `limo_wheel.dae`)는 교수님 저장소(Apache-2.0)에서 복사해 `protos/meshes/`에 넣어 두었다 → **인터넷 없이 실행된다** (11-02, 전에는 첫 실행 때 GitHub raw 에서 내려받음).

## 환경 설정 한 곳 — `config/environment.yaml` (11-01)
실물 치수는 이 파일 하나에만 적는다. 키 이름 = 측정표 번호(`docs/setup/real_measurements.md`, A1 상판 높이, A4 출발점→식탁 가장자리, B1 수저통 위치, B5 젓가락 윗끝 높이, C1 길이, D1 팔 받침 높이, D2/D3 joint1 축 위치 …). 단위는 **m** (측정표 cm ÷ 100). 지금 값 = 10-31 시뮬 값, 각 줄에 출처/"추정".
1. 값을 바꾼다 (예: `A1_top_height: 0.12`).
2. `python3 scripts/gen_world.py` → `worlds/generated/limo_omx_env.wbt` (`holder.B3_type`: stand = 받침대 위 종이컵 피라미드 + 식탁(11/5 데모), tray = 벽 있는 식기함, cup = 둥근 수저통 + 젓가락) 다시 만들기. `--holders 2` → `limo_omx_env_two.wbt` (예전 1개용 수저통 2개, 컵은 아직 지원 안 함). 둘 다 커밋한다.
3. `TRIALS=3 bash scripts/check_one_chopstick.sh` 로 시뮬에서 확인 (아래).
- 읽는 곳: `scripts/env_config.py` (PyYAML) → `omx_ik.py`(팔 받침 D1–D3), `seats.py`(식탁 A2, 자리), `side_place.py`·`base_pose.py`(상판 높이 A1, 젓가락 C1), check 스크립트(식탁 자세, 수저통 B1, 집는 높이 B5 − 2.5 cm, 그리퍼 D8). `protos/LimoOmx.proto`에 `armMount` 필드 추가(기본 0 0 0.06 → 예전 월드는 그대로).
- 다른 파일로 시험: `TS_ENV_CONFIG=/path/other.yaml` (월드도 그 값으로 만들어진다). 값 확인: `python3 scripts/env_config.py show`.
- `check_two_seats.sh`는 이제 기본으로 설정 파일에서 월드를 만들어 쓴다(`WEBOTS_WORLD=generated`). 예전 손으로 만든 월드: `WEBOTS_WORLD=limo_omx_two_seats.wbt`.
- 주의: 수저통이 로봇에서 멀면 집은 뒤 운반 높이(base z 0.18)에서 팔이 안 닿는다. 지금 모델로 수저통 y ≤ 약 0.24 m (x −0.04 기준, 팔 받침 +1 cm면 0.247). 실물 배치 때 지킬 것. (10-31 위에서 집기 기준. 11-02 옆 집기는 집을 젓가락 y 0.168~0.298 m (x −0.037, IK·관절 한계만 계산) → 컵 중심 y 약 0.19~0.32. 컵과 팔 충돌 검사는 `side_place.py pick`이 한다)

## 1개 젓가락 → 1자리 (11/5 데모) — `scripts/check_one_chopstick.sh`
`TRIALS=3 bash scripts/check_one_chopstick.sh` (시도마다 Webots 새로 시작, 약 5분). 설정 파일로 수저통 1개 월드를 만들고 `check_two_seats.sh`(SEATS_RUN=1, HOLDERS_N=1)를 돌려 시도마다 `PASS/FAIL, 위치 오차(cm), 방향 오차(°), 팔 접촉`을 찍고 마지막에 `SUMMARY: n/N PASS` 한 줄.

## 실물 모드 — `scripts/robot_io.py`, `config/robot_io.yaml`, `scripts/run_one_chopstick.sh`
주행·odom·팔·그리퍼 명령은 모두 `robot_io.py` 한 곳을 지난다 (`drive_distance.py`, `turn_angle.py`, `go_to_pose.py`, `odom_pose.py`, 새 `arm_move.py`, `gripper_cmd.py`). `ROBOT_MODE=sim|real` 로 바꾼다. 순서 자체는 `scripts/lay_trip.sh` 하나를 시뮬 검사와 실물 실행이 같이 쓴다.

| | sim | real (기본값, **확인 필요** 표시는 실물에서 `ros2 topic list/info`로 확인) |
|---|---|---|
| 주행 | `/diffdrive_controller/cmd_vel` TwistStamped | `/cmd_vel` Twist (11-02 확인) |
| odom | `/diffdrive_controller/odom` | `/odom` (11-02 확인) |
| 팔 | `/arm_controller/joint_trajectory` joint1..5 | 같음 (omx_f). **omx_f_follower_ai 는 `/leader/joint_trajectory`** (launch remap) — `RIO_GRIPPER=arm_joint` 이면 `run_one_chopstick.sh` 가 자동으로 그쪽 |
| 그리퍼 | `/gripper_controller/commands` [g1, −g1] | `gripper: action` → `/gripper_controller/gripper_cmd` GripperCommand (omx_f.launch.py) / `RIO_GRIPPER=arm_joint` → arm_controller 안의 gripper_joint_1 (omx_f_follower_ai) |
| 속도 제한 | 0.5 m/s, 1.0 rad/s (사실상 없음) | **0.04 m/s, 0.25 rad/s**, 팔 시간 ×1.5 |

**실물에서 안전하게 돌리기 (순서대로)**
1. 측정값을 `config/environment.yaml`에 넣고 시뮬로 확인 (`check_one_chopstick.sh`).
2. `ros2 topic list` 로 주행·odom 토픽 이름을 확인하고 다르면 `RIO_CMD_VEL_TOPIC=… RIO_ODOM_TOPIC=… RIO_CMD_VEL_STAMPED=true` 로 바꾼다.
3. **`DRY_RUN=1 bash scripts/run_one_chopstick.sh`** — 아무것도 보내지 않고 모든 명령(팔 관절값, 그리퍼, 주행)을 출력한다. odom은 명령을 적분한 가짜 값.
4. 로봇을 출발 표시(설정의 원점)에 두고 베이스 드라이버를 다시 켜서 odom을 0으로 (아니면 시작 거부). 팔 주변을 비우고 전원 스위치에 손.
5. `bash scripts/run_one_chopstick.sh` — 첫 동작 전에 `yes` 입력. **Ctrl+C = 즉시 정지 명령(0 속도)**, 어느 단계든 실패하면 정지하고 끝. 관절 한계 밖 목표·그리퍼 0.70 초과는 거부.
- 시뮬에서 실물 코드 경로 시험: `FAKE_REAL=1 SEATS_RUN=1 HOLDERS_N=1 bash scripts/check_two_seats.sh` (`scripts/fake_real_bridge.py`가 `/cmd_vel` Twist → TwistStamped, GripperCommand 액션 → 시뮬 그리퍼로 바꿔 준다. odom은 시뮬의 `/odom`).
- **확인 필요:** ~~① 실물 토픽 이름·Twist 여부~~ (11-02 확인) ② 노트북에서 돌릴 때 LIMO 베이스(Humble)와 팔 컨테이너(Jazzy)가 같이 보이는지 — 11-02 는 **LIMO 안에서** 실행해 확인 (아래). 노트북↔LIMO 는 같은 Wi‑Fi 필요, 확인 필요 ③ 그리퍼 값: 시뮬과 실물 모두 URDF `gripper_joint_1`(rad, + = 벌림) 그대로라 같은 숫자를 쓰지만 손가락 벌림 폭이 같은지는 안 쟀다(실물 0.00 닫힘 ~ 1.91 벌림, 텔레오퍼레이션 0.02~0.70) ④ 실물 팔 관절 0 = URDF 0 (omx_ik 가정).

> **따라 하기:** `docs/setup/sim_code_on_real_limo.md` (준비 → 환경 설정 → 하나씩 시험 → 실물·시뮬 같이 → 전체)

### 11-02 실물 LIMO 결과 (LIMO 안에서 Humble 로 실행, 바퀴 띄움, 팔로워만 켬)
스크립트를 LIMO `/tmp/ts_sim` 에 복사해 `ROBOT_MODE=real` 로 실행. 실물 쪽: `limo_base.launch.py`(wego_ws, 실행만) + 컨테이너 `omx_f_follower_ai.launch.py`.
| 시험 | 명령 | 결과 |
|---|---|---|
| `DRY_RUN=1 drive_distance.py 0.10` | 출력만 | 0.04 m/s 램프, 가짜 odom 0.0994 m |
| `drive_distance.py 0.10` | `/cmd_vel` Twist | **odom 0.1055 m** (y 0.0016), 바퀴 회전 |
| `arm_move.py "[0, -1.6, 1.6, 1.3, 0]" 6` (9 s) | `/leader/joint_trajectory` | 처음엔 **안 움직임** → UDP 설정 뒤 **[-0.01, -1.63, 1.61, 1.30, 0.01]** |
| `gripper_cmd.py 0.5` → `0.0` | arm_controller 의 gripper_joint_1 | **0.50 → 0.01**, 팔 관절 변화 ≤ 0.01 rad, Overload 0 |
- 팔이 처음에 안 움직인 이유 두 가지: ① follower_ai 는 팔 명령을 `/leader/joint_trajectory` 로 받는다 ② Humble(Fast DDS 2.6)과 Jazzy 컨테이너(같은 기기, network host)는 서로 토픽은 보이지만 **공유 메모리로는 데이터가 안 넘어감** (`ros2 topic echo /joint_states` 가 비어 있음). Humble 쪽을 UDP 로만 쓰게 하면(`config/fastdds_udp.xml`) 바로 됨. 컨테이너 쪽은 그대로.
- 따라 할 때 (LIMO 에서 스크립트 하나씩): `export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/config/fastdds_udp.xml RIO_ARM_TOPIC=/leader/joint_trajectory RIO_GRIPPER=arm_joint`. `run_one_chopstick.sh` 는 real 모드에서 앞의 것을 자동으로, `RIO_GRIPPER=arm_joint` 면 팔 토픽도 자동으로 정한다.
- 경고 `sequence size exceeds remaining buffer` 가 나옴 (Humble↔Jazzy 사이 다른 메시지 하나가 안 맞는 것으로 추정) — 동작에는 영향 없었음.
- 아직: 그리퍼 값 ↔ 손가락 벌림 폭(mm), 실물 환경 측정값, 바닥 주행, 전체 시나리오.

### 11-01 결과 (화면 없이, ROS_DOMAIN_ID 110, 자리 1 목표 (0.850, 0.050) / 식탁 +5 cm면 (0.900, 0.050), 원본 숫자)
| 실행 | 설정 | 결과 | 위치 오차 | 방향 오차 | 팔 접촉 |
|---|---|---|---|---|---|
| 기준 (바꾸기 전 코드, 손 월드 2자리, SEATS_RUN=1) ×3 | 10-31 값 | 1회 시작 실패(아래), PASS, PASS | 0.3 / 0.7 cm | 1.2 / 1.6° | 0 |
| `check_one_chopstick.sh` 1회 + 3회 | 지금 값 (=10-31) | 4/4 PASS | 0.6, 0.2, 1.5, 0.6 cm | 1.5, 1.1, 2.5, 1.3° | 0 |
| 식탁 +5 cm (A4 0.72) | 1회 | PASS | 0.3 cm | 0.9° | 0 |
| 수저통 x +3 cm (B1_x −0.010) | 1회 | PASS | 0.5 cm | 0.7° | 0 |
| 팔 받침 +1 cm (D1 0.215) | 1회 | PASS | 0.2 cm | 1.2° | 0 |
| 위 3개 함께 | 2회 | 2/2 PASS | 1.0, 1.7 cm | 1.7, 2.8° | 0 |
| 수저통 y +3 cm (B1_y 0.255) | 1회 | **FAIL: 움직이기 전 거부** ("IK failed (pick)", 운반 높이에서 팔이 안 닿음) | — | — | — |
| `FAKE_REAL=1` (실물 모드 코드 + GripperCommand 액션, `/cmd_vel` Twist, `/odom`) | 지금 값 | PASS | 0.1 cm | 0.5° | 0 |
| `FAKE_REAL=1 RIO_GRIPPER=arm_joint` (follower_ai 방식) | 지금 값 | PASS | 0.0 cm | 0.4° | 0 |
- 모든 실행 경고 0 (requested-position, contact-points, errors). 바꾼 값은 만들어진 월드(`armMount 0 0 0.07`, TABLE x 1.02, HOLDER x −0.01)와 probe의 식탁 자세(x 1.0200)로 들어간 것을 확인.
- 시작 실패의 원인: 다른 작업이 남긴 `ros2 launch test_launch.py` 3개(Webots 없이 ros2_supervisor만 계속 재시작)가 새 Webots의 Ros2Supervisor 자리를 빼앗음 → `/clock` 없음 → 컨트롤러 활성화 시간 초과. 그 프로세스를 끈 뒤로는 시작 실패 없음. **Webots가 이상하면 `ps -ef | grep test_launch` 로 남은 launch를 먼저 확인.**

## 11-02 종이컵 데모 (11/5) — `scripts/check_cups.sh`, `scripts/run_cups.sh`, `scripts/cups.py`, `scripts/cup_trip.sh`
팀장 결정(11-02, 여러 번 갱신): 젓가락 대신 종이컵. 식기함(윗면이 평평한 받침대) 위에 엎어 놓은(입구가 아래) 2단 피라미드(아래 2 + 위 1, 겹쳐 끼우지 않음)에서 **위 컵 1개만** 집어, 작은 식탁(손님 1명 자리)의 **컵 자리(ADR-8)** 에 엎은 그대로 놓는다. 세 개 모두 옮기기: `CUPS_N=3` (또는 `cups.count: 3`).

**배치: 식기함 — LIMO — 식탁 (11-02 3차).** LIMO가 출발점(설정 원점)에서 **곧게 0.6 m 전진**해 집는 자리(`cups.park_x`, 식기함이 왼쪽)에 서서 위 컵을 집고(joint1 ≈ +90°) → 팔을 **앞쪽으로 돌려** 오른쪽(joint1 ≈ −90°) 놓을 위치 위로 → **컵을 든 채 0.5 m 더 전진**(`cups.place_dx`, 0.10 m/s) → 식탁 옆 놓는 자리에서 내려 놓기 → 출발점까지 곧게 후진(1.1 m). 회전 없음.

**지금 값 (`config/environment.yaml`, 식기함·식탁 치수는 인치로 잰 값 (팀원 확인 11-02) cm 환산)** — 실물을 놓을 때 이 숫자대로
| | 값 | 키 |
|---|---|---|
| 종이컵 | 높이 9.2 cm, 입구 7 cm, 밑면 5.3 cm (cm 실측), 5 g (추정) | `cups: E1–E4` |
| 식기함(받침대) | 39.4 × 27.9 × 11.4 cm 상자, 긴 변이 로봇 진행 방향(x)과 나란히 | `holder: B3_type stand`, `B3_tray_*`, `B4_height`, `B3_tray_yaw_deg 0` |
| 식기함 중심 | (0.5888, 0.2795) → 로봇 쪽 변 y 0.140 (지나갈 때 바퀴와 3.0 cm) | `B1_x/y` |
| 피라미드 중심 | 식기함 중심 + (0, −0.059) = (0.5888, 0.2205), 아래 두 컵은 팔에서 앞뒤로 (y 0.185 / 0.256, 테두리 z 0.114), 위 컵 테두리 z 0.206 | `cups.pyramid_offset`, `pyramid_yaw_deg null` |
| 식탁 | 40.1 (y) × 39.6 (x) × 11.4 cm 상자 | `table: A1 0.114, A2, A6_type box` |
| 식탁 중심 | (1.2468, −0.3405) (가까운 x 변 1.0488), 로봇 쪽 변 y −0.140 (바퀴와 3.0 cm), 방향 0° | `A4`, `A5`, `yaw_deg` |
| 손님 자리 | 로봇에서 가장 먼 변(−y), 손님은 로봇 쪽을 봄 → 손님 왼쪽 = −x, 안쪽 = +y | `setting.guest_edge '-y'` |
| 컵 자리 (ADR-8) | 식탁 중심에서 손님 왼쪽 15.8 cm, 안쪽 13.35 cm → (1.0888, −0.2070): 손님 왼쪽 변에서 4.0 cm, 안쪽(로봇 쪽) 변에서 6.7 cm. 40×30 자리의 컵 (3.5, 25) cm를 40×40에 맞춤(컵 7 cm라 3.5 → 4.0). 접시 = 가운데, 수저 = 접시 오른쪽 (아직 안 놓음) | `setting.cup_left/cup_inner` |
| 출발 / 집는 자리 / 놓는 자리 | (0, 0, 0°) = 설정 원점 / (0.6, 0, 0°) / (1.1, 0, 0°) | `cups.park_x`, `place_dx` |
- 식기함 x = 집는 자리의 joint1 옆(0.6 − 0.01125), 식탁 x는 컵 자리가 놓는 자리의 joint1 바로 오른쪽에 오게(A4 = 1.1 − 0.01125 + 0.158 − 0.198). 값만 바꾸면 월드(`gen_world.py`)·계획(`cups.py`)·실물 실행이 같이 바뀐다.

**동작**
- 집기 = **위에서 집기**(그리퍼를 아래로 기울임, `cups.pitch_deg [90, 80, 70, 60]` 중 실물 관절 한계·충돌 검사를 지나고 여유 ≥ 0.15 rad인 첫 값; 같은 컵은 집기·놓기 같은 각도). 지금 배치는 **70°** (90°·80°는 위 컵 높이에서 joint4 1.81 / 1.56 > 1.5217로 안 닿음).
- 컵 위에서 벌리고(0.70, 시뮬 패드 사이 8.1 cm) 3 cm씩 수직으로 내려 손가락 패드 안쪽 모서리가 컵 윗면 1 cm 아래(테두리 + 8.2 cm, 지름 5.48 cm)에 오게 → 3초에 걸쳐 천천히 닫음(0.474 = 닿는 각도 0.516 − 0.042) → 테두리가 아래 컵 윗면 + 3 cm가 될 때까지 곧게 들기 → 운반 높이(테두리가 가장 높은 장애물 윗면 + 4 cm, `carry_clear`) → 호를 따라 식탁 위로 → 3 cm씩 내려 테두리가 상판 + 4 mm → 0.60으로 벌림 → 곧게 올림. 손목 회전 없음, 컵은 끝까지 똑바로.
- 처음 시도한 **옆 집기(그리퍼 30°)는 시뮬 3번 모두 실패**: OMX 손가락은 경첩으로 돌아서 6 cm 컵에 약 26° 기운 채 닿고 닫히는 동안 패드가 바깥으로도 움직여 5 g 컵을 밀어냈다(1.2 / 1.2 / 0.6 cm, 한 번도 안 들림, 3초 천천히 닫아도 같음). 위에서 집으면 컵 축이 손가락 방향과 비슷해 패드가 옆으로만 누르고, 닫는 동안 컵이 아래에서 받쳐진다.
- 계획 단계 검사(`cups.py check`, 실물 실행도 시작 전에 먼저): 실물 관절 한계, 팔 링크 + 실물 높이(±21.3 mm) 손가락(벌림 각도 반영) + 들고 있는 컵이 LIMO·식탁·식기함·다른 컵에 닿는지(관절 보간 12등분).
- **닿는 높이:** 계획상 식기함 높이 15.4 cm까지 위 컵을 집을 수 있다(60°, 여유 0.187 rad). 시뮬로 확인한 것은 11.4 cm뿐.

**관절값 (계획, 주차 자세)** — 집기 `[1.5777, −0.1495, 0.3382, 1.0330, 0]`, 놓기 `[−1.5630, 0.0817, 0.6622, 0.4778, 0]`. 범위와 한계까지 여유: joint1 −1.563~1.578 (±2.6047까지 1.03), joint2 −0.285~0.082 (1.40), joint3 0.072~0.662 (1.01), **joint4 0.478~1.318 (위 0.204)**, joint5 0.

### 결과 — 3차 배치 (컵 들고 0.5 m 주행, 약 45 s, 잡기 확인 + 재시도, e316b4e)
`TRIALS=10 bash scripts/check_cups.sh` 를 돌리다 팀장 요청(5회면 충분)으로 7회째에 멈춤 → **6/6 PASS** (화면 없이, ROS_DOMAIN_ID 111)
| 실행 | 컵 1 → 컵 자리 (1.089, −0.207) | 기울기 | 전체 (시뮬 s) | 들어가기 | 집기 | 돌리기 | 들고 주행 | 놓기 | 돌아오기 |
|---|---|---|---|---|---|---|---|---|---|
| 1 | PASS, 0.4 cm | 0.0° | 43.6 | 8.6 | 6.9 | 3.1 | 9.0 | 3.2 | 12.8 |
| 2 | PASS, 0.4 cm | 0.1° | 44.4 | 8.7 | 6.8 | 3.2 | 9.5 | 3.5 | 12.8 |
| 3 | PASS, 0.4 cm | 0.5° | 44.8 | 9.1 | 7.8 | 3.1 | 8.9 | 3.2 | 12.8 |
| 4 | PASS, 0.4 cm | 0.1° | 43.2 | 9.3 | 6.9 | 3.1 | 9.0 | 3.2 | 11.8 |
| 5 | PASS, 0.4 cm | 0.1° | 44.1 | 9.1 | 6.8 | 3.2 | 8.9 | 3.2 | 12.9 |
| 6 | PASS, 0.4 cm | 0.1° | 43.9 | 9.5 | 6.8 | 3.1 | 9.1 | 3.6 | 11.9 |
- 11-02 화면 시연의 "FAIL"(컵이 식기함에 그대로)은 판정 스크립트 버그: 끝날 때 /clock 이 없어져 T_END 0 → 첫 샘플로 판정. 마지막 샘플로 판정하게 고침 (e316b4e).
- **실물 모드 드라이 런** (`DRY_RUN=1 ROBOT_MODE=real RIO_GRIPPER=arm_joint bash scripts/run_cups.sh`): 기본(0.04 m/s, 팔 ×1.5)·`ROBOT_PROFILE=fast`(0.10 m/s, 팔 ×1.0) 둘 다 **REFUSED 0**, "DONE: 1 cup(s) placed". fast 는 기본값이 아님 — 실물에서 천천히 → 빠르게 순서로 확인.

### 결과 — 2차 배치 (1.0 m 들어가 서서 집고 놓기, 3205476)
`TRIALS=3 bash scripts/check_cups.sh` (컵 1개, 그때 배치) → **SUMMARY: 3/3 trials all cups PASS**
| 실행 | 컵 1 (위 컵 → 컵 자리 (0.989, −0.207)) | 기울기 | 집는 동안 피라미드 흔들림 | 남은 컵 2·3 (끝) | 팔 링크 접촉 | 결과 |
|---|---|---|---|---|---|---|
| 1 | PASS, 끝 (0.9888, −0.2071), 오차 0.0 cm | 0.2° | 0.1 cm | 0.1 cm | 0 | PASS |
| 2 | PASS, (0.9887, −0.2070), 0.0 cm | 0.1° | 0.0 cm | 0.0 cm | 0 | PASS |
| 3 | PASS, (0.9886, −0.2070), 0.0 cm | 0.4° | 0.0 cm | 0.0 cm | 0 | PASS |
- 판정 = 상판 위(±1 cm), 기울기 ≤ 10°, 목표까지 ≤ 2 cm, 식탁 안, 놓은 뒤 3초 정지, 팔 링크 접촉 0, 식기함에 남은 컵 이동 < 0.5 cm. 경고(requested-position·contact-points·errors) 모두 0.
- 주차 odom x 1.0135 / 1.0140 / 1.0145 (목표 1.0, 1.4 cm 더 감) — 집기·놓기는 실제 odom 자세로 계산해서 오차에 안 들어감. 실물 바퀴 미끄럼은 odom이 모름(확인 필요).
- **실물 모드 `DRY_RUN=1 ROBOT_MODE=real RIO_GRIPPER=arm_joint bash scripts/run_cups.sh`:** 전체 순서(1.0 m 전진 → 집기 → 호로 돌려 놓기 → 1.0 m 후진) 출력, **REFUSED 0**, 팔 명령 24개·그리퍼 3개, "DONE: 1 cup(s) placed".
- `CUPS_N=3 python3 scripts/cups.py check` (세 개 모두): 계획 OK (여유 0.315 rad), 시뮬은 안 돌림.

이전 배치 기록(원본): ① 식탁을 로봇 왼쪽 앞에 두고 곧게 오가며 컵 3개(작은 식탁 15.8 × 15.6 × 4.5, 속 빈 식기함) — 4회(1 + 3) 모두 3/3 PASS, 오차 0.0~0.1 cm, 피라미드 흔들림 0.0 cm (커밋 d54c516·62e3d24). ② 컵 1개 모드 3회 시험은 배치 변경으로 중간에 멈춤(결과 없음).

**확인 필요**
- 식기함·식탁 치수(인치로 잰 값, 팀원 확인 11-02, cm 환산)와 실제 배치(위 표대로 놓기), 출발 위치를 정확히(odom 직진만으로 주차)
- 실물 그리퍼: 0.70 rad에서 손가락 사이 폭(시뮬 모델 8.1 cm, 칸반 "최대 15 cm"), 닫기 0.474가 종이컵을 찌그러뜨리지 않는지(전류 제한 위치 제어), 손가락–종이 마찰
- 70° 집기는 컵 축이 손가락 방향과 20° 다르다 — 시뮬은 PASS지만 실물에서 밀어내는지 확인
- 컵 자리: ADR-8 은 5 cm 컵 기준. 7 cm 컵이라 접시(26 cm)와 0.7 cm 겹칠 수 있음 → 접시 크기 정해지면 다시

## 11-02 둥근 컵 + 옆 집기 (실물 관절 한계) — **WIP, 중단** (팀장 결정: 데모 물체를 종이컵으로 바꿈) — `scripts/side_place.py pick`, `scripts/gen_world.py`
**왜 바꿨나:** 11-02 실측으로 ① 수저통 = 둥근 컵(높이 10.5 cm, 안지름 약 9 cm)에 젓가락 여러 개를 같이 세워 담음 ② 젓가락 18 cm, 단면 1.0 × 0.2 cm 납작 ③ 실물 팔 관절 한계 joint2 ≥ −1.6843, **joint4 −1.8224 ~ +1.5217** (`omx_ik.py` LIMITS).
10-31 방식(그리퍼 수직으로 위에서 집기 → 수평으로 눕혀 놓기)을 새 한계로 계산하면: 집는 높이(손끝 z 0.155)는 닿지만(joint4 0.925), 컵에서 빼려면 손끝을 0.285까지 올려야 하는데 **joint4 1.55 > 1.5217**, 수평 눕혀 놓기는 **joint4 약 −1.85 < −1.8224** → 둘 다 거부.

**새 방식 (모든 팔 목표가 `omx_ik.check_limits`를 지난다)**
- **집기 (옆 집기):** 그리퍼를 수평에서 **10° 아래로**(`grasp.grasp_pitch_deg`, 0°는 joint4가 한계 근처라 안 씀), 손가락은 젓가락의 얇은 쪽(0.2 cm)을 가로질러 닫는다(q5 = 0, 넓은 1 cm 면을 누름). 집을 젓가락 바로 위 6 cm(`above_dz`)에서 벌리고(0.5) 3 cm씩 수직으로 내려와 손끝 z **0.155** (윗끝 −2.5 cm, `seats.grip_from_top`)에서 닫고, 3 cm씩 곧게 올려 **손끝 0.285 = 젓가락 아랫끝이 컵 테두리 + 2.5 cm**(`rim_clear`), 계속 운반 높이(손끝 0.325)까지. 손끝 기준점은 젓가락 중심보다 3.4 mm 바깥(`pad_inset`, 손가락 패드 중심이 젓가락 폭 중심에 옴).
- **눕혀 놓기 (손목 돌려 놓기):** 옆으로 선 뒤(10-31과 같음) 옆 높은 자세에서 **손목을 90° 돌려**(q5 0 → −1.5608, 젓가락이 식탁 가장자리 방향으로 누움, 아래 손가락 위에 얹힘), 기울기를 10° → **80°**(그리퍼 거의 수직 아래)로 바꾸며 놓을 점 위(손끝 z 0.245)로 가서 **나머지 90°**(q5 → −3.1216, joint5 한계 −3.1416 안 0.02 rad, 그 때문에 방향 약 1.1° 어긋남) → 젓가락이 수평, 팔 반지름 방향(= 자리 깊이 방향), 윗끝이 로봇 쪽, 중심이 손끝보다 0.065 m 바깥. 3 cm씩 내려 손끝이 상판 + 13 mm(`LAY_TIP_CLEAR`, 패드 아래끝 +8 mm)일 때 벌림(0.70) → 젓가락 아래 모서리 약 1.1 cm에서 떨어짐. 수직으로 올리고 손목을 되돌린다.
- **젓가락을 거꾸로 세우지 않는다:** 처음엔 옆 높은 자세에서 한 번에 180° 돌렸다 → 젓가락이 손가락 위로 거꾸로 서서(무게중심이 잡은 곳보다 6.5 cm 위, 닫는 축 둘레로 넘어지기 쉬움) 3회 중 2회는 22~26° 돌아간 채 PASS, 1회는 넘어지며 물리 폭주(FAIL). 90°씩 나누면 무게중심이 늘 잡은 곳 아래거나 같은 높이다.
- **관절값 (계획, 자리 1 (0.860, 0.050), 젓가락 (−0.0368, 0.2002)):** 집기 `[1.7055, 0.9443, 0.8101, −1.5798, 0]`, 들기 끝(0.285) `[1.7055, −0.5961, 1.3723, −0.6016, 0]`, 놓기 `[−1.5716, 1.0685, −0.4125, 0.7403, −3.1216]`. 전체 순서에서 한계까지 가장 작은 여유: joint4 아래 0.243 rad(집기), joint4 위 0.262 rad(놓기 위 자세), joint3 위 0.303 rad(들기), joint5 0.020 rad(일부러).
- 놓는 깊이(젓가락 중심, 가장자리에서): 닿는 범위 0.025~0.210 m → 자리 점 깊이 **0.190 m**, 자리 1 (0.860, 0.050).
- 계획 단계 충돌 검사(`side_place.py`): 들고 있는 젓가락을 납작 막대(반지름 5 mm)로, **컵**(바깥 반지름 + 1 cm, 테두리 + 1 cm 아래)을 팔 링크·패드 장애물로 추가. 다른 젓가락은 검사하지 않는다.
- `GRASP_PITCH_DEG=90`이면 예전(위에서 집기) 경로 — 새 한계에서는 거부된다.

**시뮬 월드 (`gen_world.py`, `holder.B3_type: cup`):** 컵 = 정적 Solid(바닥 3 mm + 벽 3 mm를 상자 24개로, 넘어지지 않음). 집을 젓가락(DEF CHOP) = 컵 중심에서 로봇 쪽으로 2.5 cm(`B7_target_offset`), 넓은 면 방향은 팔 반지름 방향, **컵 바닥의 작은 홈(2 cm 높이, 틈 0.4 mm)에 곧게 세움**(시뮬 대체물). 다른 젓가락 4개(DEF NB1~4, `B8_other_sticks`, 물리 있음)는 먼 쪽 벽에 12° 기대 둔다. 감시 로봇은 NB의 최대 이동(`nb_disp_max`)을 기록하고 NB 접촉은 "holder"로 센다.
새 키: `B3_type`, `B3_inner_diameter` 0.09, `B3_wall`·`B3_floor` 0.003(추정), `B7_target_offset` 0.025, `B8_other_sticks` 4, `C2_thickness` 0.002, `grasp:` 절. B1은 이제 **컵 중심**.

**실물에서 (11/5):** 집을 젓가락을 컵 중심에서 로봇 쪽 2.5 cm에 **곧게** 세우고, **넓은 면(1 cm)이 팔 방향과 나란하게**(폭 방향이 팔을 향하게) 손으로 놓는다. 그리퍼는 방향을 모른다(나중: 손목 카메라 + joint5).

### 11-02 결과 (화면 없이, ROS_DOMAIN_ID 111, 원본 숫자)
목표 자리 1 (0.860, 0.050) (4.5 cm 집기는 깊이 0.170 → (0.840, 0.050)), 판정 = 자리 안·오차 ≤ 2 cm·방향 ≤ 10°·팔 접촉 0. "처짐" = 내리는 동안 젓가락 기울기(90° = 수평).
| 실행 | 순서 | 결과 | 위치 오차 | 방향 오차 | 다른 젓가락 이동 | 처짐 |
|---|---|---|---|---|---|---|
| run1 ×1 | 180° 한 번에 돌림, 2.5 cm 집기 | PASS | 0.8 cm | 1.8° | 0.0 cm | 66.5° |
| run3 ×3 | 같음 | PASS / **FAIL** / PASS | 0.1 / — / 0.5 cm | 1.2 / — / 1.5° | 0.0 cm | 68.4° / 넘어져 물리 폭주 / 63.9° |
| run4 ×3 | 90°+90° 나눠 돌림, 2.5 cm 집기 | PASS / **FAIL** / PASS | 1.1 / 12.4 / 1.7 cm | 2.7 / 53.2 / 3.1° | 0.0 cm | 66.8° / 마지막 90° 돌릴 때 손가락에서 빠짐(9 cm 낙하) / 67.5° |
| run5 ×1 (2회차 중 중단) | 90°+90°, **4.5 cm 집기** (`grip_from_top` 0.045, 시험용 설정 파일) | PASS | 0.3 cm | 1.2° | 0.0 cm | 64.1° |
- 집기·들기는 모든 시도에서 성공: 들고 난 뒤 기울기 ≤ 2.1°, 다른 젓가락 이동 0.0 cm, 손가락–컵/다른 젓가락 접촉 0, 팔 링크 접촉 0, 경고(requested-position·contact-points·errors) 0.
- **남은 문제:** 젓가락을 수평으로 들면 손가락 안에서 닫는 축 둘레로 20~26° 처진다(무게 8 g × 레버 4.5~6.5 cm). 레버를 줄여도(4.5 cm) 처짐이 거의 같아서, 시뮬 손가락–젓가락 접촉(`softCFM 0.0001`)의 미끄러짐(creep)으로 추정 — 확인 필요. 실물 손가락의 비틀림 마찰도 모름.
- 실물 모드 `DRY_RUN=1 ROBOT_MODE=real RIO_GRIPPER=arm_joint bash scripts/run_one_chopstick.sh`: 전체 순서 출력, REFUSED 없음 (180° 한 번 돌림 버전으로 확인).
- 설정 파일 `grip_from_top`은 0.025 그대로 (0.045는 1회만 시험).

**확인 필요**
- 실물 컵에서 집을 젓가락을 곧게 세우는 방법 (시뮬은 바닥 홈. 실물 컵에는 없음 → 스펀지·홈 등. 기울면 손끝 높이·위치가 바뀜)
- 시뮬에서는 놓은 젓가락이 **2 mm 모서리로 선 채**(z 0.095 = 상판 + 5 mm) 멈췄다. 실물은 넓은 면으로 넘어질 수 있음(옆으로 약 5 mm)
- 실물 손가락 끝이 end_effector_link보다 얼마나 더 나오는지 (URDF/STL로는 2.6 mm, 놓는 높이 13 mm의 근거)
- 컵 벽·바닥 두께(3 mm 추정), 실물 B5(젓가락 윗끝 높이, 지금 0.18 추정 / 시뮬은 바닥 위라 0.1835)
- joint5 실물 한계(레지스터 기본 전체 회전으로 가정, 놓을 때 −3.1216 사용)
- 2자리(`check_two_seats.sh` 기본, `--holders 2`)는 아직 컵 월드가 아님(예전 1개용 수저통 + 새 집기). 손으로 만든 예전 월드(21 cm 젓가락)는 새 설정과 안 맞음

## 10-30 수정 (화면 없이 측정, 명령 0.2 m/s × 3 s = 0.6 m)
| | 수정 전 (10-29 상태) | 수정 후 |
|---|---|---|
| `/odom` 이동 거리 | 0.010 m, -0.005 m (거의 안 감) | **0.600 m, 0.600 m, 0.604 m** |
| 바퀴 회전 | 13.31 rad (정상) | 13.33 rad |
| 팔 [0.6,-0.4,0.4,0.3,0] 최종값 | 도달 | 도달 |
| 실행 중 관절 최대값 | 6.28 rad (한계까지 튐) | 0.6 rad |
| "requested position" 한계 경고 | 2133회, 2268회 | 0회 |
| 접촉점 경고 ("10 deepest … 2335 contact points") | 있음 | 없음 |

**원인:** urdf2webots가 팔 링크마다 STL 메시를 그대로 충돌 모양(boundingObject)으로 넣었다. 메시끼리의 접촉이 수천 개 생겨 물리가 불안정해지고, 관절이 한계(±2π)까지 튀면서 컨트롤러가 그 값을 목표로 계속 보냈다(로그의 "too big requested position 24 rad" 등). 로봇이 흔들려 바퀴가 바닥을 제대로 못 밀었다. 그리퍼 두 개의 메시 충돌만 남겨도 다시 폭주했다(경고 6468회, odom -37 m).
**바꾼 것:**
- `protos/OmxFArm.proto`: 팔 링크의 메시 boundingObject 8개 제거 (질량·관성은 유지)
- `worlds/limo_omx_test.wbt`: `basicTimeStep` 4 → **10** (원본 LIMO와 같게. 4에서는 팔 없는 원본 LIMO도 `/odom` 부호가 반대로 나왔다: -0.600 m), 바퀴–바닥 `ContactProperties`(원본 월드와 같음), 시작 높이 0.145 m
- 메시 경로: OMX-F STL은 `protos/meshes/omx_f/`에 복사(Apache-2.0, `NOTICE.md`), LIMO 메시는 교수님 저장소 GitHub raw URL(18 MB라 복사하지 않음)
- `launch/test_launch.py`: 이 폴더 기준 상대경로, `WEBOTS_GUI`·`WEBOTS_MODE` 환경변수

## 10-30 집기 (젓가락) — `scripts/check_grasp.sh`
화면 없이 정해진 순서(위로 → 벌리기 → 내려가기 → 닫기 → 들기 → 3초 유지)를 돌리고 원본 숫자를 출력한다. 젓가락 위치는 월드의 감시용 로봇(`controllers/grasp_probe`, 읽기만 함)이 CSV로 기록한다.
```bash
cd table_setting_ws/src/ts_webots_sim
bash scripts/check_grasp.sh          # ROS_DOMAIN_ID 기본 83, 로그는 /tmp/check_grasp_<pid>
```
성공 기준: 들기 직후와 3초 뒤 모두 젓가락이 3 cm 넘게 올라가 있을 것.

| | 수정 전 (4fc6128 팔: 손가락 충돌 없음) | 수정 후 (2회 실행, 같은 결과) |
|---|---|---|
| 닫은 뒤 그리퍼 | g1=-0.0500, g2=0.0500 (명령값까지 닫힘 = 젓가락 통과) | g1=0.0512, g2=-0.0548 (젓가락에 막혀 멈춤) |
| 젓가락 z (닫기 → 들기 → 3초 뒤) | 0.1100 → 0.1100 → 0.1100 | 0.1100 → 0.1800 → 0.1800 |
| 결과 | `RESULT lift_dz=+0.0000 m hold_dz=+0.0000 m -> FAIL` | `RESULT lift_dz=+0.0700 m hold_dz=+0.0700 m -> PASS` |
| 경고 | total=8 (triangles 2, vertices 5, 기타 1) | total=6 (vertices 5, 기타 1) |
- 남은 경고: vertices 5개는 교수님 저장소 LIMO 메시(본체·바퀴, 10만 정점 이상)라 이 저장소에서 고치지 않았다. 나머지 1개는 젓가락이 "light and oblong"(가볍고 가늘다)이라는 물리 경고로, 실제 무게(8 g)를 유지하려고 그대로 둔다.
- 젓가락은 받침대에 세워 둔 8 g 막대(6×6×210 mm). 집는 자세는 관절값으로 고정(`check_grasp.sh`의 ABOVE/GRASP/LIFT), MoveIt은 쓰지 않았다.

### 바꾼 것
- `protos/OmxFArm.proto`: 손가락(link6, link7) 안쪽 끝에만 Box 충돌 패드(12×6×18 mm), 재질 `finger`. 메시 충돌은 여전히 쓰지 않는다 (폭주). 메시 2개 `castShadows FALSE`.
- `worlds/limo_omx_grasp.wbt`: 젓가락·받침대·감시용 로봇, `finger`–`chopstick` 마찰 2.0. 원래 `limo_omx_test.wbt`는 그대로.
- `launch/test_launch.py`: `WEBOTS_WORLD` 환경변수로 월드 선택.
- **모터 값을 실제 사양으로** (아래 표). 이 값으로도 팔이 목표 자세를 유지했다 (들기 후 joint2=0.4140, joint3=-0.1830, joint4=1.3390, 목표와 같음).

| 관절 | 모터 (ROBOTIS) | maxTorque | maxVelocity |
|---|---|---|---|
| joint1~3 (ID 11~13) | XL430-W250-T | 1.5 N·m (정지 토크 @12 V) | 6.39 rad/s (61 rpm @12 V) |
| joint4, joint5, 그리퍼 (ID 14~16) | XL330-M288-T | 0.52 N·m (정지 토크 @5 V) | 10.8 rad/s (103 rpm @5 V) |
- 정지 토크는 **순간 최대값**이라 실제 연속 출력보다 크다. 팀 측정 전압은 ID 11~13 11.7 V, ID 14~16 5.0 V (12 V보다 약간 낮음).
- 출처: [OMX 제품 페이지](https://www.robotis.us/omx), [XL430-W250](https://emanual.robotis.com/docs/en/dxl/x/xl430-w250/), [XL330-M288](https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/)

## 10-30 집기 → 앞으로 이동 → 식탁에 놓기 — `scripts/check_pick_place.sh`
화면 없이 정해진 순서를 돌리고 원본 숫자를 출력한다. 월드는 `worlds/limo_omx_pick_place.wbt` (다른 월드는 그대로).
```bash
cd table_setting_ws/src/ts_webots_sim
bash scripts/check_pick_place.sh       # ROS_DOMAIN_ID 기본 85, 로그는 /tmp/check_pick_place_<pid>
```
순서: 팔을 왼쪽(joint1 = +90°)으로 → 받침대의 젓가락 집기(check_grasp.sh와 같은 자세) → 높이 들기 → 팔을 앞으로 → `/diffdrive_controller/odom`을 보며 0.50 m 전진(Nav2 없음, `scripts/drive_distance.py`, 0.05 m/s, 가감속 0.05 m/s²) → 식탁 위로 내리기 → 넓게 벌리기 → 천천히 들기 → 0.12 m 후진 → 3초 대기.
성공 기준: 이동 중 들고 있음 + 마지막에 식탁 윗면 위(영역 안) + 3초 동안 정지.

**최종 설정 결과 (3회 실행, 3회 PASS):**
```
limo moved (probe): +0.5135 m  (target +0.50 m)         # 실제 이동(감시용 로봇) = odom 0.5139 m
chopstick @lower  x=0.7386 y=-0.0011 z=0.2048 tilt=1.7deg
chopstick @open   x=0.7386 y=-0.0229 z=0.1928 tilt=13.6deg
chopstick @end    x=0.7219 y=-0.1173 z=0.0930 tilt=90.0deg   # 식탁 윗면 0.09 + 반 두께 0.003, 누운 상태
carried while driving: True   on table top: True (z=0.0930, top=0.090, lying)   still for 3 s: True
RESULT -> PASS
warnings: total=6 requested-position=0 contact-points=0 vertices=5 errors=0
```
(2·3회차 끝 위치: x=0.7196 y=-0.1169 / x=0.7196 y=-0.1182, z=0.0930) — 회귀: `check_grasp.sh` PASS (lift_dz=+0.0700 m).

**식탁:** 팀 식탁 80×60 cm(윗면) 그대로, 높이는 아직 안 정해져서 **윗면 0.09 m**로 했다(종이컵 1개 약 8 cm + 상판 1 cm). LIMO 앞 0.67 m부터 시작. 받침대는 LIMO 왼쪽 옆(팔 joint1 +90°).

### 시도와 실패 (순서대로, 원본 숫자)
1. **받침대를 정면에 두었을 때 FAIL:** odom은 0.5136 m인데 실제 이동은 0.2175 m. 팔을 접은 상태에서도 같았다(0.5132 / 0.2175). **원인: LIMO의 IMU 충돌 상자(본체 아래 z=0.045 m)가 받침대(높이 0.055 m)에 걸려 멈췄고, 바퀴는 계속 돌아 odom만 늘었다.** 물체 없는 월드에서는 odom 0.5144 = 실제 0.5144로 미끄러짐이 없었다. → 받침대를 옆으로 옮김(실제 LIMO도 정면 물체에 걸린다).
   - 참고: 앞서 "바퀴 헛돔" 측정은 모두 odom(바퀴 엔코더)만 봤다. odom은 미끄러짐이나 걸림을 알 수 없으므로, 이번부터 감시용 로봇의 실제 위치(`limo moved (probe)`)를 같이 출력한다.
2. **받침대 위치 보정:** joint1 회전축이 팔 바닥보다 11.25 mm 뒤라 옆 위치를 (-0.0096, 0.2413)으로 맞춤(처음 (0.0017, 0.23)에서는 집기 실패, z 0.110 그대로).
3. **놓은 뒤 팔을 먼저 들었을 때:** 벌린 손가락 패드가 젓가락을 끌어올려 물리가 폭주(젓가락 좌표 수백 m). → 넓게 벌리고(0.9 rad) 천천히 들기.
4. **먼저 후진했을 때:** 손가락이 젓가락을 끌어 식탁 밖 바닥으로(z 0.003).
5. **식탁 윗면 충돌이 1 cm 두께일 때:** 쓰러지는 6 mm 젓가락이 10 ms 간격에서 윗면을 뚫고 바닥으로(z 0.003, 2회 중 1회). → 충돌 상자만 4 cm 두께(윗면 높이는 그대로).
6. **손목을 기울여 놓기(joint4 ±0.5):** +0.5는 젓가락이 로봇 쪽으로 6.6 cm 물러남, -0.5는 8 cm 더 들어가지만 기울어진 젓가락 주위에서 손가락을 벌리면 물리 폭주(2회 모두). → 기울이지 않고 세운 채로 놓기(기본값). `PLACE_TILT`로 다시 시험할 수 있다.

## 10-30 IK로 집기 (위치가 바뀌어도) — `scripts/check_ik_grasp.sh`
고정 관절값 대신 **젓가락 위치(x, y, z)에서 관절값을 계산**한다. `scripts/omx_ik.py` (해석적 IK, MoveIt 없이).
- **방식:** joint1로 방향을 맞추고, joint2~4는 평면 2링크 문제로 푼다. 그리퍼는 항상 수직 아래(q2+q3+q4 = π/2), joint5(손목 회전)는 q5 = q1 − yaw로 손가락이 닫히는 방향을 고정한다.
- **치수:** OMX-F URDF(open_manipulator_description omx_f) + `protos/LimoOmx.proto`의 장착 높이 0.06 m(추정). 손끝 기준점은 URDF의 end_effector_link (link5 기준 0.09193, −0.0016, 0).
- **왜 MoveIt이 아니라 해석적 IK:** OMX-F는 수직 그리퍼일 때 닫힌 식으로 풀리고, Webots 컨트롤러와 MoveIt 연결 없이 바로 쓸 수 있어서. MoveIt은 충돌 회피가 필요해지면 붙인다.
- **검증:** `omx_ik.py --selftest`(손으로 맞춘 GRASP·LIFT 자세의 FK→IK 왕복 오차 < 1e-16 m), 그리고 시뮬에서 감시 로봇이 잰 실제 손끝 위치(link5 pose, `DEF LINK5`)와 목표의 차이.
- **시험:** 감시 로봇(`grasp_probe.py`, `TRIAL_XY`)이 받침대와 젓가락을 5곳에 옮겨 놓고, 위(+9 cm) → 벌리기 → 내려가기 → 닫기 → 들기(+7 cm) → 3초 유지. 월드는 `worlds/limo_omx_ik_grasp.wbt`(집기 월드 + `DEF HOLDER`).

| 시도 | 목표 x, y (월드, m) | 계산된 관절값 [q1..q5] | 손끝 오차 (시뮬 측정) | 젓가락 z 닫음 → 들기 → 유지 | 결과 |
|---|---|---|---|---|---|
| 1 | 0.230, −0.0017 | [−0.0004, 0.6651, −0.1229, 1.0286, −0.0004] | 0.4 mm | 0.110 → 0.180 → 0.180 | PASS |
| 2 | 0.240, 0.050 | [0.2026, 0.7995, −0.3576, 1.1289, 0.2026] | 0.4 mm | 0.110 → 0.180 → 0.180 | PASS |
| 3 | 0.210, −0.050 | [−0.2154, 0.5549, 0.0678, 0.9481, −0.2154] | 0.4 mm | 0.110 → 0.180 → 0.180 | PASS |
| 4 | 0.250, −0.060 | [−0.2199, 0.9253, −0.5784, 1.2238, −0.2199] | 0.4 mm | 0.110 → 0.180 → 0.180 | PASS |
| 5 | 0.200, 0.060 | [0.2837, 0.5107, 0.1437, 0.9165, 0.2837] | 0.4 mm | 0.110 → 0.180 → 0.180 | PASS |
**5 / 5 PASS** (손끝 오차는 모두 dz = −0.4 mm, 나머지 축 ≤ 0.1 mm; 경고 requested-position 0, contact-points 0, errors 0).
회귀: `check_grasp.sh` PASS(lift_dz +0.070 m), `check_pick_place.sh` PASS(odom 0.5136 m, 실제 0.5132 m, 젓가락 식탁 위 z 0.093, 3초 정지).

**실패한 시도 (원본 숫자)**
- 1차: 위 자세를 +5 cm(월드 z 0.212)로 했더니 젓가락 윗끝(z 0.215)보다 낮아서, 다가가는 동안 손가락이 젓가락을 밀었다 → 5/5 FAIL (닫기 전 젓가락 x 0.230→0.221, 기울기 6°). +9 cm로 바꿈(손으로 맞춘 자세와 같은 높이).
- 2차(+9 cm): 1번만 PASS. joint1 ≠ 0인 3·4·5번은 손끝 오차 0.4 mm로 정확했지만, 손가락이 네모난 젓가락을 비스듬히 쥐어서 미끄러졌다(기울기 9~11°, 들어 올림 0 m). q5 = q1 − yaw로 손가락 방향을 맞춰 해결.
- 2차의 (0.26, 0.04)는 위 자세가 닿지 않는다(수직 그리퍼로 y=0에서 x ≤ 0.262). 그래서 (0.24, 0.05)로 바꿨다.

## 10-30 위치 기반 집기 → 이동 → 놓기 (IK) — `scripts/check_ik_pick_place.sh`
모든 팔 자세를 `omx_ik.py`로 계산한다 (고정 관절값 없음). 입력은 젓가락 위치 (cx, cy)와 놓을 위치 (px, py), 둘 다 월드 좌표(LIMO 시작점 = 원점).
- **순서:** 옆 받침대 위 → 벌리기 → 내려가기 → 닫기 → 들기 → 옆 높은 자세 → 앞 높은 자세(운반) → `drive_distance.py`로 D m 전진(odom) → 놓을 곳 위 5 cm → 놓기 높이 → 넓게 벌리기(0.9) → **손가락으로 +y 5 cm 밀기** → 벌린 채 4.3 cm 들기 → 0.12 m 후진 → 앞 높은 자세.
- **놓을 위치 → 로봇 기준 좌표:** 로봇이 아는 위치(odom)로 바꾼다 (직진만 하므로 회전 없음). 시뮬의 참값(감시 로봇)은 평가에만 쓴다.
- **놓기 높이:** 젓가락 아랫끝이 식탁 윗면 +5 mm가 되게 (손끝 → 젓가락 아랫끝 0.1567 m, 집을 때 손끝 z 0.1617, 아랫끝 0.005).
- **손목 방향:** yaw = joint1을 90°로 반올림한 값 → 손목 회전이 최소, 네모 젓가락의 면과 손가락이 평행.
- **놓기 보정 (쓰러짐):** 세워 놓은 젓가락은 놓으면 쓰러져 눕는다. 밀지 않았을 때는 쓰러지는 쪽이 정해지지 않았다(이번 +y 11.7 cm, `check_pick_place.sh`에서는 −y 11.7 cm). 벌린 손가락으로 +y로 5 cm 밀면 항상 +y로 쓰러지고, 누운 젓가락 중심은 놓은 점에서 **+y 11.5 cm, x ±0.0 cm** (2회 같음). 그래서 놓는 점 = 목표 − (0, 0.115) (`FALL_DY`, `NUDGE_DY`).
- **월드:** `worlds/limo_omx_ik_pick_place.wbt` = `limo_omx_pick_place.wbt` + `DEF HOLDER` (감시 로봇이 받침대를 옮길 수 있게). 기존 월드는 바꾸지 않았다.

**결과 (기본 4조합, 화면 없이, 원본 숫자)** — 놓는 점은 목표에서 (0, −0.115)를 뺀 곳
| 시도 | 젓가락 (cx, cy) | 목표 (px, py) | D | 실제 이동 (odom) | 놓기 손끝 오차 | 끝난 젓가락 위치 | 목표 오차 | 결과 |
|---|---|---|---|---|---|---|---|---|
| 1 | −0.0096, 0.2413 | 0.720, 0.000 | 0.50 | 0.5135 (0.5135) | dz −0.4 mm | 0.7240, −0.0002, z 0.093 | 0.4 cm | PASS |
| 2 | 0.030, 0.230 | 0.740, 0.060 | 0.50 | 0.5141 (0.5144) | dz −0.4 mm | 0.7425, 0.0598, z 0.093 | 0.3 cm | PASS |
| 3 | −0.050, 0.220 | 0.700, 0.030 | 0.50 | 0.5127 (0.5130) | dz −0.4 mm | 0.7024, 0.0296, z 0.093 | 0.2 cm | PASS |
| 4 | 0.000, 0.200 | 0.760, 0.080 | 0.55 | **0.5253 (0.5629)** | dz −0.4 mm | 0.7249, 0.0798, z 0.093 | **3.5 cm** | **FAIL** |
**3 / 4 PASS.** 모든 시도에서 들고 이동함, 식탁 위, 3초 정지, 경고 requested-position 0 · contact-points 0 · errors 0.

**실패 원인 (4번):** odom은 0.563 m를 셌는데 실제로는 0.525 m에서 멈췄다. 다시 돌려도 같았다(실제 0.5253, odom 0.5638, 오차 3.6 cm). LIMO 앞바퀴가 식탁 윗면 충돌 상자(z 0.05~0.09, 앞 가장자리 x 0.67)에 걸리는 거리다: 0.525 + 바퀴 위치·반지름 ≈ 0.67. 그래서 **이 식탁에는 LIMO가 x ≈ 0.525보다 더 다가갈 수 없고**, 그 상태에서 바퀴가 헛돌아 odom만 늘었다. 로봇은 odom을 믿고 놓기 때문에 오차가 그대로 놓기 오차가 됐다 (팔·IK 오차는 0.4 mm로 정상). 실제 종이컵 다리 식탁도 윗면이 바퀴 높이와 비슷해서 같은 일이 생길 수 있다 → 식탁 앞 정지 거리를 정하거나 카메라로 식탁을 보고 위치를 보정해야 한다.
**추가 시도 (5번, D=0.50으로 같은 목표):** 놓기 위 자세(+5 cm)의 IK가 "out of reach"로 거부 → 팔을 움직이지 않고 FAIL (젓가락은 손에 든 채). 수직 그리퍼로는 놓을 높이 근처에서 로봇 기준 x ≈ 0.245 m까지만 닿는다.
**놓기 보정을 정한 시도:** 밀기 없음 → +y 11.7 cm (1회), 밀기 5 cm → +y 11.5 cm, x ±0.0 (2회, 목표 (0.720, 0.000)과 (0.740, 0.060)).
회귀: `check_grasp.sh` PASS (lift_dz +0.070 m), `check_pick_place.sh` PASS (odom 0.5138 m, 실제 0.5134 m), `check_ik_grasp.sh` 5/5 PASS.

## 10-30 놓기 방향 자동 선택 + 안전 주행 한계 — `scripts/check_ik_pick_place.sh` (2차)

**코디네이터가 찾은 실패 (1차 스크립트, c652ae5):** `TRIALS="-0.030,0.225,0.730,-0.030,0.50"` → 쓰러짐 보정이 항상 +y라서 놓는 점이 base (0.216, −0.145)로 밀려 IK 범위 밖 → `IK failed (place)` → 젓가락을 든 채로 끝 (z 0.248) → FAIL. 식탁 오른쪽(y<0) 목표는 늘 이렇게 된다.

**바꾼 것**
- **밀기 방향을 목표마다 고른다** (`SIDE=auto`): +y로 밀면 놓는 점 = 목표 − (0, `FALL_DY` 0.115), −y로 밀면 = 목표 + (0, `FALL_DY_NEG`). 놓는 점이 base x축에 가까운 쪽을 먼저 쓰고, IK가 안 되면 반대쪽.
- **−y 쓰러짐은 대칭이 아니다 (측정):** 놓는 점 (0.7196, 0.0344) → 끝 (0.7048, −0.0869): dy −0.121, dx −1.5 cm / 놓는 점 (0.6997, 0.0844) → 끝 (0.6652, −0.0393, **z 0.003 = 식탁 앞으로 떨어짐**): dy −0.124, dx −3.5 cm. x 쏠림이 joint1에 비례(8.9, 8.4 cm/rad) → `FALL_DY_NEG=0.122`, `KX_NEG=0.086`(놓는 점 x += 0.086·joint1)로 보정.
- **안전 주행 한계:** LIMO 앞끝 = 앞바퀴 중심 x 0.100 + 반지름 0.045 = 0.145 (`protos/LimoOmx.proto`). 바퀴 윗면(z 0.09)이 식탁 상자 아랫면(z 0.05)보다 높아 식탁 앞 가장자리(x 0.67)에 걸린다. 최대 주행 = 0.67 − 0.145 − 여유 0.005 − 초과 이동 0.015 = **0.505 m**, 넘으면 잘라서 "drive clipped"를 출력.
- **놓기 가능 여부를 미리 검사:** 시뮬을 켜기 전에 예상 위치(주행 + 0.015)로 양쪽 IK를 풀어 보고, 둘 다 안 되면 집지 않고 "REFUSED"로 끝낸다(FAIL로 셈). 든 채로 끝나는 일이 없어진다.

**결과 (9조합, 화면 없이, 원본 숫자)** — 7/9 PASS
| # | 젓가락 → 놓을 목표 (월드), 주행 | 방향 | 끝 위치 | 오차 | 결과 |
|---|---|---|---|---|---|
| 1 | (−0.0096, 0.2413) → (0.720, 0.000), 0.50 | +y | (0.7196, −0.0011) | 0.1 cm | PASS |
| 2 | (0.030, 0.230) → (0.740, 0.060), 0.50 | +y | (0.7426, 0.0598) | 0.3 cm | PASS |
| 3 | (−0.050, 0.220) → (0.700, 0.030), 0.50 | +y | (0.6997, 0.0299) | 0.0 cm | PASS |
| 4 | (0.000, 0.200) → (0.760, 0.080), 0.55 → **0.505로 잘림** | +y | (0.7624, 0.0798) | 0.2 cm | PASS (1차는 식탁에 걸려 3.5 cm FAIL) |
| 5 | (0.010, 0.235) → (0.710, 0.040), 0.50 (코디네이터) | +y | (0.7129, 0.0397) | 0.3 cm | PASS |
| 6 | (−0.030, 0.225) → (0.730, −0.030), 0.50 (코디네이터) | 없음 | — | — | **REFUSED** (양쪽 다 범위 밖) |
| 7 | (−0.0096, 0.2413) → (0.720, −0.080), 0.50 | −y | (0.7209, −0.0810) | 0.1 cm | PASS |
| 8 | (0.020, 0.230) → (0.740, −0.060), 0.50 | 없음 | — | — | **REFUSED** (양쪽 다 범위 밖) |
| 9 | (0.000, 0.230) → (0.700, −0.100), 0.50 | −y | (0.6941, −0.1014) | 0.6 cm | PASS |

모든 실행 경고: requested-position 0, contact-points 0, errors 0. 회귀: `check_grasp.sh` PASS(lift_dz +0.070), `check_pick_place.sh` PASS, `check_ik_grasp.sh` 5/5 PASS.

**남은 한계:** 세워서 놓으면 젓가락이 약 12 cm 쓰러지므로, 놓는 점은 목표에서 ±12 cm 떨어져야 하고 팔은 x ≈ 0.245 m까지만 닿는다. 그래서 식탁 오른쪽 중간(y −0.03~−0.06, x 0.73~0.74 근처)은 두 방향 모두 닿지 않는다(#6, #8). 해결하려면 젓가락을 눕혀서 놓는 동작이 필요하다. 실제 로봇에서는 odom만 믿지 말고 카메라로 식탁 가장자리를 보고 주행 거리를 정해야 한다(문서만, 미구현).

## 10-30 눕혀 놓기 (lay-down) — `scripts/check_ik_pick_place.sh` (3차, `scripts/lay_place.py`)
세워 놓으면 젓가락이 약 12 cm 쓰러져서, 식탁 오른쪽 가운데 목표((0.730,-0.030), (0.740,-0.060))는 거부됐다(2차, 코디네이터 확인).
**방법:** 세워서 집은 젓가락을 들고 온 높이(base z 0.1547)에서 그리퍼를 수평(pitch 0)으로 3단계(60°·30°·0°)로 돌리며
놓을 점 위로 옮긴다 → 젓가락이 팔 방향(반지름 방향)으로 눕는다. 그다음 수평을 유지한 채 3 cm씩 내려
젓가락 축이 식탁 윗면 위 `LAY_AXIS_CLEAR`(24 mm)가 되면 벌린다 → 누운 채로 21 mm 떨어져 그 자리에 놓인다.
- 젓가락 중심 = 공구점보다 0.0517 m 앞 (`GRIP_TO_BOTTOM` 0.1567 − 길이/2). q5 = 0이면 손가락이 수평으로 젓가락을 양옆에서 쥔다.
- 24 mm는 **실물 기준**: 손가락 메시가 축 아래로 21.3 mm 내려온다(follower_07 STL z ±21.3 mm). 시뮬 패드는 9 mm라 더 낮게도 되지만 실물에서는 손가락이 식탁에 먼저 닿는다.
- 내릴 때 한 번에 관절 보간하면 자세가 크게 바뀌어서(관절 공간 경로), 3 cm 간격 직교 경유점으로 내렸다(같은 IK 가지 유지).
- 수평 그리퍼는 낮은 곳에서 가까이 닿지 않는다(예: 중심 base x 0.20이면 범위 밖). 그래서 눕혀 놓기에서는 **주행 거리를 목표에 맞춰 정한다**: 젓가락 중심이 base x `LAY_CX`(0.235)에 오도록 D = 목표 x − 0.235 − 0.015(초과 이동), 0.30~0.505 m로 자름.
- `MODE=auto`(기본): 세워 놓기가 닿으면 세워 놓기, 아니면 눕혀 놓기, 둘 다 안 되면 REFUSED. `MODE=lay`·`MODE=stand`로 강제.
- 모터 값은 실제 사양 그대로(XL430 1.5 N·m, XL330 0.52 N·m).

| # | 젓가락 → 목표 (world) | 방식 | 주행 (odom) | 끝 위치 | 오차 | 젓가락 방향 (의도 대비) | 결과 |
|---|---|---|---|---|---|---|---|
| 1 | (−0.030,0.225) → (0.730,−0.030) | lay | 0.48 (0.4931) | (0.7264,−0.0425) | 1.3 cm | 155.8° (의도 −6.9°, 오차 17.3°) | PASS |
| 2 | (0.000,0.220) → (0.740,−0.060) | lay | 0.49 (0.5037) | (0.7420,−0.0486) | 1.2 cm | 165.6° (−13.6°, 0.8°) | PASS |
| 3 | (0.010,0.235) → (0.760,0.000) | lay | 0.505 (0.5186) | (0.7589,−0.0100) | 1.0 cm | −178.9° (0.0°, 1.1°) | PASS |
| 4 | (−0.040,0.215) → (0.780,−0.040) | lay | 0.505 (0.5183) | (0.7798,−0.0397) | 0.0 cm | 170.6° (−8.3°, 1.1°) | PASS |
| 5 | (0.020,0.230) → (0.725,0.050) | stand(+y) | 0.50 (0.5139) | (0.7274,0.0499) | 0.2 cm | — | PASS |
| 6 | (0.000,0.220) → (0.715,−0.090) | stand(−y) | 0.50 (0.5139) | (0.7136,−0.0912) | 0.2 cm | — | PASS |
| 7 | (0.000,0.200) → (0.800,0.060) | lay | 0.505 (0.5191) | (0.7997,0.0602) | 0.0 cm | −169.5° (11.6°, 1.1°) | PASS |

**7/7 PASS** (MODE=auto, ROS_DOMAIN_ID=93, 화면 없이). 경고: requested-position 0, contact-points 0, errors 0.
1·2번은 2차에서 REFUSED였던 목표. 방향은 막대라서 180° 차이를 같게 본다(yaw_err = mod 180).
회귀: `check_grasp.sh` PASS(lift_dz +0.070), `check_pick_place.sh` PASS, `check_ik_grasp.sh` 5/5, `check_ik_pick_place.sh` 기본 4조합 4/4.
첫 시험(같은 1번 조합 1회): 오차 1.2 cm, 방향 오차 15.6°. 1번은 두 번 다 방향이 15~17° 돌아갔다(떨어질 때 회전), 나머지는 약 1°.
**한계:** 수평 그리퍼 자세에서 joint2 최대 약 1.49 rad, joint4 약 −1.85 rad를 쓴다. OMX-F 공식 설정에 관절 위치 한계가 없어(URDF ±2π, MoveIt joint_limits에 position 없음) 실물에서 이 자세가 되는지는 **확인 필요**. 팔 링크에는 충돌 모양이 없어서(폭주 때문에 제거) 팔이 LIMO 본체·식탁과 닿는지는 시뮬이 잡지 못한다.

## 10-30 실물 관절 한계 + 팔 충돌 검사 (4차)

실물 팔로 옮기기 전에 시뮬과 실물의 차이 두 가지를 막았다: (A) 실제 관절 한계, (B) 팔이 LIMO·식탁·받침대에 부딪히는지.

### A. 관절 한계 (출처)
ROBOTIS `open_manipulator` (jazzy) `open_manipulator_description/ros2_control/omx_f.ros2_control.xacro`의 Dynamixel
`Min/Max Position Limit` 레지스터를 `dynamixel_hardware_interface/param/dxl_model/xl430_w250.model`·`xl330_m288.model`의
변환식(rad = tick × 0.0015339807878856412 − π)으로 바꿨다. MoveIt `joint_limits.yaml`(omx_f)에는 위치 한계가 없다.

| 관절 | 레지스터 | 한계 (rad) | 비고 |
|---|---|---|---|
| joint1 (ID11) | Operating Mode 4 (확장 위치) | **±π (가정)** | 레지스터 한계 없음. 케이블 때문에 보수적으로 가정 |
| joint2 (ID12) | 830 ~ 3129 | −1.8684 ~ 1.6582 (−107° ~ 95°) | |
| joint3 (ID13) | 1024 ~ 3140 | −1.5708 ~ 1.6751 (−90° ~ 96°) | |
| joint4 (ID14) | 0 ~ 4095 | −3.1416 ~ 3.1401 | 한 바퀴 |
| joint5 (ID15) | 0 ~ 4095 | −3.1416 ~ 3.1401 | 한 바퀴. IK가 손목 회전을 ±π로 감아서 씀 |
| gripper (ID16) | Operating Mode 5 (전류 기반 위치), 한계 없음 | **−0.2 ~ 1.0 (가정)** | 팀 실측 텔레오퍼레이션 범위는 0.02 ~ 0.70 rad(노션 트러블슈팅). 우리 놓기 동작의 0.9 벌림은 이 실측 범위를 넘는다 → 실물에서 확인 필요 |

- 모터 0점 = URDF 0점이라고 가정했다 (xacro에 Homing Offset 없음, `state_following_offset 0.0`).
- 적용: `protos/OmxFArm.proto` 모터의 `minPosition/maxPosition`, `scripts/omx_ik.py`의 `LIMITS`(넘으면 "joint limit … out of reach"로 거부).
- 결과: 이번 시험의 모든 자세가 한계 안이라 **한계 때문에 거부된 시험은 없다.** 눕혀 놓기의 joint2 약 1.49 rad는 한계 1.658까지 약 10° 남는다.

### B. 팔 충돌 모양 + 접촉 감시
- `protos/OmxFArm.proto`: link1 Box, link2 Capsule, link3 Capsule, link4 Box, link5 Box (실제 크기 근사, 메시 아님). 손끝 패드는 그대로.
- 시험 월드 4개의 LIMO에 `selfCollision TRUE` (팔 ↔ LIMO 본체, 팔 ↔ 팔). 메시가 아니라서 물리 폭주는 없었다 (requested-position·접촉점 경고 0).
- `controllers/grasp_probe/grasp_probe.py`: LIMO 전체의 접촉점을 받아 **팔 링크 충돌 모양 위에 있는 점**을 그 링크의 접촉으로 본다
  (PROTO 안 노드는 따로 추적이 안 돼서 위치로 판단). 상대는 식탁·받침대·젓가락·바닥 목록에서 같은 점을 찾고, 없으면 `unknown`
  (LIMO 본체나 팔 자신). `scripts/contact_summary.py`가 시험마다 한 줄로 출력하고 `ARM_COLLISION=YES/no`를 붙인다.
- 검출 확인: 팔을 일부러 LIMO 위로 접는 동작과 앞 아래로 뻗는 동작에서 접촉이 잡혔다 (`collide_test`, 저장소에는 없음).

### 결과 (화면 없이, 원본)
| 시험 | 결과 | 팔 충돌 |
|---|---|---|
| `check_grasp.sh` | PASS (lift_dz +0.070) | 없음 (손끝–젓가락 접촉만) |
| `check_pick_place.sh` | PASS (실제 이동 0.5128 m, 식탁 위 z 0.093) | 없음 |
| `check_ik_grasp.sh` | 5/5 PASS | 5곳 모두 없음 |
| `check_ik_pick_place.sh` 기본 4조합 (세워 놓기) | 4/4 PASS (오차 0.1 ~ 0.3 cm) | 4개 모두 없음 |
| 눕혀 놓기 9조합 (1회차) | 6/9 PASS | **9개 모두 YES** |
| 눕혀 놓기 9조합 (2회차, 판정 허용 6 mm) | 5/9 PASS | **9개 모두 YES** |

눕혀 놓기 2회차 (목표 → 결과, 놓은 위치 오차, 방향 오차, 팔 접촉 샘플 수):
(0.730,−0.030) FAIL 7.9 cm 68° 643 · (0.740,−0.060) FAIL 3.1 cm 2° 643 · (0.760,0.000) PASS 2.5 cm 25° 526 ·
(0.780,−0.040) PASS 1.0 cm 3° 528 · (0.800,0.060) PASS 0.1 cm 1° 188 · (0.750,−0.045) FAIL 5.5 cm 26° 677 ·
(0.770,0.020) PASS 0.1 cm 1° 514 · (0.735,−0.050) FAIL 33.9 cm 57° 682 · (0.790,0.030) PASS 0.5 cm 1° 424.

- **눕혀 놓기에서 손목(link4)이 LIMO 앞쪽에 닿는다.** 디버그 출력으로 확인한 접촉 위치는 월드 (0.61, −0.03~0.00, 0.182)이고
  LIMO 앞 깊이 카메라 상자 근처다 (팔 놓는 동안 약 27 초). 분류는 `unknown`으로 나오지만 위치로 보면 LIMO 본체다.
- 충돌 모양이 없을 때 7/7, 4/4였던 눕혀 놓기가 충돌을 넣자 5~6/9로 떨어졌다. **실물에서도 같은 자세면 손목이 LIMO에 부딪힐 수 있다.**
  단 팔 장착 높이 0.06 m가 추정값이라, 실측 높이에 따라 결과가 달라질 수 있다.
- 세워 놓기와 집기는 충돌이 없다.

## 10-30 베이스 위치 선택 (ADR-4) + 그리퍼 0.70 제한 (5차) — `scripts/base_pose.py`, `scripts/turn_angle.py`

4차에서 눕혀 놓기는 팔 충돌 검사를 켜자 **모든 시험에서 손목이 LIMO 앞쪽에 닿았다** → 실물에서 안전하지 않음.
그래서 기본을 **세워 놓기만**(`MODE=stand`)으로 바꾸고, 세워 놓기가 닿지 않던 자리는 **LIMO가 서는 위치를 바꿔서** 해결한다.

**방법 (`scripts/base_pose.py`)**
- LIMO는 odom으로 D m 직진 → **제자리에서 YAW만큼 회전**(`turn_angle.py`) → 세워 놓기(놓을 점 위에서 열기 → 옆으로 S 방향 5 cm 밀기 → 젓가락이 측정된 거리만큼 쓰러짐).
- 목표마다 YAW(−40~+40°, 2° 간격) × D(0.30~0.505 m, 5 mm 간격) × S(±1)을 모두 따져, 놓기 자세 4개(위·놓기·들기·밀기)가 IK 범위와 **실물 관절 한계** 안에 있고, 회전하는 동안 **앞바퀴가 식탁 상자에 닿지 않는**(바퀴 윗면이 식탁 상자 높이) 조합을 고른다. 회전이 작은 것을 먼저, 같은 회전이면 IK 여유가 큰 것을 고른다(여유 ≥ 1 cm 우선).
- 움직인 뒤에는 **odom 자세(x, y, yaw)로 놓을 점을 다시 계산**한다(`base_pose.py eval`).
- `BASE=fixed`는 이전 방식(정면 고정 접근, 회전 없음)으로, 비교용이다.
- `turn_angle.py`: 첫 시도에서 16° 명령에 21°까지 돌아서(지연), 지연 보정(0.25 s) + 느린 재보정을 넣었다 → 명령 대비 odom 오차 ≤ 0.45°, odom 대비 실제(감시 로봇) ≤ 0.6°.
- 감시 로봇(`grasp_probe.py`)에 `limo_yaw_deg`를 추가해 실제 자세를 같이 출력한다.

**그리퍼 0.70 제한과 쓰러짐 재측정**
- 놓을 때 벌림을 0.9 → **0.70**(팀 실물 텔레오퍼레이션 범위 0.02~0.70)으로 제한했다(`GRIP_OPEN_MAX`).
- 쓰러짐(끝 위치 − 놓은 점, 베이스 기준)을 다시 쟀다. −y 쪽: dx −1.9 −1.9 −1.9 −1.9 −2.1 −2.8 −2.0 cm, dy −12.1 −12.5 −12.4 −12.2 −12.1 −12.0 −12.2 cm (7회). +y 쪽: dx +1.0, dy +12.0 cm (1회).
- **바뀐 점:** +y 쓰러짐 11.5 → 12.0 cm. −y 쪽의 x 쏠림은 joint1에 비례(KX_NEG 0.086 m/rad)가 아니라 **거의 일정한 −2 cm**였다 → `FALL_DX_NEG −0.021`, `FALL_DX_POS +0.010`, `FALL_DY 0.120`, `FALL_DY_NEG 0.122`, `KX_NEG 0`.
- 보정 전 1회차(같은 9조합)는 7/9였고, (0.780, −0.040)이 4.5 cm로 FAIL이었다. 잘못된 x 보정 때문에 "닿는다"고 판단한 자리였고, 보정 후에는 닿지 않는 자리로 바르게 거부된다.

**최종 결과 (팔 충돌 검사 켬, 9조합, `BASE=plan`)** — 7/9 PASS, 2개 거부(닿지 않음), **팔 충돌 0건**

| # | 목표 | D (m) | YAW | S | 실제 자세 (probe) | 오차 | 결과 |
|---|---|---|---|---|---|---|---|
| 1 | (0.730, −0.030) | 0.47 | −24° | +1 | x 0.4840, yaw −23.13° | 0.3 cm | PASS |
| 2 | (0.740, −0.060) | 0.47 | +24° | −1 | x 0.4826, yaw 23.14° | 0.4 cm | PASS |
| 3 | (0.750, −0.045) | 0.465 | +32° | −1 | x 0.4788, yaw 31.03° | 1.3 cm | PASS |
| 4 | (0.735, −0.050) | 0.475 | +20° | −1 | x 0.4882, yaw 19.22° | 0.2 cm | PASS |
| 5 | (0.760, 0.000) | 0.47 | −28° | +1 | x 0.4830, yaw −27.26° | 0.4 cm | PASS |
| 6 | (0.780, −0.040) | — | — | — | — | — | **REFUSED** (닿는 자세 없음) |
| 7 | (0.800, 0.060) | — | — | — | — | — | **REFUSED** |
| 8 | (0.725, 0.050) | 0.505 | 0° | +1 | x 0.5182 | 0.3 cm | PASS |
| 9 | (0.715, −0.090) | 0.505 | 0° | −1 | x 0.5182 | 0.2 cm | PASS |

모든 실행에서 팔 링크 접촉(LIMO·식탁·받침대·바닥) 0, requested-position·접촉점·오류 경고 0. odom과 실제 위치 차이 0.0 cm, 방향 차이 ≤ 0.6°.

**정면 고정 접근 vs 베이스 위치 선택 (ADR-4 비교, 같은 조건·같은 쓰러짐 모델)**

| | 정면 고정 접근 (`BASE=fixed`) | 베이스 위치 선택 (`BASE=plan`) |
|---|---|---|
| 위 9조합 실제 실행 | 2/9 PASS (오차 0.4, 0.3 cm), 7개 거부 | 7/9 PASS (오차 0.2~1.3 cm), 2개 거부 |
| 식탁 격자 계산 (x 0.69~0.88, y −0.20~0.20, 420점) | 142/420 닿음 | 195/420 닿음 (+37%) |
| 팔 충돌 | 0 | 0 |
격자는 `base_pose.py grid`로 계산한 것이고(시뮬 실행 아님), x 0.80 이상은 어느 쪽도 거의 닿지 않는다.

**회귀:** `check_grasp.sh` PASS (lift_dz +0.070), `check_pick_place.sh` PASS (odom 0.5129, 실제 0.5126), `check_ik_grasp.sh` 5/5 PASS.

## 10-31 2자리 세팅 (데모 과제, 시뮬) — `scripts/check_two_seats.sh`, `scripts/seats.py`, `scripts/go_to_pose.py`
한 번의 Webots 실행에서 두 번 왕복한다(재시작 없음 → odom 오차가 실물처럼 쌓인다). 월드: `worlds/limo_omx_two_seats.wbt`
(젓가락 2개, LIMO 왼쪽 받침대 (−0.040, 0.225) / (0.030, 0.230), 7 cm 간격).
```
식탁 자세(지금은 감시 로봇 DEF TABLE, 나중엔 카메라) -> seats.py: 로봇 쪽 긴 변의 자리 1(왼쪽)·2(오른쪽), 젓가락 놓을 점
왕복 k: 받침대 k에서 집기(받침대 위치를 odom 자세로 base 좌표로 변환) -> (필요하면) 옆 차선으로 이동 -> 차선 자세에서 다시 계획
        (base_pose, ADR-4) -> 세워 놓기(그리퍼 0.70) -> 12 cm 후진 -> 집(0,0,0)으로 odom 복귀
```
**자리 계산 (ADR-3):** 식탁 80×60, 자리 40×30. 로봇에 가까운 긴 변이 자리 1·2. 손님은 그 변에 앉아 식탁 안쪽을 보므로 "손님 오른쪽" = 로봇 오른쪽.
젓가락 점 = 자리 오른쪽 변에서 5 cm(`SEAT_RIGHT_IN`), 식탁 가장자리에서 5 cm 안(`SEAT_DEPTH_IN`). 팔이 식탁 안 8 cm 정도까지만 닿아서 가장자리 근처로 잡았다.
그 점이 닿지 않거나 IK 여유가 2 cm(`REACH_MARGIN`) 미만이면 자리 안에서 가장 가까운 점(1 cm 격자)을 쓴다.
- 이 월드에서: 자리 1 점 (0.72, 0.05) 차선 0 / 자리 2 점 (0.72, −0.35) 차선 y −0.228 (둘 다 원래 점 그대로)

**차선(approach lane):** 자리의 y가 출발선에서 10 cm 넘게 떨어지면 먼저 x=0(식탁에서 먼 곳)에서 옆으로 이동한다(회전→직진→회전, `go_to_pose.py`).
차선 후보는 자리 y, 자리 y − 12.0(+y로 밀 때), 자리 y + 12.2 cm(−y로 밀 때)이고, 놓는 점이 로봇 정면에 오는 쪽이 IK 여유가 가장 크다.
감시 로봇(`grasp_probe.py`)에 젓가락 2(DEF CHOP2/HOLDER2, 접촉 분류 포함)와 식탁 자세 열을 뒤에 추가했다(다른 스크립트는 그대로 동작).
**놓는 점은 식탁 위여야 한다**(가장자리에서 3 cm, `RELEASE_MARGIN`). 차선 이동 뒤에는 실제 odom 자세에서 다시 계획한다(`seats.py plan`).

### 결과 (화면 없이, 원본 숫자)
| 실행 | 자리 1 (0.72, 0.05) | 자리 2 (0.72, −0.35) | 집 복귀 후 odom vs 실제 (2회 왕복 뒤) | 결과 |
|---|---|---|---|---|
| 4 | 0.4 cm, 안 | 0.9 cm, 안 | 0.4 cm, +1.01° | PASS |
| 5 | 0.4 cm, 안 | 0.8 cm, 안 | 0.3 cm, +0.92° | PASS |
| 6 | 0.2 cm, 안 | **4.1 cm**(dx +4.0), 안, 그 뒤 1.5 cm 더 움직임 | 0.4 cm, +1.03° | **FAIL** |
- 3회 중 2회 PASS. 모든 실행에서 팔 링크 접촉 0, 경고(requested-position·접촉점·오류) 0. 1회 왕복 뒤 odom 오차는 0.0~0.1 cm, 0°(차선 이동 없음).
  2회 왕복 뒤 ~1°의 방향 오차는 차선 이동의 90° 회전 두 번에서 생긴다(스키드 회전 미끄럼) → 실물에서는 카메라로 자세 보정 필요.
- 6회차 자리 2: 같은 조건(차선 y −0.2336, 계획 같음)인데 젓가락이 +x로 4 cm 더 갔다. −y로 미는 세워 놓기의 쓰러짐은 매번 같지 않다(원인 미확인).

### 실패한 시도 (순서대로)
1. 1회차: `ros2 topic echo --once`가 "A message was lost" 줄을 섞어서 odom을 못 읽음 → 왕복 1 실행 안 됨. → `scripts/odom_pose.py`(rclpy)로 바꿈.
   같은 실행의 자리 2: 계획이 +y로 미는 쪽을 골라 놓는 점이 식탁 밖(y −0.47)이 되어 젓가락이 식탁 옆으로 떨어짐(y −0.448, z 0.06) → 놓는 점을 식탁 위로 제한.
2. 2회차: 자리 1 PASS(0.2 cm). 자리 2는 차선 이동이 1.4 cm 더 가서(odom y −0.364) −y 놓기가 닿지 않음 → 거부, 젓가락을 든 채 복귀.
   그런데 후진 없이 식탁 앞(앞바퀴 0 cm)에서 돌아 바퀴가 식탁에 걸려, odom 회전 −34.5°에 실제 −21.5° → 집 복귀 후 odom 오차 **15.5 cm, 13°**.
   → `go_to_pose.py` 정지 지연 1.3 cm 보정, 실패해도 먼저 12 cm 후진, 차선 뒤 실제 자세에서 다시 계획, 차선을 놓는 점이 정면에 오게.
3. 3회차: 자리 1 PASS(0.4 cm). 자리 2 점(0.73, −0.35)은 IK 여유가 1.4 cm뿐 → −y 밀기 때 젓가락이 손가락에 끌려 기울다가 식탁 앞으로 떨어져
   LIMO 앞바퀴와 식탁 사이에 끼어 물리 폭주(젓가락이 날아감). → 자리 안 깊이 6 → 5 cm, IK 여유 2 cm 이상만 사용.

## 10-31 (2차) 윗끝 집기 + 옆으로 서기 + 방향 맞춰 눕혀 놓기 — `scripts/side_place.py`, `scripts/check_two_seats.sh` (PLACE=lay, 기본)
팀장 GUI 데모 피드백: ① 너무 깊게(낮게) 집어서 젓가락이 손목에 닿음 ② 식탁을 정면으로 보고 서서 팔 범위가 줄어듦 ③ 두 번째 젓가락이 튐 ④ 놓은 모양이 지저분함 (ADR-8: 접시 오른쪽에, 자리 오른쪽 변과 나란히 = 식탁 안쪽 방향(+x)으로 눕혀서).

**바꾼 것**
- **A. 윗끝 집기:** 손끝 기준점을 젓가락 윗끝(world z 0.2151)에서 **2.5 cm 아래**(z 0.1901, `GRASP_ZW`)로. 손가락 패드(그리퍼 축 방향 12 mm, 손끝 −9.4~+2.6 mm)가 윗끝에서 1.6~2.8 cm 아래를 잡는다. 윗끝은 손목(link5) 충돌 상자에서 3.3 cm 떨어진다(이전: 손끝 0.1617 = 윗끝 5.3 cm 아래, 윗끝이 link5에서 4.5 mm). 위 자세 +7 cm, 들기 +7 cm, 운반 높이 base z 0.18(젓가락 아랫끝 world 0.14).
- **B. 옆으로 서기 (`side_place.py approach/leg`):** 마지막 자세는 식탁 가장자리와 나란히(식탁을 정면으로 본 방향 대비 ±90°), 팔 쪽이 식탁을 향함. 자리별로 σ=±1(왼쪽/오른쪽 면) 중 경유점이 집에서 가까운 쪽.
  차동 구동은 옆으로 못 가고, 제자리 회전은 바퀴 모서리를 반경 hypot(0.145, 0.110) = 0.182 m로 쓸어서 식탁에 붙어서 돌 수 없다. 그래서
  경유점 S(가장자리에서 0.212 m, 완전 회전 가능) → 가장자리 쪽으로 10° 기운 방향으로 직진(F를 겨냥, 약 0.39 m) → 마지막 10°만 제자리 회전(쓸림 0.145 sin10° + 0.110 cos10° = 0.1335 m) → 베이스 중심이 가장자리에서 **0.1435 m**(여유 1 cm). 떠날 때는 반대로.
  정면 접근은 중심이 0.165 m(앞바퀴 0.145 + 여유 0.005 + 초과 이동 0.015)이고 joint1이 중심보다 11 mm 뒤라서 joint1–가장자리 거리 **0.176 m → 옆으로 0.1435 m (3.3 cm 가까움)**. 옆으로 설 때는 초과 이동이 가장자리와 나란한 방향이라 가장자리 거리에 거의 안 들어간다.
- **C. 방향 맞춰 눕혀 놓기 (`side_place.py lay`, `lay_place.py`):** 그리퍼를 수평(pitch 0)으로 하면 젓가락이 팔의 반지름 방향으로 눕는다(중심은 손끝 0.080 m 앞). joint1을 목표점을 지나는 깊이 방향 선 위에 세우면 반지름 방향 = 깊이 방향. 실제 odom 자세에서는 반지름 선이 목표점을 지나게 계산(위치는 정확, 방향 오차 ≈ 옆 어긋남/반지름, 1 cm당 약 2°).
  순서: 앞 운반 자세 → 옆 높은 자세(수직, 반지름 0.221) → 60°·30°·0° 기울이며 놓을 점 위로 → 3 cm씩 내림 → 축이 식탁 위 24 mm → 벌림(0.70) → 수평 유지하며 올림 → 옆 높은 자세 → 앞 운반 자세.
- **충돌 모델 (계획 단계):** `side_place.py`가 팔 링크 충돌 모양(link2~5, 손끝 패드, OmxFArm.proto와 같음)과 들고 있는 젓가락을 점으로 샘플링해 LIMO 상자(본체, 깊이 카메라, 라이다, 바퀴; 여유 1 cm)·식탁 윗면(여유 8 mm)과 비교한다. 컨트롤러가 관절 공간으로 보간하므로 각 이동을 12등분해 검사. 실물 관절 한계(omx_ik LIMITS) 그대로.
  모델 검증: 10-30 정면 눕혀 놓기에서 실제로 손목이 LIMO 앞에 닿았던 깊이(중심이 가장자리에서 6~8 cm)를 이 모델도 "link4-camera / link4-lidar"로 막는다.
- **자리 점 (`side_place.py points`):** 열 = 자리 오른쪽 변에서 5 cm(접시 오른쪽, 기존 `SEAT_RIGHT_IN`), 깊이 = 닿는 범위 안쪽 2 cm 여유와 "젓가락 양끝이 자리 안 1.5 cm" 중 깊은 쪽 → **두 자리 모두 깊이 0.180 m: 자리 1 (0.850, 0.050), 자리 2 (0.850, −0.350)**, 목표 방향 0°(+x). 젓가락은 깊이 0.075~0.285 m에 놓인다.
- 판정(lay): 자리 안, 위치 오차 ≤ 2 cm, 방향 오차 ≤ 10°(막대라 mod 180), 3초 정지, 그 왕복 동안 팔 링크 접촉 0. `SEATS_RUN="1"`/`"2"`로 한 자리만. 이전 세워 놓기는 `PLACE=stand`.

### 닿는 깊이: 정면 vs 옆 (`python3 scripts/side_place.py depth 0.97 0 0`, 계산, 젓가락 중심의 가장자리로부터 깊이)
| 방식 | 자리 1 열 (y 0.05) | 자리 2 열 (y −0.35) | 막는 것 |
|---|---|---|---|
| 정면 + 세워 놓기 (기존, ADR-4, 옛 집기) | 0.00~0.07 m (쓰러진 젓가락 중심, 방향 제어 없음) | 0.00~0.05 m | IK 범위 |
| 정면 + 눕혀 놓기, 옛 집기 | 0.175~0.190 m | 0.175~0.190 m | 얕으면 link4–카메라/라이다, 깊으면 joint2 한계·범위 |
| 정면 + 눕혀 놓기, 윗끝 집기 | 0.205~0.215 m | 0.205~0.215 m | 얕으면 link3/link4–카메라·라이다·본체, 0.25에서 범위 밖 |
| **옆으로 서기 + 눕혀 놓기, 윗끝 집기** | **0.140~0.250 m** | **0.140~0.250 m** | 얕으면 joint3 한계(팔꿈치), 깊으면 범위 |
- 젓가락 전체가 식탁 위이려면 중심 ≥ 0.105 m. 옆으로 서면 중심 0.14~0.25(가까운 끝 0.035~0.145, 먼 끝 0.245~0.355). 자리 깊이 30 cm 안에 다 들어가는 중심은 0.105~0.195.
- 정면 눕혀 놓기는 1 cm 폭만 충돌 없이 남아 실용적이지 않다(위치 오차 1 cm면 충돌). **ADR-8 수정 근거: 옆으로 서면 젓가락을 깊이 방향으로 자리 안 0.14~0.25 m(중심)에 놓을 수 있다.**

### 결과 (화면 없이, ROS_DOMAIN_ID 103, 팔 충돌 모양·실물 관절 한계·그리퍼 0.70·실제 모터 사양 그대로, 원본 숫자, 빠짐없이)
목표: 자리 1 (0.850, 0.050), 자리 2 (0.850, −0.350), 방향 0°. 오차 = 놓은 뒤 3초 & 실행 끝 (둘이 같았음). "팔 접촉" = 그 왕복 동안 팔 링크(link1~5)가 LIMO·식탁·받침대·젓가락·바닥에 닿은 샘플 수.

| 실행 | 자리 | 놓기 자세 (odom) | 끝 위치 | 위치 오차 | 방향 오차 | 팔 접촉 | 결과 |
|---|---|---|---|---|---|---|---|
| 1 (`SEATS_RUN=1`) | 1 | (0.5287, 0.0592) 89.60° | (0.8522, 0.0511) | 0.2 cm | 0.9° | 0 | PASS |
| 2 (`SEATS_RUN=2`) | 2 | (0.5278, −0.3600) −89.62° | (0.8524, −0.3444) | 0.6 cm | 0.3° | 0 | PASS |
| 4 (`SEATS_RUN=1`) | 1 | (0.5295, 0.0603) 89.62° | (0.8522, 0.0520) | 0.3 cm | 1.0° | 0 | PASS |
| 5 (`SEATS_RUN=2`) | 2 | (0.5283, −0.3593) −89.65° | (0.8497, −0.3506) | 0.1 cm | 0.8° | 0 | PASS |
| 7 (`SEATS_RUN=1`) | 1 | (0.5281, 0.0597) 89.66° | (0.8524, 0.0444) | 0.6 cm | 1.4° | 0 | PASS |
| 8 (`SEATS_RUN=2`) | 2 | (0.5283, −0.3598) −89.66° | (0.8491, −0.3513) | 0.2 cm | 0.8° | 0 | PASS |
| 3 (전체 2자리) | 1 / 2 | (0.5241, 0.0611) / (0.5256, −0.3607) | (0.8602, 0.0432) / (0.8534, −0.3646) | 1.2 / 1.5 cm | 2.5 / 0.8° | 0 / 0 | **PASS** |
| 6 (전체 2자리) | 1 / 2 | (0.5239, 0.0606) / (0.5294, −0.3594) | (0.8601, 0.0428) / **(0.0426, 0.2415) 받침대 옆** | 1.2 / — | 2.4 / — | 0 / 0 | **FAIL** (자리 2: 집기 실패) |
| 9 (전체 2자리) | 1 / 2 | (0.5288, 0.0588) / (0.5294, −0.3603) | (0.8522, 0.0511) / **날아감 (물리 폭주)** | 0.2 / — | 0.8 / — | 0 / 0 | **FAIL** (자리 2: 내리는 중 미끄러짐) |

- **자리별 시험 6/6 PASS** (위치 오차 0.1~0.6 cm, 방향 오차 0.3~1.4°). **전체 `check_two_seats.sh` 1/3 PASS.** 두 실패 모두 2번째 왕복의 젓가락 2.
- **팔 링크 접촉: 9회 실행, 12번 왕복 모두 0** (arm_limo·arm_unknown 포함). 10-30에 손목이 LIMO 앞(카메라)에 닿던 문제는 옆으로 서서 옆으로 내려놓으면 생기지 않았다. 집기·운반 구간의 arm_chop(팔 링크–젓가락)도 모두 0.
- 경고: 모든 실행 requested-position 0, contact-points 0, errors 0. 집 복귀 후 odom 오차: 1회 왕복 0.3~0.8 cm, 2회 왕복 뒤 0.5~1.5 cm, 방향 0.2~1.9°.
- 전체 실행 3·6회차의 자리 1 오차 1.2 cm(dx +1.0, 방향 2.4~2.5°)는 자리별 시험의 자리 1(0.2~0.6 cm)보다 크다. 둘 다 1번째 왕복이라 조건은 같아야 하는데 원인은 확인하지 못했다(그래도 기준 2 cm 안).
- 회귀: `check_grasp.sh` PASS (lift_dz +0.070, 팔 충돌 없음), `check_ik_grasp.sh` 5/5 PASS (둘 다 옛 집기 높이 그대로의 스크립트).

**실패 분석 (원본)**
- 6회차 자리 2: 1번째 왕복 뒤 실제 위치가 odom과 1.5 cm, −0.79° 달라서, 받침대 2 위치(odom으로 계산)가 1.2 cm 어긋났다. 손가락이 내려오며 젓가락 윗부분을 밀어(x 0.030→0.041, 기울기 6→10°) 집지 못했다(fing_unknown 385 = 빈 손가락끼리 닿음). 3회차도 같은 어긋남(1.5 cm)으로 0.9 cm 밀렸지만(기울기 5°) 집혔다. 옆으로 서기는 회전이 많아(약 80°+10°, 돌아올 때 반대) 정면 방식(0.4 cm)보다 odom 오차가 크다.
- 9회차 자리 2: 집을 때 젓가락이 1.2 cm 밀려 올라가고 2.5° 기운 채 잡혔다. 수평으로 돌린 뒤 내려가는 중(손끝 world z 약 0.27, 식탁 위 18 cm) 손가락 사이에서 돌아 빠지고(기울기 89→31°) 물리 폭주로 날아갔다. 팀장이 본 "두 번째 젓가락이 튐"과 같은 증상이 남아 있다. 윗끝 집기는 무게중심까지 8 cm라 수평일 때 돌리는 힘이 옛 집기(5.2 cm)보다 1.5배 크다.
- 개발 중 1회(기록, 판정 전 스크립트 수정으로 결과 출력 없음): 다리(leg)를 가장자리 거리만 맞추게 했더니 경유점 S의 go_to_pose 오차 6 mm 때문에 베이스가 가장자리 방향으로 5 cm 덜 가서(y 0.0115, 목표 0.0612) 방향 오차 7.9°(probe), 위치 0.4 cm. → 다리를 최종 자세 F로 겨누도록 고침(기울기 4~13° 안에서).

## 남은 문제 (TODO)
- [x] **눕혀 놓기 중 손목(link4)이 LIMO 앞쪽에 닿음** → 옆으로 서서 옆으로 눕혀 놓기로 해결, 9회 실행 팔 접촉 0 (10-31 2차). `check_ik_pick_place.sh`의 정면 눕혀 놓기는 여전히 위험(MODE=stand 기본 유지)
- [ ] **2번째 왕복 집기 실패**(odom 오차 1.2~1.5 cm로 받침대를 밀어냄) → 집기 전 받침대/젓가락을 카메라로 다시 보거나, 위 자세를 높이고 손가락을 더 벌려 천천히 내리기, 왕복마다 집 위치 보정 (10-31 2차)
- [ ] **수평으로 내릴 때 젓가락이 미끄러져 폭주**(9회차, 기울게 잡힌 경우) → 잡은 뒤 기울기 검사(감시/카메라)와 다시 잡기, 그리퍼 닫힘 명령·마찰 실측, 기울이는 속도 낮추기 (10-31 2차)
- [ ] 옆으로 서기의 경유점·다리 이동은 장애물 검사 없음(식탁 앞 0.21 m 띠를 따라 약 0.4 m 이동). 식당 맵에서 공간 확인 필요
- [ ] 자리 깊이 0.18 m는 "젓가락 양끝이 자리 안 1.5 cm" 조건으로 정함. 접시 지름·포크 등 다른 식기 배치가 정해지면 열(오른쪽 변에서 5 cm)과 함께 다시 정하기 (ADR-8)
- [x] 놓을 때 그리퍼 벌림을 실물 범위 0.70으로 제한 (`check_ik_pick_place.sh`, 5차). 단 `check_pick_place.sh`(손으로 맞춘 고정 자세)는 아직 `RELEASE_G1=0.9`
- [ ] joint1 한계 ±π는 가정 (확장 위치 모드) (4차)
- [x] 젓가락을 눕혀서 놓기 — 수평 그리퍼로 눕혀 놓기, 7/7 PASS, 2차에서 거부된 목표 포함 (`MODE=auto`, 10-30)
- [ ] 눕혀 놓기 자세의 실물 관절 범위 확인 (joint2 ~1.49 rad, joint4 ~−1.85 rad), 팔 링크와 LIMO·식탁 충돌 확인(시뮬은 팔 링크 충돌 없음)
- [ ] 눕혀 놓을 때 방향이 15~17° 돌아가는 경우(1번 조합): 떨어지는 높이(21 mm)를 줄이려면 손가락 모양을 실측해 `LAY_AXIS_CLEAR` 조정
- [ ] 실제 로봇: 카메라로 식탁 가장자리를 보고 주행 거리 결정 (odom은 걸림·미끄럼을 못 잡음)
- [x] 그리퍼 충돌 모양 — 손끝 Box 패드로 젓가락 집기 PASS (10-30)
- [x] 집는 자세를 젓가락 위치에서 계산 (해석적 IK, 5곳 5/5 PASS, `check_ik_grasp.sh`, 10-30)
- [x] 놓는 자세도 IK로, 집기→이동→놓기를 위치로 (`check_ik_pick_place.sh`, 10-30)
- [ ] 닿는 범위가 좁다: 수직 그리퍼로 위 자세(+9 cm)는 joint1 기준 반경 약 0.27 m까지. 베이스 위치 선택(회전)으로 식탁 가까운 쪽 대부분은 닿지만(5차), (0.780, −0.040), (0.800, 0.060)처럼 먼 자리는 여전히 거부
- [ ] 회전하며 놓기: +y 쓰러짐은 1회만 측정(dx +1.0, dy +12.0 cm) → 더 재기. 실물 LIMO는 스키드 회전이라 시뮬보다 미끄럼이 클 수 있음(카메라로 자세 보정 필요)
- [ ] 카메라로 찾은 젓가락 위치·방향(yaw)을 IK 입력으로 연결, MoveIt(충돌 회피)은 필요할 때
- [ ] 그리퍼 컨트롤러를 OMX 공식과 같은 GripperActionController로 (지금 ForwardCommandController, g1·g2를 따로 명령), mimic 처리
- [x] 집기 → 0.5 m 전진 → 식탁에 놓기 PASS (3/3, `check_pick_place.sh`, 10-30)
- [ ] 세워 놓기는 여전히 쓰러짐 보정(경험값 11.5·12.2 cm)에 기대고 있다. 눕혀 놓기가 실물에서 되면 기본을 눕혀 놓기로 바꿀지 결정
- [ ] odom 오차가 그대로 놓기 오차가 된다 (아래 4번 시도). 식탁·자리 위치를 카메라로 다시 보고 보정해야 함
- [ ] 식탁 높이는 가정값(윗면 0.09 m). 실제 높이가 정해지면 자세 다시 맞추기
- [ ] 손목을 기울여 더 깊이 놓기는 물리 폭주로 실패(얇고 가벼운 젓가락 + 손가락 패드 접촉)
- [ ] 팔 장착 위치·높이 실측 (지금 0.06 m 추정)
- [ ] 유하민 식당 맵(.wbt)에 넣기, LIMO 메시 경량화(교수님 저장소 메시)
- [x] 2자리 세팅(자리 계산 → 젓가락 2개 → 2회 왕복) 시뮬, 3회 중 2회 PASS (`check_two_seats.sh`, 10-31)
- [x] −y로 미는 세워 놓기의 쓰러짐이 매번 같지 않다(6회차 +4 cm) → 기본을 쓰러짐에 기대지 않는 눕혀 놓기(PLACE=lay)로 바꿈 (10-31 2차)
- [ ] 차선 이동의 90° 회전 두 번으로 방향 오차 ~1° → 실물은 카메라로 식탁·자세 보정
- [x] 젓가락 방향(손님 기준 세로) 제어 — 옆으로 서서 눕혀 놓기, 방향 오차 0.3~2.5° (10-31 2차)
- [ ] colcon 패키지로 만들기 (`package.xml` 없음)

## 12/04 시연장 월드 `worlds/room_1204.wbt`
- 실물 시연장(검은 쿠션 펜스로 둘러싼 방)을 그대로 옮긴 월드. 월드 좌표 = room_1204 SLAM 지도 좌표, LIMO 는 최종 출발 자리에 선다.
- 만들기: `python3 scripts/gen_room_1204.py` (직접 고치지 말고 스크립트 값을 고친 뒤 다시 실행)
- 재료: `worlds/room_1204/` (펜스 꼭짓점 `room_1204_walls.json`, 출발 자리 `home_1204.json`), 텍스처 `worlds/textures/room_1204/` (LIMO 녹화 사진의 바닥·펜스 색. 배경 사진은 쓰지 않음)
- 실측: 식기함 60×40, 식탁 65×61, 배치 좌표. **확인 필요(추정값)**: 식기함·식탁 높이(0.114), 펜스 지름(0.30), 꼬깔콘 크기(높이 0.70)
- 미리보기: `worlds/room_1204/preview_top.png`, 식탁 `preview_table.png` (윗면 검정 + 흰 스커트) / 실물 사진 `real_photo_f000.jpg`
- 열기: `webots worlds/room_1204.wbt` (LIMO 컨트롤러는 `<extern>`)

## 12/14 시연장 배치 월드 `worlds/room_1214.wbt`
- 12/14 사진(`worlds/room_1214/real_photo_1214.jpg`)의 배치를 옮긴 월드. 식기함(왼쪽)·식탁(위)·LIMO 출발 자리가 사진과 같고, 방 경계는 쿠션 펜스 대신 **곧은 벽 4개**.
- 월드 좌표: LIMO 출발 자리 = 원점, LIMO 가 +x 를 봄. 식기함 (0.83, 0.75), 식탁 (2.66, -0.44, 사진값에서 LIMO 기준 오른쪽 60 cm 옮김), 벽 안쪽 약 6.98 x 4.95 m (사진의 펜스 선에서 네 방향 0.5 m 넓힌 뒤 가로·세로 1.5배, 12/14 요청. 조금 기울어 있음, 꼭짓점은 스크립트 출력).
- 만들기: `python3 scripts/gen_room_1214.py` (값은 `worlds/room_1214/layout_1214.json` 에서만 고친다. 식기함 모양 함수는 `gen_room_1204.py` 를 그대로 씀)
- 값을 구한 방법: 식기함 윗면(60x40 cm)으로 사진의 카메라 자세를 풀고, 식탁·LIMO·펜스를 바닥에 되돌려 계산 (식탁 변 길이 오차 1~2 cm). 자세한 것은 스크립트 맨 위.
- **확인 필요:** 벽은 실물 펜스보다 넓게 잡았다 (요청). 먼 쪽 위치 오차 10~20 cm 가능. 줄자로 재면 json 만 고친다.
- 미리보기: `worlds/room_1214/preview_compare.jpg` (왼쪽 실물 사진, 가운데 같은 자리에서 본 월드, 오른쪽 위에서 본 월드. 식탁은 요청으로 사진보다 오른쪽 60 cm, 벽은 넓힌 크기). 월드를 열면 처음 시점이 사진을 찍은 자리다.
