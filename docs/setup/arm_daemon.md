# 팔 명령 데몬 (개발용) — 실물 OMX-F 를 원격으로 빠르게 움직이기

> ⚠️ **시연·BT 실행 전에는 데몬을 끈다**: `docker exec open_manipulator bash /root/ts_sim/scripts/arm_daemon.sh stop`
> 데몬은 개발 중에 Claude·사람이 팔을 원격으로 조작하는 도구다. BT·집기 서버·리더 팔·ACT 실행기가 보이면 `run` 을 거부하지만
> (아래 "잠금"), 잠금은 같은 RMW·도메인에서 보이는 것만 안다. 시연 때는 꺼 두는 것이 규칙이다.

## 왜
예전에는 명령마다 `tailscale ssh` → `docker exec` → python·rclpy 시작 → 구독자 연결 대기 → 동작 → **도착 확인 없이 요청 시간 × 1.5 고정 sleep**
→ 확인하려고 다시 ssh 로 `ros2 topic echo --once`. 데몬은 컨테이너 안에 계속 켜져서 관절 상태를 받고 있다가, **도착하면 바로 다음 동작**으로 간다.
클라이언트(`arm_cli.py`)는 rclpy 없이 로컬 소켓으로 JSON 한 줄만 주고받아 수십 ms 에 끝나고, 결과(단계별 도착·시간·남은 오차·그리퍼 값)를 바로 돌려준다.

## 파일 (`table_setting_ws/src/ts_webots_sim/`)
| 파일 | 하는 일 |
|---|---|
| `scripts/arm_daemon.py` | 데몬 (rclpy 노드 하나 + 127.0.0.1 소켓 + ROS 입구 `/ts/arm/*`, 9절) |
| `scripts/arm_cli.py` | 클라이언트, 표준 라이브러리만 |
| `scripts/arm_daemon.sh` | 컨테이너 안에서 켜기·끄기 (`start / stop / restart / status / log`), 팔 드라이버의 RMW·도메인을 복사 |
| `config/arm_daemon.yaml` | 허용 오차·시간 여유·잠금 목록·소켓 주소·ROS 입구·온도 경보 (`ARMD_<키>` 로 덮어쓰기) |
| `config/robot_io.yaml` | (기존) 토픽·그리퍼 방식·`ROBOT_MODE`·`DRY_RUN`·`RIO_*` — 데몬이 그대로 읽는다 |
| `scripts/fake_arm_controller.py`, `scripts/check_arm_daemon.py` | 시험용 가짜 팔과 시험 스크립트 (데스크탑) |

## 1. 컨테이너에 넣기 (LIMO 호스트에서)
```bash
# 데스크탑 저장소 루트 → LIMO ~/ts_sim (sim_code_on_real_limo.md 1-3 과 같음)
tar -C table_setting_ws/src/ts_webots_sim -czf - scripts config | tailscale ssh wego@100.74.196.60 'mkdir -p ~/ts_sim && tar -C ~/ts_sim -xzf -'
# LIMO 에서 컨테이너로 (컨테이너를 새로 만들면 다시)
docker cp ~/ts_sim open_manipulator:/root/ts_sim
```
- 데몬이 쓰는 것: `scripts/{arm_daemon.py, arm_cli.py, arm_daemon.sh, robot_io.py, omx_ik.py, env_config.py}`, `config/{arm_daemon.yaml, robot_io.yaml, environment.yaml}`.
  컨테이너의 ROS Jazzy 에 있는 `python3-yaml`, `control_msgs`, `trajectory_msgs` 만 쓴다 (pip 설치 없음).
- 컨테이너 사용자 홈이 `/root` 가 아니면 경로만 바꾼다.

## 2. 켜기 / 끄기 (팔 드라이버를 켠 뒤)
```bash
# follower_ai (omx_f_follower_ai.launch.py, 팔 명령 /leader/joint_trajectory, 그리퍼 = arm_controller 안 gripper_joint_1) — 기본
docker exec open_manipulator bash /root/ts_sim/scripts/arm_daemon.sh start
# omx_f.launch.py (팔 /arm_controller/joint_trajectory + GripperCommand 액션) 로 켰으면
docker exec -e ARM_LAUNCH=omx_f open_manipulator bash /root/ts_sim/scripts/arm_daemon.sh start
# 리허설 (아무것도 안 보냄)
docker exec -e DRY_RUN=1 open_manipulator bash /root/ts_sim/scripts/arm_daemon.sh start

docker exec open_manipulator bash /root/ts_sim/scripts/arm_daemon.sh status     # 상태
docker exec open_manipulator bash /root/ts_sim/scripts/arm_daemon.sh log 60     # 로그 (/tmp/arm_daemon.log)
docker exec open_manipulator bash /root/ts_sim/scripts/arm_daemon.sh stop       # 끄기 (PID 파일 /tmp/arm_daemon.pid 의 프로세스만)
```
- 백그라운드(`setsid nohup`)로 떠서 `docker exec` 가 끝나도 계속 돈다. 컨테이너를 재시작하면 꺼진다 (자동 시작 안 함 = 의도).
- `start` 는 다른 값(`ROBOT_MODE`, `RIO_*`, `ARMD_*`)도 `docker exec -e 키=값` 으로 받는다.

### RMW·도메인 확인 (처음 한 번 꼭)
데몬은 팔 드라이버와 **같은 RMW·`ROS_DOMAIN_ID`** 로 떠야 관절 상태를 받는다. 기록상 컨테이너는 **Zenoh, `ROS_DOMAIN_ID=30`** 이지만,
11-02/03 에는 LIMO 호스트(Humble, Fast DDS UDP)에서 팔이 움직였으므로 드라이버를 켠 셸에 따라 다를 수 있다 → **확인 필요**.
- `arm_daemon.sh start` 는 `ros2_control_node` 프로세스의 환경(`/proc/<PID>/environ`)에서 `RMW_IMPLEMENTATION`, `ROS_DOMAIN_ID`, `ZENOH_*`,
  `FASTRTPS_DEFAULT_PROFILES_FILE` 등을 복사하고, 쓴 값을 출력한다. 직접 보기:
  ```bash
  docker exec open_manipulator bash -c 'tr "\0" "\n" < /proc/$(pgrep -f ros2_control_node | head -1)/environ | grep -E "RMW|DOMAIN|ZENOH|FASTRTPS"'
  ```
- 켠 뒤 `status` 에서 `rmw`, `domain`, `arm_subscribers: 1`, `src: controller_state`, `state_age_s` 가 0.0x 인지 본다.
  `src: None` / 경고 "5 s 동안 관절 상태 없음" = RMW·도메인이 다르다 (Zenoh 면 `rmw_zenohd` 라우터도 떠 있어야 한다, limo_omx_teleop.md 0번).

## 3. Claude(또는 사람)가 부르는 법
데스크탑에서 ssh 한 번에 묶음 하나:
```bash
tailscale ssh wego@100.74.196.60 "docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py run \
  'A 2.0 [1.5777,-0.6,0.2,1.0,0.0] | A 2.0 [1.5777,-0.1676,0.0718,1.3175,0.0] | G 0.60 0 | G 0.30 1.5 0.60 | C 0.35'"
tailscale ssh wego@100.74.196.60 "docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py status"
tailscale ssh wego@100.74.196.60 "docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py stop"
```
묶음 문법은 `arm_seq.py` 와 같다 (`|` 로 이음):
| 단계 | 뜻 | 데몬이 다음으로 넘어가는 때 |
|---|---|---|
| `A T Q1;Q2;...` | 팔 joint1..5 를 포즈들을 거쳐 (궤적 하나, 전체 T 초 × scale) | 궤적 시간이 지났고 모든 관절이 허용 오차 안에 0.2 s 머묾 = **도착** |
| `G G1 RAMP [FROM]` | `gripper_joint_1` → G1 (이동 시간 max(RAMP, gripper_time)) | 목표 ± 0.05 에 머묾(도착) 또는 0.2 s 동안 0.005 rad 도 안 움직임(**멈춤 = 물건에 막힘**) |

**그리퍼 명령 유지 (arm_joint = follower_ai)**: 데몬은 마지막 `G` 의 목표 G1 을 기억해, 그 뒤 보내는 **모든 팔 궤적(`A`, `stop` 의 자세 유지)에 `gripper_joint_1` = G1 을 함께** 넣는다 — 닫기가 막혀 일찍 넘어가도 들기 동안 그리퍼 명령은 -0.14 로 남는다 (아래 4-1).
| `C MIN` | 쥠 확인: 지금 그리퍼 값 ≥ MIN | 즉시 (데몬이 이미 받고 있는 값). 실패하면 묶음 멈춤 |
| `M NAME` | 표시 (묶음 시작부터 시간) | 즉시 |
| `W S` | S 초 기다림 | S 초 |

옵션: `--scale 1.0` (이번 묶음만 궤적 시간 배수, `min_time_scale` 1.0 보다 작게는 거부), `--tol 0.06,0.06,0.06,0.18,0.08` (이번 묶음만 허용 오차),
`--json` (응답 JSON 그대로), `--addr`, `--timeout`.

응답 예 (가짜 팔):
```
OK 6 단계, 전체 10.03 s (scale 1.50, 상태 controller_state)
  1 A ok 3.01 s (궤적 3.00 = 2.00×1.50)  최대오차 joint4 0.138  오차 0.018 0.018 0.006 0.138 0.000
  ...
  5 G ok 1.20 s 목표 0.30 -> 0.4202 멈춤 (막힘/쥠)
  6 C ok 그리퍼 0.4202 >= 0.35
  끝 자세 q=[...] g=0.4202
```
종료 코드: **0** 성공, **2** 거부 (잠금·문법·관절 한계·그리퍼 최대·다른 run 실행 중·disable·상태 없음·구독자 없음 — 아무것도 안 보냄),
**3** 단계 실패 (도착 못 함 = 시간 초과 → 지금 자세 유지 궤적을 보내고 멈춤, 또는 쥠 확인 실패), **4** 멈춤 (`stop` / 클라이언트 연결 끊김), **1** 데몬에 연결 못 함.

명령: `run "<묶음>"`, `status` (살아 있음, 상태 메시지 나이, 마지막 관절값, 모드·RMW·도메인, 잠금과 이유, 버린 0 메시지 수, 마지막 결과),
`stop` (지금 실제 자세를 0.3 s 안에 목표로 = 더 가지 않음. 그리퍼는 arm_joint 방식이면 기억한 그리퍼 목표를 같이 보내 쥔 힘 유지, action 방식이면 안 건드림),
`disable` (run 거부 + stop) / `enable`. `status` 의 `grip_goal` = 기억한 그리퍼 목표.

안전 동작:
- 묶음 전체를 먼저 검사한다 — 관절 한계(`omx_ik.check_limits`, 실물 한계)·그리퍼 `gripper_open_max` 밖이 하나라도 있으면 **첫 단계도 안 보낸다**.
- run 도중 클라이언트 연결이 끊기면 (ssh 끊김, Ctrl+C) 데몬이 `stop` 과 같게 멈춘다 (`stop_on_disconnect`).
- 데몬을 끄면(SIGTERM) 동작 중이던 팔에 지금 자세 유지 궤적을 보내고 끝난다.
- 소켓은 `127.0.0.1` (또는 Unix 소켓 `ARMD_LISTEN=unix:/tmp/arm_daemon.sock`) 만. 다른 주소는 데몬이 거부한다.
  컨테이너가 network host 라 LIMO 호스트의 127.0.0.1 에서도 열리지만 밖(Wi‑Fi·Tailscale)에서는 안 보인다.
- 실물 모드의 `yes` 확인(robot_io `confirm`)은 없다 — **데몬을 켜는 것이 확인**이다.

## 4. 도착 판정과 허용 오차 정하는 법
- 관절값은 `/arm_controller/controller_state` (JointTrajectoryControllerState `feedback.positions`, 100 Hz) 가 0.5 s 안에 왔으면 그것,
  아니면 `/joint_states`. `/joint_states` 에 섞인 **팔 관절 5개가 모두 정확히 0 인 메시지는 버린다** (2026-11-07 기록, `safe_arm.py`).
  실물 값은 정확히 0.0 이 되지 않는다 (세우기 [0,0,0,0,0] 실측 [0.00, 0.02, 0.07, 0.15, 0.01]).
- 시간 제한 = 궤적 시간 + max(1.5 s, 궤적 시간 × 0.3). 넘으면 그 단계 실패, 응답에 허용 오차 밖 관절과 오차가 나온다.
- 기본 허용 오차 `[0.06, 0.06, 0.06, 0.18, 0.08]` rad. 손목 joint4 는 실물이 0.1~0.15 덜 가서 0.18.
- **정하는 순서**: 물건 없이 자주 쓰는 자세들을 `run` 하고 응답의 `오차` 를 모은다 (`--json` 의 `steps[].err`) →
  관절마다 (가장 큰 오차 + 0.03~0.05) 로 정한다 → `config/arm_daemon.yaml` 의 `tol` 을 고치거나 시험 중에는 `--tol`.
  허용 오차가 너무 작으면 "시간 초과" 로 멈추고(안전), 너무 크면 덜 간 채 다음으로 넘어간다.
- 궤적 시간 배수: `time_scale: null` = robot_io 의 `arm_time_scale` (real 1.5, 예전과 같은 속도). 도착 판정이 있으므로
  1.0 (`--scale 1.0` 또는 `ARMD_TIME_SCALE=1.0`) 으로 줄이면 더 빨라진다 — 실물에서 물건 없이 따라오는지 보고 정한다.

### 4-1. 그리퍼가 막혀 일찍 넘어갈 때 (2026-11-16 수정)
가짜 팔 시연에서 `G -0.14 1.0` 이 컵에 막힌 것을 0.65 s 만에 알아채고 바로 "들기" `A` 를 보냈는데, 그 궤적에 팔 5관절만 있어서
그리퍼 **명령**이 -0.14 가 아니라 그 순간의 보간값(약 +0.15)에 멈췄다. 실물은 쥐는 힘이 (명령 − 실제) 에서 나오므로 느슨하게 쥐거나 놓친다
(`ts_task_manager/config/arm_provisional.yaml`: "명령 -0.14, 실제 0.40").

JTC 동작 근거 (Jazzy `ros-jazzy-joint-trajectory-controller` 4.42.1, 문서에는 빠진 관절 처리가 없어서 소스):
- 새 궤적은 진행 중 궤적을 버린다 ([trajectory replacement](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html#trajectory-replacement): "just forgets the old trajectory").
- 궤적에 없는 관절은 받은 순간의 **명령값**으로 모든 포인트를 채운다 ([`fill_partial_goal()`](https://github.com/ros-controls/ros2_controllers/blob/4.42.1/joint_trajectory_controller/src/joint_trajectory_controller.cpp#L1522)) → 보간 중이던 그리퍼는 거기서 멈춤.
- 새 궤적은 **실제 값**에서 시작해 첫 포인트까지 보간한다 (`interpolate_from_desired_state: false` 기본, follower_ai `hardware_controller_manager.yaml` 도 안 바꿈,
  [같은 파일 L300-L313](https://github.com/ros-controls/ros2_controllers/blob/4.42.1/joint_trajectory_controller/src/joint_trajectory_controller.cpp#L300-L313)).

그래서 고른 방법 = **다음 궤적마다 그리퍼 목표를 포함 + 짧은 첫 포인트**:
- "막힘 직후 그리퍼만 다시 보내기" 만으로는 안 된다 — 바로 다음 `A` 가 또 그리퍼 없는 궤적이면 위 `fill_partial_goal` 때문에 다시 중간값에 멈춘다. 반대로
  모든 팔 궤적에 G1 을 넣으면 JTC 가 어떤 순서로 받든 그 궤적의 그리퍼 목표는 G1 이다 (막힘 뒤 다음 단계가 `C`/`W` 처럼 궤적이 없으면 원래 `G` 궤적이 끝까지 가서 G1 에 도착).
- 넣기만 하면 새 궤적이 그리퍼 **실제 값**(막혀서 0.40)에서 시작하므로 첫 포인트(들기 2~3 s)까지 명령이 0.40 → -0.14 로 천천히 돌아와 들기 초반에 쥐는 힘이 약하다.
  그래서 첫 포인트가 `grip_hold_ramp_s`(0.15 s) × 1.5 보다 늦으면 0.15 s 에 포인트를 하나 더 넣는다 — 팔은 원래 직선 보간 위의 값(경로 그대로), 그리퍼는 G1.
  가짜 시험에서 이걸 끄면(`ARMD_GRIP_HOLD_RAMP_S=0`) 들기 0.35 s 뒤 명령이 아직 0.3 근처다.
- 데몬을 켠 직후처럼 기억값이 없으면 controller_state 의 `reference`(컨트롤러의 지금 명령), 그것도 없으면 지금 실제 값을 쓰고 **경고 로그** (실제 값이면 쥔 힘이 풀릴 수 있으니 `G` 로 다시 닫는다).
- action 방식(GripperActionController)은 팔 궤적과 따로라 영향이 없다. 데몬은 막힘으로 넘어갈 때 goal 을 **취소하지 않는다** — 취소하면
  [`cancel_callback` → `set_hold_position()`](https://github.com/ros-controls/ros2_controllers/blob/4.42.1/gripper_controllers/include/gripper_controllers/gripper_action_controller_impl.hpp#L123-L153)
  이 지금 실제 값을 명령으로 해서 같은 문제가 생긴다. 막힘(stall)으로 끝난 goal 은 명령을 그대로 둔다.

## 5. 잠금 (시연 안전)
`run` 할 때마다 아래를 보고 하나라도 있으면 거부한다 (`status` 의 `lock_reasons` 에 이유):
| 무엇 | 어떻게 보나 | 근거 |
|---|---|---|
| 팔 명령 토픽(`RIO_ARM_TOPIC`)에 **이 데몬 말고 다른 퍼블리셔** | ROS 그래프 `get_publishers_info_by_topic` | 리더 팔(omx_ai/omx_l_leader_ai)·ACT 실행기(`act_client.py`)가 `/leader/joint_trajectory` 에 보냄 |
| `/ts/pick_object`, `/ts/place_object`, `/ts/fold_arm`, `/ts/carry_arm` 이름 | 그래프의 토픽·서비스 이름 (액션은 `/_action/...` 토픽·서비스로 보임) | BT 의 집기·놓기·팔 서버/클라이언트 (`ts_task_manager` config `names`, `mock_servers.py`) |
| 노드 `space_bt_bridge`, `act_client` | 그래프 노드 이름 | py_bt_ros BT 노드 (`modules/ros_bridge.py`), ACT 실행기 |
| 프로세스 명령줄에 `scenarios/table_setting/config.yaml`, `act_client.py`, `omx_l_leader_ai`, `omx_ai.launch` | `/proc/*/cmdline` (같은 컨테이너 안만) | `run_bt.sh`, 리더 launch |
- 목록은 `config/arm_daemon.yaml` 의 `lock_*` (BT 서버 이름이 바뀌면 같이 고친다).
- DRY_RUN 데몬은 퍼블리셔를 만들지 않으므로 잠금에 걸리지 않고, 다른 것도 막지 않는다.

## 6. 실물 첫 시험 순서
1. **DRY_RUN**: `docker exec -e DRY_RUN=1 ... arm_daemon.sh start` → `status` 로 `src`·`q`(실제 관절값)·`rmw`·`domain` 확인 →
   `run` 으로 묶음 문법·한계 거부만 확인 (궤적은 안 나감) → `stop`(데몬 끄기).
2. **물건 없이**: 팔 주변을 비우고 리더 USB 를 뽑고 비상 정지(12V)를 손에 둔다. `arm_daemon.sh start` → 작은 동작 하나
   (`A 3.0 [0,-0.6,0.3,0.3,0]`) → 응답의 오차·시간을 보고 허용 오차를 정한다 → 일부러 작은 허용 오차(`--tol 0.02,...`)로
   시간 초과가 나면 멈추는지, 긴 동작 중 `stop` 이 멈추는지 확인.
3. **물건**: 컵으로 `G 0.60 0 | ... | G 0.30 1.5 0.60 | C 0.35` → 응답 `G ... 멈춤 (막힘/쥠)` 과 `C` 값이 11-03 기록(0.41~0.42)과 비슷한지.
   이어서 `G -0.14 1.0 | C 0.35 | A 3.0 <들기>` 뒤 `ros2 topic echo --once /arm_controller/controller_state --field reference.positions` 의
   마지막 값(gripper_joint_1 명령)이 -0.14 인지, 들기 시작에 컵이 미끄러지지 않는지 본다 (4-1, follower_ai 의 controller_state 에 gripper 가 있어야 보임).
4. 끝나면 `arm_daemon.sh stop`. 시연 전에 `status` 가 "안 켜져 있음" 인지 본다.

## 7. 가짜 시험 결과 (데스크탑, 2026-11-16, ROS 2 Jazzy, `ROS_DOMAIN_ID=77`)
`source /opt/ros/jazzy/setup.bash && python3 table_setting_ws/src/ts_webots_sim/scripts/check_arm_daemon.py` (약 2분 30초, **18/18 PASS**).
가짜 팔 = 받은 궤적을 직선 보간 + 1차 지연(0.08 s)으로 따라가고, 손목은 목표보다 0.12 덜 가고, `/joint_states` 5번째마다 전부 0 메시지,
그리퍼는 0.42 에서 물건에 막힘. JTC 처럼 새 궤적은 실제 값에서 시작하고, 궤적에 없는 관절은 받은 순간의 명령값으로 채운다 (4-1). 같은 묶음 (팔 3단계: 2.0 + 1.5 + 1.5 s, 그리퍼 열기·천천히 닫기, 쥠 확인 = 궤적 합 ×1.5 = 10.0 s):

| 방식 | 걸린 시간 (2회 평균) |
|---|---|
| 예전: `arm_seq.py` (real, ×1.5, 고정 sleep) | 11.76 s |
| 예전: + 확인 `ros2 topic echo --once /joint_states` | + 1.98 s = **13.74 s** |
| 데몬 `arm_cli.py run` (×1.5, 도착 판정, 결과 포함) | **10.14 s** |
| 데몬 `arm_cli.py run --scale 1.0` | **7.77 s** |

| 왕복 (중앙값 / 최대) | |
|---|---|
| `status` 소켓 직접 | 4.4 / 5.8 ms |
| `python3 arm_cli.py status` (프로세스 시작 포함) | 25 / 29 ms |
| `run "M ping"` 소켓 직접 / `arm_cli.py` | 4.1 / 27 ms |
| `stop` (동작 중) | 1 ms, 그 뒤 1.5 s 동안 변화 0.0003 rad |
실물에서는 여기에 `tailscale ssh` 한 번의 시간이 더해진다 (예전 방식은 동작 + 확인으로 두 번).

나머지: 손목 0.12 덜 감 → 허용 0.18 로 도착 (오차 0.12~0.14) / 허용 0.05 → 3.76 s 에 시간 초과 실패, 유지 궤적만 보내고 다음 단계 안 보냄 /
controller_state 없이 joint_states 만 + 0 메시지 107개 섞여도 정상 (세우기 [0,0,0,0,0] 에서 손목 실제 오차 0.141 로 읽음 = 0 메시지 안 씀) /
다른 퍼블리셔·`/ts/fold_arm` 서비스 → 거부, 사라지면 다시 됨 / 클라이언트를 죽이면 멈춤 / disable·enable /
DRY_RUN 은 가짜 팔이 받은 궤적 0 / 한계 밖 자세가 섞인 묶음은 첫 단계도 안 보냄 / 그리퍼 action 방식도 동작, 막힘 뒤 goal 취소 없음 /
**11** `G -0.14 1.0` 이 0.64 s 에 막힘으로 끝난 뒤 들기 `A` → 들기 시작 0.35 s 뒤부터 끝까지 그리퍼 명령 -0.140 (실제 0.420), `stop` 유지 궤적도 -0.140
(고치기 전 데몬: 끝 명령 0.159 로 FAIL).

**2026-11-17 다시 (ROS 입구·경보 추가 뒤, `ROS_DOMAIN_ID=87 python3 .../check_arm_daemon.py`, 약 4분 30초, **33/33 PASS**)**:
위 시험 전부 + **12** ROS 입구 (`/ts/arm/run` 성공 1.96 s·결과 형식 같음 / 접은 자세가 아니면 경고, 접은 자세면 경고 없음 / status 1 Hz /
실행 중 새 run → `busy` 거부 / `/ts/arm/stop` → code 4, 그 뒤 변화 0.0003 / `timeout_s 2.0` → 2.07 s 에 멈춤 / 예상 30 s 초과·깨진 JSON 거부 /
`ros2 topic pub` 다른 프로세스로 보낸 run 도 동작) + **13** 경보 (`/dynamic_joint_states` 흉내: 값 없으면 unknown·안 막음 / raw 65497 → -39 /
온도 50 °C → 거부 / 44 °C 는 아직 경보, 41 °C 에 풀림 / 실행 중 46 °C → stop / Hardware Error 0x20 → 거부, 0 이면 풀림 / 값이 끊기면 unknown).
rosbridge 자체는 데스크탑에 설치돼 있지 않아 (`ros-jazzy-rosbridge-server` 없음, sudo 없음) rosbridge 경유 시험은 못 했다 — rosbridge 는
같은 `std_msgs/String` 을 발행하므로 `ros2 topic pub` 시험(12h)으로 대신했다. 실물 rosbridge 경유는 **확인 필요**.

## 8. 실물 첫 시험 (2026-11-16 12:20~12:40, LIMO + OMX-F, 팀장 입회)
- 준비: `omx_soft_start.py` 팔로워 모터 6개 오류 0, 한계 안 (리더 보드는 안 꽂음 → 스크립트 뒤쪽 리더 비교에서 멈춤, 팔로워만 쓸 때는 무시해도 됨. 컨테이너에서 `source /root/ros2_ws/install/setup.bash` 해야 `dynamixel_sdk` 가 보임).
  `rmw_zenohd` + `omx_f_follower_ai.launch.py` 를 `docker exec -d` 로 켬 → 드라이버는 **Fast DDS, 도메인 0** 으로 떴고 (`.bashrc` 를 안 읽어서), 데몬이 그 값을 복사해 `src: controller_state`, `arm_subscribers: 1`, 상태 나이 0.008 s.
- 동작 (scale 1.5, 기본 허용 오차):

| 묶음 | 결과 |
|---|---|
| `G 0.55 1.0 \| A 3.0 [접시 위]` | OK 5.89 s (궤적 4.50 + 그리퍼 1.0). 팔 도착 4.71 s, 최대 오차 joint3 0.033 |
| `A 2.0 [다가가기] \| A 1.5 [집기] \| G -0.14 1.0 \| C 0.02 \| A 2.0 [들기]` | 팔 두 단계 3.00 s / 2.25 s 에 도착 (궤적과 같음), 최대 오차 joint4 0.057~0.060. 그리퍼 -0.055 까지 닫힘 = 빈손 → `C` 실패로 들기 전에 멈춤 (2회 같음) |
| `G 0.55 1.0 \| A 2.0 [접시 위]` | OK 4.47~4.50 s |

- 자세는 11/13 접시 시범 21개 중 집는 순간 자세가 중앙값에 가장 가까운 51번 시범 (`[-0.916, 0.638, 0.044, 0.586, -0.976]`, 다가가기는 그 1 s 전). 카메라는 쓰지 않은 **고정 자세 재생**이다.
- 빈손 원인: 손목 카메라로 보니 그리퍼가 식탁 가장자리 근처 빈 곳에서 닫혔고 접시 테두리는 몇 cm 더 바깥에 있었다 = LIMO·접시 위치가 시범과 다름. 데몬 문제가 아니다 (도착 판정·쥠 확인·멈춤은 설계대로 동작).
- 실물 오차가 기본 허용 오차 [0.06, 0.06, 0.06, 0.18, 0.08] 안이었다 (joint4 최대 0.06). joint1·2·3 은 0.03 근처라 지금 값으로 충분하고, joint4 는 0.10 정도로 줄여도 될 수 있다 — 자세를 더 모은 뒤 정한다.
- 명령 사이 텀: 묶음 하나 = ssh 1번. 클라이언트 왕복(데몬 응답)은 묶음 시간과 거의 같음 (예: 전체 5.89 s, 왕복 5.93 s).

## 9. ROS MCP 로 쓰기 (2026-11-17)
**결론**: Claude Code 의 ROS MCP(robotmcp/ros-mcp-server)는 rosbridge(웹소켓으로 ROS 토픽을 주고받게 해 주는 다리)를 거쳐
**데몬의 ROS 입구 토픽만** 쓴다. 팔 명령 토픽(`/leader/joint_trajectory`)은 rosbridge 에 열지 않는다. 그래서 MCP 로 보낸 동작도
소켓 `run` 과 **같은 경로**(잠금·관절 한계·그리퍼 최대·도착 판정·`C` 쥠 확인·그리퍼 목표 기억·경보)를 지난다.
ROS 입구는 std_msgs 만 쓴다 — 팔 컨테이너(Jazzy)에는 `ts_interfaces` 가 빌드돼 있지 않기 때문이다.

### 9-1. 토픽
| 토픽 | 방향 | 타입 | 내용 |
|---|---|---|---|
| `/ts/arm/run` | MCP → 데몬 | `std_msgs/String` | JSON 문자열 `{"id", "seq", "timeout_s"(선택), "scale"(선택), "tol"(선택)}` |
| `/ts/arm/stop` | MCP → 데몬 | `std_msgs/Empty` | 지금 run 을 멈추고 지금 자세 유지 (소켓 `stop` 과 같음) |
| `/ts/arm/result` | 데몬 → MCP | `std_msgs/String` | JSON: 소켓 응답 + `id`, `why`, `timeout_s`, `est_s`, `warnings` |
| `/ts/arm/status` | 데몬 → MCP | `std_msgs/String` | JSON, 1초에 한 번: 소켓 `status` 응답 (`busy`, `lock_reasons`, `grip_goal`, `alarm`, `ros_run_id` ...) |

- `seq` 는 3절의 묶음 문법 그대로다 (`A T [q];[q] | G g ramp from | C min | W s | M name`).
- 실행 중에 새 run 이 오면 **거부**한다: `code 2`, `why` = `busy: 다른 run 이 실행 중 (ROS run id=...)`. 줄 세우지 않는다.
- 결과 `code` 는 소켓과 같다: 0 성공 / 2 거부 / 3 단계 실패 / 4 멈춤. `why` 는 실패·거부 이유 (성공이면 빈 글).
- **rosbridge 끊김 대비 시간 제한**: 소켓과 달리 rosbridge 클라이언트(MCP)가 끊겨도 데몬은 알 수 없다. 그래서 ROS 입구 run 은
  `timeout_s` 가 지나면 `stop` 과 같게 멈춘다 (`code 4`, `why` = `멈춤 (ROS 입구 시간 제한 ... 넘음)`).
  - 기본값 = 단계별 시간 제한의 합(A: 궤적 시간 + 여유, G: 이동 시간 + 여유, W) + 1 s, 최대 `ros_timeout_max_s` (30 s).
  - 예상 시간(궤적·그리퍼·W 합)이 30 s 를 넘는 묶음은 **거부**한다 → 묶음을 나눠 보낸다.
  - `timeout_s` 를 주면 그 값(30 s 넘으면 30 s 로 줄이고 경고). 예상 시간보다 짧으면 경고를 적고 그 시각에 멈춘다.
- **접은 자세 경고**: run 이 끝났을 때 실제 자세가 접은 자세 `fold_q` [0, -1.68, 1.67, 1.20, 0] (± `fold_tol`) 가 아니면
  `warnings` 에 경고를 적는다. **강제하지는 않는다** — 다음 묶음이 바로 이어질 수 있어서다. 그래도 사람을 기다리는 동안 팔을 뻗어 두지 않는다
  (어깨 ID12 과부하, 11/16 기록).
- 끄기: `ARMD_ROS_ENTRY=0` (또는 yaml `ros_entry: false`). 데몬을 두 개 켜면 둘 다 `/ts/arm/run` 을 받으므로 **하나만** 켠다.

### 9-2. JSON 예
```json
// /ts/arm/run 의 data (String 안에 JSON 글자로)
{"id": "plate-1", "seq": "G 0.55 1.0 | A 3.0 [-0.916,0.4,0.044,0.586,-0.976] | A 3.0 [0.0,-1.68,1.67,1.20,0.0]", "timeout_s": 15}
```
```json
// /ts/arm/result
{"id": "plate-1", "ok": true, "code": 0, "why": "", "timeout_s": 15.0, "est_s": 10.4, "warnings": [],
 "steps": [{"i": 1, "op": "G", "ok": true, "reason": "도착", ...}, {"i": 2, "op": "A", "ok": true, "arrived": true, "err": {...}}, ...],
 "total_s": 10.6, "q": [0.0012, -1.672, 1.664, 1.08, 0.0003], "g": 0.548, "src": "controller_state"}
```
MCP 에서 부르는 순서: `subscribe` `/ts/arm/result` 를 먼저 열고 → `publish_once` `/ts/arm/run` (`{"data": "<위 JSON 을 글자로>"}`) →
같은 `id` 의 결과를 기다린다. 멈추기: `publish_once` `/ts/arm/stop` `{}`.
가짜 팔에서 같은 일을 하는 명령 (rosbridge 없이, rosbridge 가 내보내는 것과 같은 String):
```bash
ros2 topic pub --once -w 1 /ts/arm/run std_msgs/msg/String '{data: "{\"id\": \"t1\", \"seq\": \"A 2.0 [0,-1.68,1.67,1.2,0]\"}"}'
ros2 topic echo /ts/arm/result
```

### 9-3. 팔용 rosbridge (LIMO 의 `physical_ai_server` 컨테이너, 포트 9092)
`physical_ai_server` 컨테이너는 Jazzy, host 네트워크이고 rosbridge 가 설치돼 있다. **허용 목록(glob)** 으로 데몬 입구와 관절 상태만 연다.
LIMO 호스트 셸에서:
```bash
docker exec -d physical_ai_server bash -c "source /opt/ros/jazzy/setup.bash && \
  ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:=9092 \
  topics_glob:=\"['/ts/arm/*', '/joint_states', '/dynamic_joint_states']\" \
  services_glob:=\"['/rosapi/*']\""
```
- `topics_glob` 에 `/leader/joint_trajectory`, `/arm_controller/*` 를 **넣지 않는다**. 넣으면 MCP 가 데몬을 건너뛰고 팔을 직접 움직일 수 있다.
  (만약 rosbridge 가 그 토픽에 퍼블리셔를 만들면 데몬 잠금 1번 "팔 토픽에 다른 퍼블리셔" 에 걸려 데몬 run 이 거부된다.)
- `services_glob` 은 ROS MCP 가 토픽 목록 등을 묻는 `rosapi` 서비스만 연다. 비워 두면 버전에 따라 **모든 서비스가 열릴 수 있다**
  (rosbridge `ros2` 브랜치 소스: 빈 글 `""` = 거르지 않음, `"[]"` = 모두 막음 —
  [rosbridge_websocket.py `parse_glob_string`](https://github.com/RobotWebTools/rosbridge_suite/blob/ros2/rosbridge_server/scripts/rosbridge_websocket.py)).
  컨테이너에 설치된 rosbridge 버전에서 같은지는 **확인 필요** (`ros2 pkg xml rosbridge_server | grep version`).
- rosbridge 는 데몬·팔 드라이버와 **같은 RMW·`ROS_DOMAIN_ID`** 여야 `/ts/arm/*` 가 보인다 (2절 "RMW·도메인 확인"; 11/16 실물은 Fast DDS·도메인 0).
  위 `bash -c` 는 `.bashrc` 를 안 읽으므로, 드라이버와 다르면 `-e RMW_IMPLEMENTATION=... -e ROS_DOMAIN_ID=...` 를 붙인다.
- 9092 포트는 Tailscale 로 데스크탑에서 닿는다. 데몬 소켓(47800)과 달리 밖에서 열리므로 **시연 때는 rosbridge 도 끈다**
  (`docker exec physical_ai_server pkill -f rosbridge_websocket` — 이 컨테이너의 다른 rosbridge 를 쓰고 있지 않은지 먼저 확인).
- 데스크탑 Claude Code 의 ROS MCP 를 `ws://100.74.196.60:9092` 로 연결한다 (`connect_to_robot`).

### 9-4. 온도/오류 경보 (팀장 결정 11/17)
**규칙**: 시도마다 멈춰서 온도를 읽지 않는다. 데몬이 `/dynamic_joint_states` 를 계속 보고 있다가 **넘을 때만** 멈추고 알린다.
- 모터 온도(`Present Temperature`)가 **45 °C 이상** (`temp_warn_c`) 이거나 `Hardware Error Status` 가 0 이 아니면 (과부하 0x20, 과열 0x04 등, `stop_on_hw_error`) **경보**:
  - 실행 중인 run 은 즉시 `stop` (결과 `code 4`, `why` 에 `경보: 온도 경보 dxl12 46 C ...`).
  - 새 run 은 이유와 함께 거부 (`code 2`).
  - `status` / `/ts/arm/status` 의 `alarm` 에 `state` (ok / alarm / unknown), `reasons`, 모터별 `temp_c`, `hw_error`, 참고값 `other` (Present Load·PWM·Current).
- 온도 경보는 모든 모터가 **42 °C 이하** (`temp_warn_c - temp_clear_margin_c`) 로 식어야 풀린다 (45 근처에서 켜졌다 꺼졌다 하지 않게). 오류 경보는 오류 비트가 0 이 되면 풀린다
  (모터 재부팅이 필요 — limo_omx_teleop.md `omx_soft_start.py`).
- 값은 raw unsigned 16-bit 로 올 수 있어 부호 처리한다 (65497 → -39; Present Load·PWM 이 음수일 때).
- **값이 아예 안 오면** `alarm.state = unknown` 이고 run 을 막지 않는다 (경보 기능만 "모름"). 값이 오다가 끊기면, 이미 켜진 경보는 새 값이 올 때까지 유지한다.
- **지금 실물에서 값이 오는지**: ROBOTIS 기본 `omx_f.ros2_control.xacro` (jazzy, 데스크탑 `~/omx_ws` 확인) 의 gpio `dxl11`~`dxl16` 에는
  `Present Position`, `Present Velocity` 만 있다. `Present Temperature`(주소 146)·`Hardware Error Status`(70) 는 모델 파일(`xl430_w250.model`, `xl330_m288*.model`)에는
  있지만 xacro 에 state_interface 로 넣어야 `/dynamic_joint_states` 에 나온다. LIMO 컨테이너 xacro 에는 `Present Load`/`PWM`, `Present Current`/`PWM` 을
  더했다고 하나 온도·오류는 없을 수 있다 → **확인 필요**:
  ```bash
  docker exec open_manipulator bash -c 'source /opt/ros/jazzy/setup.bash && ros2 topic echo --once /dynamic_joint_states' | grep -E "dxl|Temperature|Error"
  ```
  없으면 컨테이너 xacro 의 각 `<gpio name="dxl1N">` 에 `<state_interface name="Present Temperature"/>`, `<state_interface name="Hardware Error Status"/>` 를 더하고
  드라이버를 다시 켠다 (xacro 줄 끝 주석 금지, limo_omx_teleop.md). joint_state_broadcaster 는 follower_ai 설정에서 joints 를 지정하지 않아 모든 state_interface
  (gpio 포함)를 `/dynamic_joint_states` 에 낸다 (`hardware_controller_manager.yaml`). xacro 를 고치기 전까지 경보는 "모름" 이다.
  - 참고: `Hardware Error Status` 를 state_interface 로 넣으면 드라이버(`dynamixel_hardware_interface` `CheckError`)도 그 값을 읽어 오류 로그를 낸다.
- 다른 이름으로 오면 설정만 바꾼다: `alarm_topic`, `temp_interfaces`, `hw_error_interfaces` (`ARMD_TEMP_INTERFACES="Present Temperature,..."` — 이름에 빈칸이 있어 쉼표로만 나눈다).
- 경보 기능 끄기: `ARMD_ALARM_TOPIC=` (빈 값).

## 알려진 한계
- 잠금은 **데몬과 같은 RMW·도메인에서 보이는 것**과 **같은 컨테이너 안 프로세스**만 안다. LIMO 호스트(Humble)·데스크탑에서 다른 RMW 로 도는 BT 는
  못 볼 수 있다 → 시연 전에 끄는 규칙이 우선.
- 실물에 `/arm_controller/controller_state` 가 실제로 나오는지, follower_ai 의 controller_state 에 `gripper_joint_1` 이 들어 있는지 **확인 필요**
  (없으면 `/joint_states` 로 자동 전환, `status` 의 `src` 로 보임).
- 막힘(물체에 걸림) 감지는 "시간 초과" 뿐이다. 동작 중 실시간 추종 오차로 미리 멈추는 기능(`ts_rl/real/scripts/safe_arm.py` 방식)은 없다 —
  궤적은 끝까지 나가고, 시간 초과 때 지금 자세 유지로 멈춘다.
- `stop` 은 0.3 s 안에 실제 자세로 가는 궤적이라 빠르게 움직이던 팔은 갑자기 선다.
- 그리퍼 "멈춤" 판정은 0.2 s 동안 0.005 rad 미만 변화 — 실물 엔코더 잡음·느린 RAMP 에서 값이 맞는지 확인 필요 (`grip_stall_eps`).
- 데몬은 컨테이너 재시작 때 자동으로 켜지지 않는다 (의도).
- ROS 입구는 누가 보냈는지 모른다. rosbridge 포트(9092)에 닿는 누구나 `/ts/arm/run` 을 보낼 수 있으므로 rosbridge 는 쓸 때만 켜고 시연 때는 끈다.
  안전 검사(잠금·한계·경보·시간 제한)는 데몬 안에서 하지만, "팔을 움직여도 되는 상황인지"(사람·물건 위치)는 데몬이 모른다.
- ROS 입구 시간 제한은 rosbridge 가 끊겨도 **그 run 하나**만 멈춘다. 끊긴 뒤 이미 받은 run 이 끝까지 가는 동안(최대 30 s)은 막지 못한다.
- 온도/오류 경보는 `/dynamic_joint_states` 에 온도·오류 인터페이스가 있어야 동작한다. ROBOTIS 기본 xacro 에는 없어서 컨테이너 xacro 를 고치기 전까지는 "모름" (9-4).
