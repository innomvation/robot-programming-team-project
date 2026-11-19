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
| `scripts/arm_traj.py`, `config/grasp_seqs/*.json`, `scripts/gen_grasp_seqs.py` | traj 명령 검사·계획, 미리 만든 잡기 시퀀스와 생성기 (9-5, 9-6) |
| `scripts/arm_recorder.py`, `scripts/rec_to_lerobot.py` | traj 녹화와 LeRobot v2.1 변환 (9-9) |
| `scripts/rb9092.sh`, `scripts/deploy_arm_daemon.sh` | 팔용 rosbridge 9092, 한 번에 배포 (9-3, 9-8) |

## 1. 컨테이너에 넣기 (LIMO 호스트에서)
```bash
# 데스크탑 저장소 루트 → LIMO ~/ts_sim (sim_code_on_real_limo.md 1-3 과 같음)
tar -C table_setting_ws/src/ts_webots_sim -czf - scripts config | tailscale ssh wego@100.74.196.60 'mkdir -p ~/ts_sim && tar -C ~/ts_sim -xzf -'
# LIMO 에서 컨테이너로 (컨테이너를 새로 만들면 다시)
docker cp ~/ts_sim open_manipulator:/root/ts_sim
```
- 데몬이 쓰는 것: `scripts/{arm_daemon.py, arm_cli.py, arm_daemon.sh, robot_io.py, omx_ik.py, env_config.py, arm_traj.py, arm_recorder.py}`, `config/{arm_daemon.yaml, robot_io.yaml, environment.yaml, grasp_seqs/}`.
  한 번에 올리고 켜기는 `scripts/deploy_arm_daemon.sh` (9-8).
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

**2026-11-18 다시 (traj 추가 뒤, `ROS_DOMAIN_ID=95 python3 .../check_arm_daemon.py`, 약 10분, **44/44 PASS**; traj 만: `CHECK_ONLY=14`, 11개)**:
위 33개 + **14** traj: 시퀀스 파일 8개 × 변형 6 (속도 1.0·0.3, 안 되놓기, until lift, dx/dz) 48 계획 모두 검사 통과 / 실행 전 거부 8가지 (joint2 -1.70 한계,
그리퍼 0.9, 점프 1.4, 속도 2.5 rad/s, 몸통, 바닥, speed_scale 1.5, hold_s 11) 보낸 궤적 0 / cup_2 until lift 14.2 s (예상 13.3) → 닫은 뒤 holding_object true (0.42), 접기 /
plate_1 전체 (보여주기·되놓기) 31.9 s → 판정 null + 값 기록 / 빈손 → false (-0.14) / 실행 중 stop → code 4, 거꾸로 접기 / stop 두 번 → 그 자리 /
경보 중 거부, 실행 중 47 °C → 멈춤 후 접기 / hold_s 2 → 자동 접기 / ROS `/ts/arm/traj` → result·status.last_result 같은 id, timeout_s 4 → 멈추고 접기 /
녹화 (가짜 MJPEG 서버) 12.1 s 360 프레임, action = controller reference → `rec_to_lerobot.py` 로 v2.1 변환 OK.
가짜 팔이라 FK 의 바닥·몸통 검사가 실물 물체(식기함·식탁)와 부딪힘을 막는지는 시험하지 못했다 (식기함·식탁은 검사에 없음).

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
| `/ts/arm/traj` | MCP → 데몬 | `std_msgs/String` | JSON 관절값 목록 따라가기 / 미리 만든 시퀀스 (9-5, 11/18). 결과는 `/ts/arm/result` |
| `/ts/arm/stop` | MCP → 데몬 | `std_msgs/Empty` | 지금 run 을 멈추고 지금 자세 유지 (소켓 `stop` 과 같음) |
| `/ts/arm/result` | 데몬 → MCP | `std_msgs/String` | JSON: 소켓 응답 + `id`, `why`, `timeout_s`, `est_s`, `warnings` |
| `/ts/arm/status` | 데몬 → MCP | `std_msgs/String` | JSON, 1초에 5번 (`ros_status_hz`): 소켓 `status` 응답 (`busy`, `lock_reasons`, `grip_goal`, `alarm`, `ros_run_id` ...) |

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
시작 스크립트는 저장소 `scripts/rb9092.sh` (데스크탑에 예전 사본이 없어 새로 만듦, 11/18). `deploy_arm_daemon.sh` 가 LIMO `~/ts_sense/rb9092.sh` 와
컨테이너 `/root/rb9092.sh` 로 복사한다. LIMO 호스트 셸에서:
```bash
docker exec -e RB_RMW=rmw_fastrtps_cpp -e RB_DOMAIN=0 physical_ai_server bash /root/rb9092.sh start   # status / log / stop
```
- 허용 토픽: `['/ts/arm/*', '/joint_states', '/dynamic_joint_states', '/arm_controller/controller_state']`. `/ts/arm/*` 에 새 입구 `/ts/arm/traj` 가 들어 있어
  목록을 바꿀 필요는 없었다. `/leader/*`(팔 명령 토픽)와 `/arm_controller/joint_trajectory` 는 **넣지 않는다**. 넣으면 MCP 가 데몬을 건너뛰고 팔을 직접 움직일 수 있다
  (만약 rosbridge 가 그 토픽에 퍼블리셔를 만들면 데몬 잠금 1번 "팔 토픽에 다른 퍼블리셔" 에 걸려 데몬 run 이 거부된다).
  **주의: rosbridge 는 막힌 토픽에 publish 해도 MCP 에 "success" 를 돌려준다** (11/17 확인). 그래서 보낸 명령이 실제로 갔는지는 반드시 `/ts/arm/result`
  (또는 `/ts/arm/status` 의 `last_result.id`) 로 본다.
- `services_glob` 은 ROS MCP 가 토픽 목록 등을 묻는 `rosapi` 서비스만 연다. 비워 두면 버전에 따라 **모든 서비스가 열릴 수 있다**
  (rosbridge `ros2` 브랜치 소스: 빈 글 `""` = 거르지 않음, `"[]"` = 모두 막음 —
  [rosbridge_websocket.py `parse_glob_string`](https://github.com/RobotWebTools/rosbridge_suite/blob/ros2/rosbridge_server/scripts/rosbridge_websocket.py)).
  `params_glob` 은 `[]` (모두 막음). 컨테이너에 설치된 rosbridge 버전에서 같은지는 **확인 필요** (`ros2 pkg xml rosbridge_server | grep version`).
- `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` 를 스크립트가 넣는다 (컨테이너끼리 Fast DDS 공유 메모리로 붙으면 메시지가 안 오는 문제, 11/17).
- rosbridge 는 데몬·팔 드라이버와 **같은 RMW·`ROS_DOMAIN_ID`** 여야 `/ts/arm/*` 가 보인다 (2절; 11/16 실물은 Fast DDS·도메인 0). `deploy_arm_daemon.sh` 는
  드라이버 프로세스 환경에서 값을 읽어 `RB_RMW`·`RB_DOMAIN` 으로 넘긴다.
- 끄기는 PID 파일의 프로세스 그룹만 (이름으로 죽이지 않음 — 이 컨테이너의 다른 rosbridge 를 건드리지 않게). 9092 포트는 Tailscale 로 데스크탑에서 닿으므로
  **시연 때는 rosbridge 도 끈다** (`rb9092.sh stop` 또는 `deploy_arm_daemon.sh stop`).
- 데스크탑 Claude Code 의 ROS MCP 를 `ws://100.74.196.60:9092` 로 연결한다 (`connect_to_robot ip=100.74.196.60 port=9092`).
- `/ts/arm/result` 는 마지막 1개를 남겨 두는(transient local) 발행이다 — publish 뒤에 subscribe 해도 받게. rosbridge 가 그 QoS 로 구독하는지는 **확인 필요**라서
  못 받으면 `/ts/arm/status` 의 `last_result` (`id`, `ok`, `code`, `why`, `holding_object`, `grip_pos`, `fold`) 를 본다.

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

### 9-5. traj: 관절값 목록 따라가기 (2026-11-18)
**결론**: `/ts/arm/traj` (std_msgs/String JSON, 소켓은 `{"cmd": "traj", ...}`, `arm_cli.py traj '<JSON>'`) 로 웨이포인트 목록을 보내면,
데몬이 **전부 검사한 뒤에만** 움직이고 **끝은 항상 접는다**. 결과는 `run` 과 같은 `/ts/arm/result` (같은 `id`). 기존 `run` 의 `seq` 문법과 섞지 않으려고
`/ts/arm/run` 의 id 로 나누지 않고 토픽을 따로 열었다 (rosbridge 허용 목록 `/ts/arm/*` 에 이미 들어 있음). 검사·계획 코드는 `scripts/arm_traj.py` (ROS 없음).

요청 형식:
```json
{"id": "t1",
 "waypoints": [{"q": [0.0, -1.2, 1.4, 1.2, 0.0], "t": 2.0},
               {"q": [2.05, 0.66, -0.58, 1.26, 0.19], "g": 0.55, "tag": "pre"},
               {"q": [2.06, 0.72, -0.49, 1.11, 0.19], "t": 1.0, "g": -0.14, "grip_t": 1.0, "tag": "grasp"},
               {"q": [2.06, 0.67, -0.78, 1.45, 0.19], "t": 1.0, "check": true}],
 "speed_scale": 0.3, "timeout_s": 60, "end": "fold", "hold_s": 0, "object": "cup", "record": false}
```
- 웨이포인트 = 팔을 `q` (joint1..5, rad) 로 `t` 초(`/ speed_scale`, 없으면 속도 한계 × 0.6 으로 계산) → 도착하면 `g` 가 있으면 그리퍼를 `g` 로
  (`grip_t` 초, 없으면 그리퍼 속도 한계로) → `check: true` 면 잡음 판정 → `wait` 초 기다림. 그리퍼·check·wait 이 없는 연속 웨이포인트는 **궤적 하나**로 보내
  중간에 서지 않는다 (도착 판정은 묶음 끝에서만).
- 닫는 `g` (지금 그리퍼 목표보다 0.02 이상 작음) 뒤에는 0.3 s 뒤 그리퍼 위치로 잡음 판정을 한다 → `judgements` 목록과 마지막 판정 `holding_object` (true/false/null), `grip_pos`.
- `end`: `"fold"` (기본) = 마지막 웨이포인트 → 접은 자세 `fold_q`. `"hold"` = `hold_s` (최대 10 s) 기다린 뒤 자동으로 접기 (리드 규칙: 팔을 뻗은 채로 기다리지 않는다).
- 미리 만든 시퀀스: `{"id", "preset": "cup_2", "dx": 0.0, "dz": -0.01, "speed_scale": 0.3, "put_back": true, "until": "lift"}` (9-6).
- `speed_scale`: 1.0 기본, 0.1~**1.0** (상한 근거: 아래 속도 한계가 사람 시범 속도 수준이고, 그보다 빠른 실물 동작은 시험한 적 없음). 웨이포인트의 `t` 와 그리퍼 시간을 나눈다 (`wait`·`hold_s` 는 안 나눔).
- 시간 제한: 기본 = 예상 × 1.3 + 단계마다 1.5 s, 상한 `traj_timeout_max_s` **120 s** (run 의 30 s 와 다름 — traj 는 시간 제한이 지나면 그 자리 유지가 아니라
  **스스로 접기** 때문. 미리 만든 시퀀스 전체를 speed_scale 0.3 으로 하면 88~114 s 다. 30 s 로 줄이려면 `until`·`put_back: false` 로 나눈다 → 리드 확인 필요).

**검사** (하나라도 어기면 아무것도 안 보내고 `code 2`, `why` 에 이유):
| 검사 | 값 | 출처·근거 |
|---|---|---|
| 관절 한계 | joint1 ±2.6047, joint2 -1.6843~1.6582, joint3 -1.5708~1.6751, joint4 -1.8224~1.5217, joint5 -3.1416~3.1401 | `omx_ik.LIMITS` = 실물 `omx_f.ros2_control.xacro` Min/Max Position Limit (11-02 수정: ID11 353~3743, ID12 min 950, ID14 860~3040), limo_omx_teleop.md |
| 그리퍼 | -0.15 ~ 0.70 | 최대 = robot_io `gripper_open_max`; 최소 = 리더 그리퍼 offset -0.15 (텔레오퍼레이션에서 팔로워가 받는 가장 닫힌 명령), 시범 action 최소 -0.142 |
| 관절 속도 | [1.5, 1.2, 1.5, 1.5, 1.5] rad/s | 실물 설정에는 쓸 만한 한계가 없다 (URDF velocity 4.8 = 모든 관절 같은 자리 표시 값, xacro Drive Mode 4 = 시간 기반 프로파일이라 Profile Velocity 50 은 '50 ms 안에'). 그래서 실물 시범 182개(컵 51·접시 58·수저 99, follower state)의 속도 99 백분위수 [1.72, 1.63, 1.72, 1.45, 1.17] 이하로, 어깨(ID12 과부하 기록)는 더 낮게 |
| 관절 가속 | [6, 5, 6, 6, 4] rad/s² | 같은 시범의 가속 99 백분위수 [6.4, 8.8, 7.7, 6.4, 4.1] 이하. 속도·가속 모두 **보간된 실제 궤적(min-jerk, 아래)** 을 0.01 s 마다 뽑아 검사. t 를 안 준 구간은 넘으면 10 % 씩 늘려 맞추고, t 를 준 구간은 거부 |
| 한 번의 점프 | 관절마다 1.3 rad / 구간 (지금 자세 → 첫 웨이포인트 포함) | 오타·엉뚱한 값 방지. 큰 이동은 중간 웨이포인트를 넣는다 |
| 바닥 | 팔 점 z ≥ 바닥 + 3 cm (링크는 반지름 뺀 겉면) | 바닥 = 기준점 아래 0.145 (environment.yaml) |
| 팔 모양 | 링크 캡슐 (위팔 반지름 2.2 cm, 아래팔·손목 2.0 cm, 2 cm 간격 점) + 그리퍼 몸통·손가락(최대 벌림) 상자 모서리 + 손끝 + 손목 카메라 브래킷 17점 | `scripts/arm_geom.py` (link5 프레임까지 회전 행렬 FK) · `scripts/limo_body.py`. 브래킷 연장 = environment.yaml `robot.camera_bracket_extension` 0.05 (실측 확인 필요) |
| LIMO 몸통 보호 상자 | 몸통(윗면 = 흰 판 z -0.004) · 뒤 턱 · 앞 머리(카메라·라이다 덮개, 윗면 0.042) · 바퀴 2 · 라이다 · 본체 카메라 · 팔 받침, 여유 1.5 cm | AgileX 공식 limo_ros2 `limo_four_diff.xacro` 와 `limo_base.stl` 범위 (커밋 dcc5a86, 상자마다 `limo_body.py` 주석). **실측 아님** (공식은 LIMO 기본형, 우리는 LIMO PRO). 메시의 세운 판은 팔 받침 자리와 겹치고 실물 '접은 채 돌기' 경로에 있어 뺐다 (확인 필요). 아이디어 참고: boss123516/limo-omx-webots |
| 경로 | 웨이포인트뿐 아니라 사이 보간 경로도 관절 변화 0.05 rad 마다 (최소 8점) 팔 전체 검사 | 끝 접기 구간도 같은 검사 (통과 못 하면 접는 웨이포인트를 직접 넣으라고 거부) |
| 경보·잠금·상태 | run 과 같음 (온도 45 °C·하드웨어 오류 비트면 거부) | 9-4, 5절 |
| `hold_s` ≤ 10, `wait` ≤ 10, 웨이포인트 ≤ 60, `dx`·`dz` ≤ ±5 cm | | |

**매끄러운 궤적 (min-jerk, 11/18)**: 예전에는 웨이포인트 위치만 보냈다. JTC 는 위치만 있으면 **선형 보간**이라 웨이포인트에서 속도가 꺾인다
([문서](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html): "Linear: Used, if only position is specified …
Discouraged because it yields trajectories with discontinuous velocities at the waypoints"). 미리 만든 시퀀스 8개에서 그 꺾임은 최대 1.01 rad/s 였다 (시험 14m).
그래서 팔 묶음(그리퍼·wait 없이 이어지는 웨이포인트)마다 시작·끝 속도·가속 0, 중간 웨이포인트 속도 = 앞뒤 기울기의 조화평균(부호가 다르면 0),
가속 0 으로 정하고 구간마다 5차 다항식(경계가 0 이면 min-jerk)을 쓴다. 웨이포인트에 positions + velocities + accelerations 를 같이 보내므로
JTC 도 같은 5차 다항식으로 보간한다 (같은 문서 "Quintic"). 데몬이 스스로 접는 길(끝 접기·거꾸로 접기)도 같다.
그 결과 시퀀스 예상 시간은 속도 1.0 에서 0.2~3.4 s 늘었다 (자동 시간 구간을 한계에 맞춰 늘림). 실물 follower JTC 의 `interpolation_method` 가 기본 `splines` 인지는 확인 필요.

**멈춤·경보·실패 뒤 접기**: 실행 중 `/ts/arm/stop` (또는 소켓 stop, 클라이언트 끊김, 시간 제한, 온도/오류 경보, 도착 실패) → 그 자리 유지 궤적으로 **즉시 멈춤**
(`code 4`/`3`) → 0.5 s 뒤 **지나온 웨이포인트를 거꾸로** (이미 검사한 구간의 역방향) → 시작 자세 → 접은 자세로 천천히 (속도 한계 × 0.5) 접는다.
접는 동안은 경보로 다시 멈추지 않고 (경보 중에도 접는 쪽이 어깨 부하가 작다), **stop 은 멈춘다**. 멈춘 뒤 0.5 s 안에 stop 을 **한 번 더** 보내면
접지 않고 그 자리에 둔다 (사람이 '정말 그대로 둬' 라고 할 때). 결과의 `fold` = `{done, path: direct|reverse, t_s, why}`.

### 9-6. 미리 만든 직접 잡기 시퀀스 (`config/grasp_seqs/*.json`)
`scripts/gen_grasp_seqs.py` 가 실물 시범의 **"쥔 순간" follower 관절값 중앙값** (observation.state — leader action 이 아님. 쥔 순간 = action 그리퍼 < 0.2 가 된
프레임 + 9, `extract_demo_grasp.py` 와 같은 규칙) 으로 만든다. 다른 자세는 그 손끝에서 IK 로 올린 점이다 (손가락 방향 유지, 팔이 거의 다 펴져 안 닿으면 손 기울기를 조금 바꿈).
순서: 접기 → 돌리기(접은 채 joint1·5) → 높이(+8 cm, 그리퍼 0.55 벌림) → **쥐기 직전 `pre`**(+3 cm) → **쥐기 `grasp`**(1 s, 닫기 -0.14, 판정) → 들기 `lift`(+6 cm, 판정)
→ 웅크리기 → 앞 웅크리기 → **보여주기 `show`** (본체 카메라 앞, 2 s, 판정) → [되놓기: 거꾸로 → 쥔 자리 5 mm 위에서 벌림 → 위로 → 돌리기] → 접기.

| 이름 | 시범 (n) | 쥐기 q (joint1..5) | 손끝 (x, y, z m) | 닫고 1 s 뒤 그리퍼 (최소/중앙/최대) |
|---|---|---|---|---|
| cup_1 | 11/16 컵 2~24 (23) | [2.4544, 0.948, -0.9817, 1.1014, 0.3129] | (-0.270, 0.214, 0.090) | 0.39 / 0.41 / 0.45 |
| cup_2 | 11/16 컵 26~50 (25) | [2.0586, 0.7225, -0.4939, 1.1137, 0.1902] | (-0.146, 0.258, 0.061) | 0.38 / 0.40 / 0.45 |
| plate_1 | 11/16 접시 0,4~29 (25) | [-1.2226, 0.4525, 0.3329, 0.273, -1.3668] | (0.078, -0.246, 0.021) | -0.06 / -0.03 / 0.07 |
| plate_2 | 11/16 접시 30~57 (27) | [-1.9159, 0.5154, 0.1733, 0.2592, -1.9819] | (-0.108, -0.272, 0.035) | -0.06 / -0.03 / 0.03 |
| chopsticks_1 | 11/17 수저 0~24 (25, 안쪽) | [1.3652, 0.5752, -0.836, 1.376, 0.0966] | (0.053, 0.299, 0.163) | -0.04 / -0.03 / -0.01 |
| chopsticks_2 | 11/17 수저 25~49 (25) | [1.1167, 0.6811, -0.9679, 1.4404, -0.092] | (0.125, 0.276, 0.155) | -0.06 / -0.02 / 0.02 |
| spoon_1 | 11/17 수저 50~72 (23, 바깥쪽) | [1.0477, 0.7302, -1.017, 1.3898, -0.135] | (0.148, 0.273, 0.152) | -0.03 / -0.03 / -0.01 |
| spoon_2 | 11/17 수저 73~98 (26) | [0.8567, 0.7317, -1.0124, 1.1443, -0.036] | (0.213, 0.256, 0.167) | -0.03 / 0.01 / 0.02 |
데이터: 컵·접시 `~/lerobot_data/raw1116b/omx_f_{cup,plate}_pick_black_1116`, 수저 `~/Downloads/hamin_1117/extracted/omx_f_11_17_2` (LeRobot v2.1, 데스크탑, 읽기만).
뺀 시범·위치 구분은 `~/sim_grasp_positions_1117.yaml`·raw1116b 메모와 같다. 모든 시범 쥐기 joint2 가 한계 안이라 자르지 않았다 (11/17 재생의 -1.694 는 시작 자세).

- 보여주기 q = [-0.0404, 0.6472, -0.0933, 0.1443, -0.0404] → 손끝 (0.32, -0.015, 0.06), 손 아래로 40°. 본체 색 카메라 (0.096, -0.015, 0.03), 정면 →
  **카메라 앞 22.4 cm**, 화면 가운데 위쪽 (약 u 318, v 152). 카메라 위치 출처: `~/limo_ws/src/webots_ros2_limo/launch/robot_launch.py` 주석
  ("same frames and chain as the real robot (wego/camera_tilt_launch.py, degree:=0)", camera_link = LIMO 몸체 메시의 카메라 블록 (0.096, 0.015, 0.03)) 과
  `limo_sensors.py` `CAMERA_TFS` (color 는 camera_link 의 y -0.03), 내부 값 fx 490.9, cx 317.5, cy 217.4. **실물 wego `camera_tilt_launch.py` 의 degree·정적 TF 는
  LIMO 를 켜고 읽기만 해서 확인 필요** (wego_ws 는 수정 금지).
- 요청 인자: `dx` (팔 joint1 축에서 멀어지는 수평 +, m), `dz` (위 +) 가 `pre`·`grasp`·`lift`·`putback` 에 같이 적용된다 (IK, 손 기울기 유지가 먼저, 안 닿으면 ±0.3 안에서
  조금 바꾸고 결과 `pitch_changes` 에 남김). 11/17 재생처럼 얕게 잡히면 `dz: -0.01` (1 cm 더 깊게), 너무 앞이면 `dx: -0.01`.
- `until: "lift"` = 들기까지만 하고 끝 (접기). `put_back: false` = 되놓지 않고 쥔 채 접기 (손으로 빼 준다).
  예상 시간 (speed_scale 1.0 / 0.3): 전체 29~38 s / 88~114 s, until lift 약 13 s / 36 s.
- 잡음 판정: **컵만 기준 있음** (그리퍼 ≥ 0.30 = 잡음; 시범 0.38~0.46, 빈손 약 -0.06). 접시·수저는 시범 쥔 값이 -0.06~0.07 로 빈손(11/16 실물 -0.055,
  텔레오퍼레이션 끝까지 쥐면 -0.06~-0.09)과 **겹쳐 그리퍼 위치만으로는 구분 못 함** → `holding_object: null` + 값 기록, **확인 필요** (9-9).
- 다시 만들기: `~/lerobot-venv/bin/python scripts/gen_grasp_seqs.py` (pandas 필요) → `python3 scripts/arm_traj.py` (모든 시퀀스 검사, 속도 1.0·0.3).

### 9-7. ROS MCP 사용 카드 (Claude 가 실물에서 잡기 시험할 때)
**전제**: LIMO 연결 → `scripts/deploy_arm_daemon.sh` (9-8) → 리드가 옆에 있음 (리드 없으면 팔을 움직이지 않는다).

1. 연결: `connect_to_robot(ip="100.74.196.60", port=9092)` → `subscribe_once(topic="/ts/arm/status", msg_type="std_msgs/msg/String", timeout=3)`.
   `data` 의 JSON 에서 `src: controller_state`, `state_age_s` < 0.1, `busy: false`, `locked: false`, `alarm.state` (ok 또는 unknown), `q` ≈ 접은 자세 확인.
   **시간 초과가 나면** (11/18 실물): ros-mcp 3.1.2 의 `subscribe_once` 는 0.5 s (`subscribe_for_duration` 은 1 s) 동안 메시지가 안 오면 웹소켓을 닫고
   다시 붙지만 **다시 구독하지는 않는다** (`utils/websocket.py` 의 `receive` 가 시간 초과 때 `close()`). 그래서 `timeout` 을 길게 줘도 첫 0.5 s 안에 온 메시지만 받는다.
   상태를 5 Hz (`ros_status_hz`) 로 내보내 그 안에 들어오게 했다. 그래도 못 받으면 한 번 더 부르고, rosbridge 자체는 `rb9092.sh log` 로 본다.
2. 보내기 (publish_once 는 막혀도 "success" 라서 **결과로만** 판단):
   ```
   publish_once(topic="/ts/arm/traj", msg_type="std_msgs/msg/String",
                msg={"data": "{\"id\": \"cup2-01\", \"preset\": \"cup_2\", \"speed_scale\": 0.3, \"until\": \"lift\"}"})
   ```
   직접 웨이포인트: `msg={"data": "{\"id\": \"w1\", \"waypoints\": [{\"q\": [0.0, -1.2, 1.4, 1.2, 0.0], \"t\": 2.0}], \"speed_scale\": 0.3}"}`
   멈추기: `publish_once(topic="/ts/arm/stop", msg_type="std_msgs/msg/Empty", msg={})` (멈춘 뒤 스스로 접음, 0.5 s 안에 한 번 더 = 그 자리).
3. 결과: `subscribe_once(topic="/ts/arm/result", msg_type="std_msgs/msg/String", timeout=<예상 시간 + 10>)` → `id` 가 같은지,
   `ok`, `code` (0 성공 / 2 거부 / 3 실패 / 4 멈춤), `why`, `holding_object`, `grip_pos`, `judgements`, `fold.done`, `pitch_changes`, `warnings`.
   못 받았으면 (rosbridge 가 남겨 둔 결과를 안 줄 때) `/ts/arm/status` 의 `last_result.id` 가 보낸 id 인지 본다. **id 가 안 바뀌었으면 명령이 안 간 것.**
4. 본체 카메라로 직접 보기 (보여주기 자세 2 s 동안 — `until` 없이 보내거나 `until: "show"`):
   `connect_to_robot(ip="100.74.196.60", port=9091)` (본체 rosbridge) → `subscribe_once(topic="/camera/color/image_raw", msg_type="sensor_msgs/msg/Image", expects_image="true", timeout=5)`
   → `view_saved_image()` 로 Claude 가 손끝 사이에 물건이 있는지 본다 → 다시 `connect_to_robot(... port=9092)`.
   토픽 이름 `/camera/color/image_raw` 는 시뮬(ts_bringup README)과 orbbec_camera 기본값 기준이고, wego teleop launch 의 실제 이름·압축 토픽 여부는 **확인 필요**
   (`get_topics` 로 `/camera` 아래를 먼저 본다). MCP 연결이 하나라 9091 로 바꾼 동안에는 `/ts/arm/*` 가 안 보인다 → 보여주기 `wait` 2 s 안에 바꾸기 어렵다면
   `end: "hold", hold_s: 8, until: "show"` 로 보내고 그 동안 본다 (8 s 뒤 자동 접기).
5. **첫 실물 시험 순서** (리드 입회, arm_daemon.md 6절 + 리드 안전 규칙):
   1. `deploy_arm_daemon.sh --dry` → MCP 로 시퀀스 하나를 보내 `code 0`·`dry: true`·검사 통과만 확인 (팔 안 움직임) → `deploy_arm_daemon.sh` (실제).
   2. 물건 없이 `{"preset": "cup_2", "speed_scale": 0.3, "until": "pre"}` → 쥐기 직전 자세가 식기함·컵과 맞는지 손목 카메라·눈으로 본다.
   3. 물건 놓고 `until: "lift"` (speed_scale **0.3** 부터) → `holding_object`·`grip_pos` (컵 0.38~0.46 기대). 얕게 잡히면 `dz` -0.01 씩, 앞뒤는 `dx`.
   4. 잘 되면 `until` 없이 (보여주기·되놓기), 그다음 speed_scale 0.5 → 1.0.
   5. **매 시도는 접기로 끝난다** (데몬이 강제). 다음 시도 전에 `status` 의 `q` 가 접은 자세인지 본다. 팔을 뻗은 채로 생각하지 않는다.
   6. **30회마다 휴식** (토크 끄고 식힘, ID12 온도 확인 — 리드 규칙). 45 °C 경보가 켜지면 데몬이 거부·멈춤·접기를 한다 → 42 °C 이하로 식을 때까지 쉰다.
      경보가 `unknown` 이면 (xacro 에 온도 인터페이스 없음, 9-4) 데몬이 온도를 모른다 → 30회마다 `dxl_read.py` 로 직접 읽는다.

### 9-8. 배포 (`scripts/deploy_arm_daemon.sh`, 데스크탑에서)
```bash
table_setting_ws/src/ts_webots_sim/scripts/deploy_arm_daemon.sh --dry   # 처음: 올리기 + DRY 데몬 + rosbridge 9092 + 확인
table_setting_ws/src/ts_webots_sim/scripts/deploy_arm_daemon.sh         # 실제 데몬으로 다시 켜기 (올리기 포함)
table_setting_ws/src/ts_webots_sim/scripts/deploy_arm_daemon.sh check   # 확인만
table_setting_ws/src/ts_webots_sim/scripts/deploy_arm_daemon.sh stop    # 시연 전: 데몬·rosbridge 9092 끄기
```
하는 일: Tailscale SSH 로 LIMO 에 닿는지 → `scripts`·`config` 를 LIMO `~/ts_sim` → `open_manipulator:/root/ts_sim` 에 덮어쓰기 → `rb9092.sh` 를 `~/ts_sense/`·`physical_ai_server:/root/`
→ 컨테이너 python 으로 시퀀스 파일 검사 → **팔 드라이버(ros2_control_node)가 없으면 여기서 멈춤** (드라이버는 리드가 있을 때 사람이 켠다) →
`arm_daemon.sh restart` → 드라이버의 RMW·도메인으로 `rb9092.sh start` → 데몬 status, `physical_ai_server` 에서 `/ts/arm/status` 한 번, 9092 포트.
하지 않는 것: wego_ws 수정, apt/dpkg/pip, 이름으로 프로세스 죽이기 (각 스크립트의 PID 파일만).
확인 순서: ① 출력의 `src: controller_state`, `arm_subscribers: 1`, `state_age_s` 0.0x ② `/ts/arm/status` 가 physical_ai_server 에서 보임 (안 보이면 RMW·도메인)
③ 데스크탑 MCP `connect_to_robot` 9092 → `get_topics` 에 `/ts/arm/traj` 있음, `/leader/joint_trajectory` 없음 ④ 9-7 의 1번.

### 9-9. 녹화 (`record: true`) 와 잡음 판정 합치기 (설계)
**녹화 (구현, 가짜 팔로 시험)**: traj 에 `"record": true` (선택 `"task": "pick up one paper cup"`) 를 주면 실행~접기 동안 30 Hz 로
손목 카메라 JPEG + follower 관절값 6개 (observation.state) + **보낸 follower 명령** 6개 (action = `/arm_controller/controller_state` 의 reference,
즉 컨트롤러가 그 순간 모터에 보내는 값; 없으면 기억한 목표) 를 컨테이너 `/tmp/armd_rec/<날짜_id>/` 에 쓴다 (`scripts/arm_recorder.py`, 표준 라이브러리만 —
팔 컨테이너에 pandas·ffmpeg 가 있는지 몰라서). 손목 카메라는 LIMO 호스트 `~/mjpeg_server.py` (:8090, `/dev/video2` 640x480) 를 컨테이너(host 네트워크)에서
`rec_mjpeg_url` 로 읽는다 — **URL 경로 (`/stream.mjpg`) 는 mjpeg_server.py 에서 확인 필요**. 데스크탑으로 가져와
`~/lerobot-venv/bin/python scripts/rec_to_lerobot.py <데이터셋> <녹화 폴더...>` 로 LeRobot **v2.1** (parquet + libx264 mp4 + meta, 11/16 데이터셋과 같은 모양) 로 바꾼다.
데스크탑 lerobot 은 v3.0 이라 v2.1 을 바로 못 읽는다 (11/16 데이터와 같은 처지) — 학습 전에 v3.0 변환이 필요한지 **확인 필요**.

**잡음 판정 세 가지 합치기 (설계, 자동 판정은 아직 없음)**:
1. 그리퍼 위치 (구현): 닫은 뒤·들기 뒤·보여주기에서 `grip_pos`. 컵은 확실 (0.38~0.46 vs -0.06). 접시·수저는 빈손과 겹침 → 이것만으로는 null.
2. 손목 카메라 (설계): 들기 전(쥐기 직전) 과 들기 뒤 손목 영상을 비교 — 손가락 사이 영역에 물건 색(종이컵 흰색, 젓가락 포장 주황·빨강)이 남아 있으면 잡음.
   녹화를 켜면 같은 프레임이 이미 남으므로 나중에 이 비교로 기준을 정할 수 있다.
3. 본체 카메라 (보여주기 자세): Claude 가 MCP 로 색 영상을 직접 본다 (9-7 4번, 지금 가능). 깊이 자동 판정은 손끝 주변 깊이 영역에서 가까운 화소 수를 빈손 기준과 비교하는 방식인데,
   **Dabai 깊이 최소 거리 0.3 m** (`limo_sensors.py` DEPTH_MIN) 보다 보여주기 거리(0.22 m)가 가깝다. 0.3 m 이상은 팔이 다 펴져야 해서 (어깨 부하) 지금 자세로는 깊이를 못 쓴다 → 색 영상만, 깊이는 **확인 필요**.
합치는 규칙 (제안): 컵 = 그리퍼만으로 판정. 접시·수저 = 그리퍼가 빈손 값(-0.06 근처)보다 확실히 크면(≥ 0.0, 기준은 실물 빈손 10회 측정 뒤) 잡음 후보 →
손목 카메라 전후 비교 또는 본체 카메라 확인이 하나라도 "있음" 이면 잡음, 둘 다 "없음" 이면 빈손, 엇갈리면 사람에게 묻는다.
그 전에 실물에서 빈손 닫기 10회·접시/수저 쥐기 10회의 `grip_pos` 를 모아 겹침을 다시 본다.

### 9-10. 손목 카메라로 접시 위치 맞추기 (`visual_align.py`, 11/18 실물 첫 시험)
**결론**: 접시가 놓인 자리가 조금씩 달라도, 접시 위 높은 자세(high)에서 손목 사진을 찍어 dx 와 joint1 을 고치면 테두리를 잡을 수 있다.
다만 한 번에 맞지 않아서 "보고 → 고치고 → 다시 보기"를 한두 번 되풀이해야 하고, 성공 횟수는 아직 적다 (아래 표).

**방식** (보여주고 가르치기 = teach-by-showing, 캘리브레이션 없음. 근거: Haviland·Corke 2020 arXiv 2001.05650, U. Alberta uncalibrated visual servoing):
1. 기준 기록: 잡기에 성공한 배치를 high 자세에서 찍어 접시 가장자리의 화면 위치를 저장한다 (`config/visual_teach/plate_1.json`: 기준 (365, 230), 그때 성공한 dx +0.03).
2. 화면→팔 관계(Jacobian): 같은 배치에서 dx 를 +2 cm, joint1 을 +0.1 rad 옮겨 화면이 얼마나 움직이는지 잰다 (dx 2 cm → 가로 −133 px, joint1 0.1 rad → 세로 +90 px).
3. 실행: LIMO 에서 `wrist_snap.py` 를 켜고 → MCP 로 `visual_req.py look` 요청을 보내면, 팔이 멈춘 순간 한 장 찍어 다음 보정값을 준다.
   오차가 15 px 안이면 `visual_req.py grasp` 요청으로 잡는다.

**알아 둘 것** (확인한 사실):
- 쥘 때 손목(joint5)이 −1.37 rad 돌아가 있어서 화면이 약 78° 돌아가 보인다. 화면 가로 = 팔 앞뒤(dx), 화면 세로 = 좌우(joint1).
- 쥐기 직전·쥐는 높이 사진은 접시가 너무 가까워 흐리다. 그래서 high 자세 사진만 쓴다.
- 처음 잰 Jacobian 은 팔 자세가 달라지면 안 맞는다 (dx 열이 절반 가까이 줄었다). 그래서 걸음마다 실제 움직임으로 고친다 (Broyden 갱신, `servo`).
- 접시를 되놓으면 자리가 1~4 cm 바뀐다. 그래서 잡기 전마다 다시 봐야 한다.
- 사진 계산은 LIMO 호스트 python3 (OpenCV 4.5.4) 에서 한 장 6.3 ms. 데스크탑으로 사진을 받는 것은 연결이 끊겨 여러 번 실패했다.
- 접시 찾기는 "어두운 판 위의 가장 큰 흰 덩어리" 다. 판이 밝거나 다른 흰 물건이 있으면 틀린다 (**확인 필요**, YOLO 상자로 바꾸는 것이 다음 일).

| 시도 | dx | joint1 보정 | 결과 |
|---|---|---|---|
| 시범 값 그대로 (이전 세션) | 0 | 0 | 빈손 |
| 손으로 정한 값 | +0.02 | 0 | 빈손 (사진 확인) |
| 손으로 정한 값 | +0.03 | 0 | 테두리 잡힘 (사진 확인, 그리퍼 −0.017) |
| 이전 세션 값 | +0.04 | 0 | 잡히지만 가운데 쪽 (리드가 봄) |
| 화면 보정 1번 (접시가 촬영 뒤 4 cm 옮겨짐) | +0.039 | −0.079 | 빈손 (사진 확인) |
| 화면 보정 2번 | −0.0215 | −0.086 | 모름 (그때 카메라가 한 장도 못 읽음, 그리퍼 −0.037) |
| 화면 보정 2걸음 뒤 (오차 156 → 48 px) | +0.022 | −0.142 | 잡힌 것으로 보임 (그리퍼 −0.0215, 사진은 성공 때와 비슷. 눈으로 확인 **필요**) |

**잡았는지 확인** (`held`, `cleared`): 코드는 있지만 아직 쓸 수 없다.
- `held` (쥔 채 움직이며 찍어 손가락 근처만 그대로면 잡음): 어두운 판 위에서는 배경이 거의 안 변해서 판단이 안 됐다. 그래서 앞쪽으로 돌리는 구간(배경에 무늬가 있음)의 사진으로 다시 시험해야 한다.
- `cleared` (판 위 전후 비교): 실물 사진으로 아직 안 돌렸다.
- 들어 올린 직후 그리퍼 값은 잡음 −0.017·−0.0215, 빈손 −0.060·−0.075 로 갈렸다 (4번뿐이라 기준으로 삼기에는 이르다).

### 9-11. LIMO 혼자 집기 (`wrist_vision_node.py` 의 `pick`, 11/18 실물)
**결론**: `/ts/arm/vision_req` 에 `{"id": "p1", "cmd": "pick", "object": "plate", "preset": "plate_1", "tol_px": 25}` 한 줄을 보내면
LIMO 가 혼자 접시 위에서 YOLO 로 보고 → dx·joint1 을 고치고 → 잡고 → 3 s 들고 → 정해진 자리에 되놓고 → 든 자세로 돌아온다.
결과는 `/ts/arm/vision` (5 Hz 로 되풀이) 의 `held`, `grip_pos`, `looks` (걸음마다 화면 오차), `n_looks`, `t_s`.

- **어디서 도나**: LIMO 의 `physical_ai_server` 컨테이너 (`/root/ts_vision/`). YOLO (GPU), 손목 카메라, 보정 계산, 팔 요청 만들기가 한 프로세스다.
  켜기: `docker exec physical_ai_server bash -c "WV_DEV=<손목 카메라 번호> bash /root/ts_vision/scripts/wrist_vision.sh start"` (끄기 `stop`, 로그 `log`).
- **카메라 번호가 바뀐다**: 손목 카메라가 11/18 에 `/dev/video2` → `/dev/video0` 으로 바뀌었다 (USB 가 다시 잡힘). `cat /sys/class/video4linux/video*/name` 에서 "USB 2.0 Camera" 인 것 중 index 0.
- **팔 명령**: pick 때만 노드가 `/ts/arm/traj` 로 보낸다 (리드 결정 11/18: MCP 로만 움직이는 규칙은 시험용). 팔 데몬의 한계·충돌 검사는 그대로 거친다. 멈추려면 `/ts/arm/stop`.
- **기준 파일**: 컨테이너의 `/root/ts_vision/config/visual_teach/<물체>_yolo.json`. 접시는 YOLO 상자의 왼쪽 변 x 와 아래 변 y (`yref: y2`) 를 쓴다 —
  접시가 화면 위로 잘려서 상자 가운데는 좌우 움직임의 절반만 따라간다. 저장소의 `config/visual_teach/plate_yolo.json` 이 11/18 실물에서 기록한 값이다.
- **잡음 판단**: 들어 올린 직후 그리퍼 값이 −0.04 보다 크면 잡음 (접시 11/18: 잡음 −0.022 ~ +0.015, 빈손 −0.058 ~ −0.075, 표본이 적다).
- **허용 오차**: 15 px 로는 19~21 px 에서 더 줄지 않아 멈췄다. 25 px 로 넓히면 잡았다. 80 px 를 남기고 잡은 시도는 빈손이었다.
- **실물 결과 (접시, 11/18)**: 혼자 집기 4번 중 3번 잡음. 4번째부터 지난번 잡힌 자세와 고쳐진 J 를 `<물체>_yolo_last.json` 에 저장해 거기서 시작한다 (보기 4번 → 1번).

| 시도 | 보기 횟수 | 마지막 화면 오차 | 전체 시간 | 결과 |
|---|---|---|---|---|
| 1 (허용 15 px) | 4 | 21 px | 39 s | 화면이 안 맞아 잡기 전에 멈춤 |
| 2 (허용 25 px, 1번의 마지막 자세에서 시작) | 1 | 21 px | 39 s | 잡음 (그리퍼 −0.011) |
| 3 (허용 25 px, 처음부터) | 4 | 6 px | 65 s | 잡음 (그리퍼 −0.011) |
| 4 (지난번 잡힌 자세에서 시작, 잡기 속도 0.8) | 1 | 10 px | 34 s | 잡음 (그리퍼 −0.006) |
| 5 (왕복 없이, 걸음마다 J 고침) | 3 | 78 px | 16 s | 지나쳐서 잡기 전에 멈춤 |
| 6 (왕복 없이, 멈춘 뒤 촬영) | 3 | 54 px | 18 s | 지나쳐서 잡기 전에 멈춤 |
| 7 (왕복 없이, J 고정) | 3 | 22 px | 34 s (모델 불러오기 약 7 s 포함) | 잡음 (그리퍼 −0.005) |

  잡음은 그리퍼 값으로 판단했고 눈으로 확인한 것은 아니다. 시간의 절반 가까이는 잡기·들기·되놓기 (29.5 s) 다.
  보기 한 번은 약 9 s (매번 든 자세로 돌아갔다 다시 감 → 줄일 수 있음). 처음 보는 자세가 늘 같은 만큼 어긋나 있어 (세로 약 140 px) 시작 자세를 고치면 보기 횟수가 준다.
- **왕복 없애기 (시도 5부터)**: 처음에는 보기와 잡기를 따로 보내서, 데몬이 그 사이에 든 자세로 돌아갔다 (리드: "왜 왔다 갔다 하냐").
  그래서 데몬에 chain 을 넣었다 — traj 에 `"end": "hold", "hold_s": 3, "chain": true` 를 주면 hold 동안 온 다음 traj 를 접지 않고 그 자리에서 잇는다.
  3 s 안에 안 오면 지금처럼 든 자세로 돌아가고, 이어 받은 traj 가 거부되면 든 자세로 보낸다. 지금 pick 은 접시 위로 한 번만 가서 보고, 그 자리에서 조금 옮기며 맞춘 뒤 바로 내려가 잡는다.
- **이 팔은 작은 걸음을 덜 움직인다**: 7.5 mm 를 시키면 화면이 17 px, 12 mm 를 시키면 86 px 변했다 (관절 유격으로 보임, 추측). 걸음마다 J 를 고치면 다음 걸음이 지나쳐서 (시도 5·6) 끄고 고정 J 로 다가간다.
  든 자세에서 매번 다시 접근하던 때(시도 1~4)는 늘 같은 방향에서 크게 들어가서 이 문제가 안 보였다.
- **chain 버그 (11/18 17:59 실물, 고침)**: 이어 보낸 carry 잡기가 "joint2 한 번에 1.44 rad > 최대 점프 1.30" 으로 거부됐는데, 데몬은 이미 접기를 건너뛴 뒤였다.
  대신 보낸 '든 자세로' traj 도 같은 점프 검사에 걸려 팔이 뻗은 채 남았다 (메인 세션이 복구). 고친 것: ① 이어 받기 **전에** 같은 검사를 돌려, 거부될 traj 면 평소처럼 접는다
  ② `visual_req.py` 가 이웃 웨이포인트 사이를 1.0 rad 이하로 나눠 보낸다 ③ 그래도 남는 '든 자세로' 는 0.9 rad 씩 나눠 간다 ④ 노드는 `/ts/arm/result` 로 거부를 바로 알아 88 s 기다리지 않는다.
- **carry / place (실물에서 아직 안 돌림)**: `pick` 에 `"mode": "carry"` 를 주면 되놓지 않고 쥔 채 든 기본 자세에서 끝난다 (손목이 돌아가 접시가 기운다).
  `{"cmd": "place", "side": "left"|"right", "x", "y", "z_top": 0.162}` 는 LIMO base_link 기준 물건 가운데 (x, y) 에 놓는다 — 손끝은 joint1 쪽으로 7 cm 안쪽 (접시 가운데가 손끝 바깥에 있다는 **가정, 확인 필요**).
- **LIMO 를 켜면 팔 쪽이 스스로 켜진다** (`scripts/limo_boot.sh`, 11/18 리드 요청: 접속해서 켜 주지 않아도 되게). LIMO 의 crontab `@reboot` 에 등록돼 있고,
  부팅 40 s 뒤 zenoh 라우터 → 팔 드라이버 → 팔 데몬 → rosbridge 9092 → 손목 카메라 노드 순서로 켠다 (이미 켜진 것은 건너뜀, 로그 `~/ts_boot.log`).
  손으로 다시 돌리기 `bash ~/ts_sim/scripts/limo_boot.sh`, 자동 실행 막기 `touch ~/ts_noauto`, 등록 지우기 `... limo_boot.sh uninstall`.
  **실제로 껐다 켜서 확인한 것은 아니다** (켜진 상태에서 돌려 '이미 켜져 있음' 만 확인, **확인 필요**). 본체 센서·주행·음성은 여기에 없다.
  이전 규칙("팔 드라이버는 리드가 있을 때 사람이 켠다")과 달라졌다: 이제 전원을 넣으면 드라이버가 켜져 팔이 그 자세로 힘을 준다 (움직이지는 않는다).
- **카메라 노드 설치도 스크립트 하나** (`scripts/deploy_wrist_vision.sh`, 데스크탑에서): 코드를 컨테이너에 올리고, YOLO 모델이 없으면 LIMO 의 백업에서 되살리고,
  손목 카메라 번호를 찾아 노드를 다시 켠다. LIMO 에서 기록한 기준 파일은 먼저 LIMO `~/ts_vision_teach` 로 꺼내 두었다가 다시 넣으므로 저장소의 옛 기준이 덮지 않는다.
  컨테이너를 새로 만들어 안의 것이 사라졌을 때는 `deploy_arm_daemon.sh` 와 이것, 두 개만 돌리면 된다 (11/18 실물에서 한 번 실행해 확인. 새로 만든 컨테이너에서는 안 해 봄).
- **주변 물건은 충돌 검사에 없다 (11/18 사고)**: 컵 2 자리로 보기를 보냈다가 팔이 수저통을 쳐서 떨어뜨렸다. 미리 만든 자세는 시범 때 배치를 가정하고, 데몬은 LIMO 몸통과 바닥만 검사한다.
  처음 가는 자리는 든 높이에서 그쪽을 먼저 찍어 비어 있는지 보고 내려보낸다.
- **컵 첫 성공 (11/18 20:17, cup_2)**: 뒤집어 놓은 종이컵을 잡아 3 s 들었다 되놓음. 그리퍼 0.396 (시범 0.38~0.45), 사진에서도 든 뒤 컵이 화면 같은 자리에 남음. 빈손 5번 뒤에 된 것이고 알게 된 것은:
  ① **그리퍼를 0.70 으로 벌리고 내려가야 한다** (`open_g`). 0.55 로는 컵 폭과 여유가 거의 없어 손가락이 컵을 사이에 두지 못했다.
  ② **컵을 카메라 가운데에 맞춘 자리에서 그대로 내려가면 빈손이다.** 카메라와 손가락이 다른 곳을 향한다. 컵 상자 가운데가 화면 중앙에 오는 자리(회전 +0.10 rad, dx −0.011, 13번을 0.5 rad 더 올려 컵 전체가 보이는 자세)에서 **회전을 +0.049 rad (약 1.5 cm) 더** 준 자리가 잡혔다.
  ③ 컵 바로 위 high 자세는 컵이 화면 절반을 채워 위치를 못 잰다 → 13번을 더 올린 자세에서 본다.
  ④ '맞췄다'고 계산만 하고 다시 찍어 확인하지 않고 내려가서 세 번을 버렸다 (리드: "중앙이 아닌데 왜 중앙이라 판단하냐"). 고친 자세에서 다시 찍어 확인한 뒤에만 내려간다.
  성공은 아직 1번이고, 노드의 `pick` 으로 자동화하지는 않았다 (`{"cmd": "grasp", "object": "cup", "preset": "cup_2", "dx": -0.011, "dj1": 0.149, "open_g": 0.70}` 로 직접 준 값).
- **회전할 때의 팔 모양 (11/18 리드가 손으로 잡아 줌)**: 모터 힘을 빼고 (`/dynamixel_hardware_interface/set_dxl_torque` false) 리드가 잡은 자세 [0.207, −1.755, 1.063, 0.531, 0.037] 를 읽었다.
  어깨를 뒤로 젖히고 팔꿈치를 접은 이 모양으로 11번을 돌린다 (`visual_req.TURN`). joint2 −1.755 는 코드 한계(−1.68) 밖이라 −1.62 를 쓴다 (**한계를 넓힐지 확인 필요**).
  힘을 다시 넣기 전에 `arm_cli.py stop` 으로 제어기 목표를 지금 자세에 맞춰야 팔이 옛 목표로 튀지 않는다. `dxl_state` 의 torque_state 는 갱신되지 않아 믿을 수 없고 드라이버 로그의 "Torque ON" 을 본다.
- **12번이 돌기 전에 13번을 먼저 (리드 지시)**: `visual_req.elbow_first` 가 어깨가 0.3 rad 넘게 도는 구간을 '팔꿈치 먼저 → 나머지 → 팔꿈치 마지막' 으로 나눈다. 아직 뚝뚝 끊긴다 (한 모터씩 다 끝난 뒤 다음이 시작) → 겹쳐서 연속으로 움직이게 고칠 것.
- **손으로 잡아 준 자세로 잡기 (`taught_pick`, 11/18 밤)**: 리드가 모터 힘을 빼고 (`set_dxl_torque` false) 자세를 잡아 주면 0.1 s 마다 관절값을 기록해
  멈춘 구간을 자세로 뽑는다. 그 자세들을 `config/visual_teach/<preset>_taught.json` (carry → pre → down → grasp) 에 두면, `{"cmd": "taught_pick", "preset": "cup_2"}` 한 줄로
  LIMO 가 그 순서대로 잡고, **쥐자마자 그리퍼 값으로 판단**해 못 잡았으면 열고 pre 로 올라가 retry 의 다음 위치로 옮겨 다시 내려간다 (사진은 쥐는 순간·다시 볼 때마다 남김).
  - 손으로 잡아 줄 때 지킬 것: 손목(14번)은 −1.82 보다 더 꺾지 않기 (모터 한계, 넘으면 힘이 들어간 상태로 재현 못 함), 어깨(12번)는 −1.68 보다 뒤로 젖히지 않기 (11/02 과부하로 정한 한계).
    기록 뒤에 자세마다 한계·몸통 충돌을 바로 확인한다.
  - 컵 자리가 LIMO 왼쪽 뒤편이라 처음 자세들은 손목 한계를 넘거나 팔뚝이 LIMO 뒤 턱에 붙었다. LIMO 를 옆으로 옮긴 뒤 잡아 준 자세는 모두 한계 안.
  - 실물: 손으로 잡아 준 자세를 데스크탑에서 한 덩어리로 보낸 시도는 4번 모두 빈손 (팔꿈치 먼저 규칙으로 경로가 바뀌어 컵을 침, 손목 한계로 고친 값이 0.9 cm 어긋남 등). `taught_pick` 은 아직 실물에서 안 돌렸다.
  - 아직 없는 것: 숟가락·젓가락·접시의 손으로 잡아 준 자세 파일, 그리퍼 값으로 판단 못 하는 물체(숟가락·젓가락)의 손목 카메라 판단 연결.
- **chain 은 가짜 팔 검사(`check_arm_daemon.py`)에 아직 없다** (실물에서만 확인, **검사 추가 필요**).
- **아직 없는 것**: 컵·숟가락·젓가락 기준과 시험, 식기함 전체를 먼저 훑어보는 단계 (지금은 물체가 정해진 자리 근처에 있다고 가정), 사진으로 하는 잡음 확인.

**같이 쓰는 사람에게**: `physical_ai_server` 에서 YOLO 변환이 돌 때 SSH 가 멈추고 손목 카메라가 42 s 동안 한 장도 못 읽었다 (시간이 겹친 것만 확인).
손목 카메라는 한 프로세스만 연다.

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


### 9-12. LIMO 를 켜면 스스로 켜지는 것 (`scripts/limo_boot.sh`, Jazzy 포팅 때 부팅 순서 맞추기용)
LIMO 호스트 crontab: `@reboot sleep 40; /bin/bash ~/ts_sim/scripts/limo_boot.sh >> ~/ts_boot.log 2>&1` (등록 `limo_boot.sh install`, 지우기 `uninstall`, 막기 `touch ~/ts_noauto`).
켜는 순서 (이미 켜진 것은 건너뜀, 하나가 안 켜지면 그 뒤는 켜지 않음):

| 순서 | 무엇 | 어디서 | 명령 / 확인 | 로그 |
|---|---|---|---|---|
| 0 | 컨테이너 둘이 뜰 때까지 기다림 (최대 120 s) | 호스트 | `docker exec open_manipulator true`, `docker exec physical_ai_server true` | `~/ts_boot.log` |
| 1 | zenoh 라우터 | `open_manipulator` | `ros2 run rmw_zenoh_cpp rmw_zenohd` | 컨테이너 `/tmp/zenohd.log` |
| 2 | 팔 드라이버 (follower_ai, U2D2 는 launch 의 `port_name` 이 by-id 주소) | `open_manipulator` | `ros2 launch open_manipulator_bringup omx_f_follower_ai.launch.py` → `ros2_control_node` 확인 | 컨테이너 `/tmp/follower.log` |
| 3 | 팔 명령 데몬 | `open_manipulator` | `bash /root/ts_sim/scripts/arm_daemon.sh start` (드라이버의 RMW·도메인을 복사) | 컨테이너 `/tmp/arm_daemon.log` |
| 4 | 팔용 rosbridge 9092 | `physical_ai_server` | `RB_RMW=<드라이버 값> RB_DOMAIN=<드라이버 값> bash /root/rb9092.sh start` | 컨테이너 `/tmp/rb9092.log` |
| 5 | 손목 카메라 노드 (YOLO·화면 맞추기·get/pick) | `physical_ai_server` | `WV_DEV=<손목 카메라 장치> bash /root/ts_vision/scripts/wrist_vision.sh start` | 컨테이너 `/tmp/wrist_vision.log` |

- 손목 카메라 장치: `/dev/v4l/by-id/*USB_2.0_Camera*-video-index0` 를 먼저 찾아 실제 장치(`readlink -f`)를 넘기고, 없으면 `/sys/class/video4linux/*/name` 이 "USB 2.0 Camera" 이고 index 0 인 것. 노드의 `WV_DEV` 는 번호와 경로를 다 받는다.
- 맞춰야 하는 값 (포팅 쪽 기준): RMW `rmw_fastrtps_cpp`, `ROS_DOMAIN_ID=0`, `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` (컨테이너끼리 공유 메모리로 붙으면 메시지가 안 옴, 11/17), 토픽 `/ts/arm/{run,traj,stop,result,status,vision_req,vision}`, rosbridge 9092 허용 목록 `/ts/arm/*`·관절 상태·`/rosapi/*`.
- 켜지 않는 것: 호스트 센서·주행 (`wego teleop_launch.py`, 본체 rosbridge 9091, `wego_ws`), 음성. 손대지 않는다.
- 재부팅 뒤 컨테이너 `/tmp` 의 옛 PID 파일 때문에 '이미 켜져 있음' 으로 착각하지 않게, 프로세스가 없으면 PID 파일을 비우고 시작한다.
- **실제로 전원을 껐다 켜서 확인한 적은 아직 없다 (확인 필요).**

### 9-13. 올리기 전 백업과 바뀐 파일 목록
`deploy_arm_daemon.sh` 와 `deploy_wrist_vision.sh` 는 올리기 전에 LIMO 의 지금 파일을 `~/ts_backup/<날짜_시각>_<arm|vision>_*.tgz` 로 남긴다
(`~/ts_sim`, `~/ts_sense`, `~/ts_vision_src`, `~/ts_vision_teach`, 컨테이너 `/root/ts_sim`·`/root/ts_vision`). 되돌리기: 그 tgz 를 같은 자리에 풀기.
올린 커밋은 LIMO `~/ts_sim/DEPLOYED` 에 적고, 다음에 올릴 때 그 커밋 이후 바뀐 파일 목록(`git diff --stat`)을 찍는다. 커밋 안 한 변경이 있으면 경고한다.

### 9-14. 팔이 '조금 가다 멈추고' 를 줄인 것 (11/19, 실물 확인 전)
**결론**: 같은 동작에서 팔이 완전히 서는 횟수를 계산으로 세어 보니, 컵 다가가기는 6번에서 2번으로, 접시 보기는 4번에서 0번으로, 접시 집어 들기(carry)는 9번에서 3번으로 줄었다. 남은 멈춤은 쥐기(닫기), 쥠 확인, 내려가서 처짐이 멎길 기다리기(1.5 s), 놓기처럼 일부러 서야 하는 것뿐이다. 원인 분석은 `docs/design/arm-stopgaps-1119.md` E 절에 있다.

traj 웨이포인트에 두 가지 표시를 새로 쓸 수 있다 (`arm_traj.plan` 이 해석하고, 데몬과 손목 노드가 같은 코드를 쓴다).
- `"g_move": true` (그 점의 `g` 와 함께 준다): 팔이 그 점으로 **가는 동안** 그리퍼를 같이 연다. 그래서 그리퍼 열기 때문에 팔 구간이 끊기지 않는다.
  - **여는 것만** 이렇게 한다. 그리고 그 요청 안에서 앞서 쥔 적이 없을 때(빈손)만 받는다. 그래서 쥐기(닫기)와 놓기(쥔 뒤 열기)는 예전처럼 팔을 세운 채 따로 한다.
  - 그 구간이 그리퍼가 열리는 시간보다 짧으면, 자동으로 시간을 정한 구간은 그리퍼 시간까지 늘린다. 반면 사람이 `t` 를 준 구간이면 예전처럼 따로 연다.
  - 데몬은 팔 궤적의 포인트마다 그리퍼 값을 넣는다(arm_joint 방식). 그리퍼가 팔 궤적 밖에 있는 action 방식(시뮬)에서는 움직이기 전에 먼저 연다.
- `"blend": 0.3` (0 ~ 0.45): 그 점을 **둥글게 지나간다**(모서리 블렌딩). 꺾인 점을 앞뒤 점 쪽으로 당기는 방식이라, '회전만 → 모양만' 처럼 관절이 차례로 움직이는 곳에서 다음 관절이 앞 관절이 끝나기 전에 출발한다.
  - 순서 규칙(13번 먼저)은 '먼저 출발' 로 지켜진다.
  - 갔다가 되돌아오는 관절은 옮기지 않는다.
  - 둥글어진 실제 경로를 지금처럼 관절 한계·바닥·몸통으로 검사한다. 걸리면 둥글게 하지 않은 원래 점으로 되돌리고, 결과의 그 단계에 `blend_off` 로 이유를 남긴다.
  - 요청 생성기(`visual_req.py`)는 옮기는 길(든 자세 ↔ 회전 모양 ↔ 물체 쪽 회전, 운반 자세)에만 `blend` 를 준다. 물체 쪽으로 내려가는 high·pre·down·grasp 는 사람이 정한 길 그대로 지나간다(11/18: 뒤로 덜 빠져 컵을 쳤다).
  - 계산으로 본 컵 다가가기의 모서리 깎임은 관절값으로 최대 0.10~0.14 rad 이다.
- 바로 앞과 같은 자세를 다시 주면(예: preset 의 high_mid = rot, 시작 자세 = 운반 자세) 그 점은 빼고 그리퍼·확인·기다리기만 남긴다. 예전에는 그 구간 내내 0.4~0.75 s 서 있었다.

**실물에서 확인할 것** (확인 필요):
1. 그리퍼가 움직이며 열릴 때 팔 도착 판정에 영향이 없는지.
2. 둥글게 지나가는 길이 식기함·LIMO 위 물건에 닿지 않는지.
3. 컵 다가가기 첫 시도에서 리드가 보여 준 길과 같은 쪽으로 가는지.

### 9-15. LIMO 에서 쓰던 작은 도구 (`scripts/limo_tools/`)
11/18 실물 시험에서 LIMO `/tmp` 나 데스크탑 임시 폴더에만 있던 도구를 저장소로 옮겼다. 모두 읽기·기록만 하고 팔이나 바퀴를 움직이지 않는다. 쓰는 법은 각 파일 머리말에 있다.

| 파일 | 하는 일 | 어디서 |
|---|---|---|
| `teach_record.py` | 손으로 가르치는 동안 데몬 상태 (q, g) 를 0.1 s 마다 기록 | open_manipulator 컨테이너 |
| `teach_check.py` | 그 기록에서 멈춘 자세마다 손끝 위치·모터 한계·몸통 충돌을 알림 | 어디서나 (ROS 없음) |
| `teach_lidar.py` | 가르치는 동안 팔 관절값과 LIMO 앞 라이다 점 수를 같이 기록 | LIMO 호스트 |
| `lidar_held.py` | LIMO 앞 상자 안 라이다 점 (내민 물건이 보이는지) | LIMO 호스트 |
| `lidar_front.py` | 앞 ±60도 가장 가까운 거리, 팔이 라이다를 가리는지 | LIMO 호스트 |
| `lidar_face.py` | 식기함 옆면을 직선으로 맞추고 나란히 서는 경로 계산 | LIMO 호스트 |
| `lidar_side.py` | 오른쪽 면 각도·거리, 주변 여유 | LIMO 호스트 |
| `cam_burst.py` | 손목 카메라를 간격마다 찍기 (장치는 `WV_DEV`) | 카메라 쓸 수 있는 곳 |
| `cam_still.py` | 찍은 것 중 멈춘 장면만 골라 냄 | 같은 곳 |

데몬 소켓 포트는 `ARMD_PORT` (기본 47800) 이다. `deploy_wrist_vision.sh` 가 `scripts/` 를 통째로 올리므로 이 도구들도 컨테이너 `/root/ts_vision/scripts/limo_tools/` 에 같이 올라간다.

### 9-16. Jazzy 이전에 맞춘 것 (11/19, 메인 세션 요청, 실물 확인 전)
메인 세션의 절차서는 `feature/limo-jazzy-port` 의 `docs/setup/limo_jazzy_port.md` 9절이다.
1. **발견 범위 LOCALHOST**: 팔 쪽 ROS 노드(팔 드라이버, 데몬, rb9092, 손목 노드)는 이 컴퓨터 안의 노드만 찾는다. 그래서 같은 와이파이의 다른 ROS(도메인 0)가 `/ts/arm/*` 를 보지 못한다.
   - `limo_boot.sh` 가 `docker exec -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 로 켠다. 데몬은 드라이버의 환경을 복사하므로 따라간다.
   - 손으로 다시 켤 때를 위해 `rb9092.sh`·`wrist_vision.sh` 도 기본값을 LOCALHOST 로 둔다.
   - 도메인 0, Fast DDS, UDPv4 는 그대로다. 메인 세션 시험에 따르면 같은 컴퓨터 안에서는 범위가 달라도 서로 보인다.
   - 데스크탑과 ROS MCP 는 rosbridge 9092 (TCP) 로 붙으므로 영향이 없다. 반면 데스크탑에서 DDS 로 팔 토픽을 바로 보던 방식은 이제 안 된다.
   - 되돌리기: `TS_DISCOVERY=SUBNET bash ~/ts_sim/scripts/limo_boot.sh` (이미 켜진 것은 껐다 켜야 함).
2. **센서·앱 컨테이너 켜기**: `limo_boot.sh` 끝에서 `~/limo_jazzy/docker/limo_jazzy.sh boot` 를 부른다 (파일이 있을 때만).
   - 팔이 일부 안 켜져도 이 단계는 한다. 반면 `~/ts_noauto` 가 있으면 둘 다 건너뛴다.
   - 실행기(바퀴)는 자동으로 켜지 않는다 (`boot` 의 규칙).
3. **손목 사진 넘기기**: 손목 노드는 사진을 저장할 때마다 같은 이름으로 `/ts/arm/wrist_photo` 토픽(`sensor_msgs/CompressedImage`, jpeg)에도 낸다. `header.frame_id` 가 파일 이름(`<id>_<번호>_grasp.jpg` 등)이다.
   - 이렇게 한 이유: 실행기 컨테이너(ts_apps)에는 docker 가 없어 `docker cp` 가 안 된다. 그렇다고 공유 폴더를 쓰려면 ROBOTIS 컨테이너(physical_ai_server)를 새로 만들어 폴더를 붙여야 한다. 반면 Jazzy 이전 뒤에는 모두 한 ROS 그래프라, 토픽이면 컨테이너를 건드리지 않아도 된다.
   - 실행기 쪽 할 일 (demo 브랜치 담당): `wrist_files()` 가 폴더 대신 이 토픽을 구독해 `rid` 로 시작하는 `frame_id` 를 로그 폴더에 쓴다.
   - 파일 저장(`WV_OUT_DIR`, 기본 `/tmp/ts_vision`)은 그대로 둔다. 그래서 physical_ai_server 에 이미 호스트 폴더가 붙어 있으면(`docker inspect physical_ai_server` 의 Mounts, 확인 필요) `WV_OUT_DIR` 을 그쪽으로 돌리는 방법도 쓸 수 있다.

### 9-17. 데스크탑에서 한 줄로 다루기 (`scripts/limo_arm.sh`, `scripts/vision_cli.py`, 11/19)
리드가 Claude·MCP 없이 터미널에서 팔 쪽 준비와 손목 노드 명령을 바로 쓰게 했다. 팔을 움직이는 명령은 `v ...` 와 `torque` 뿐이다.

| 명령 | 하는 일 |
|---|---|
| `limo_arm.sh up` | 자동 시작 기록 → 팔 데몬·손목 노드 올리기(백업, 바뀐 파일 목록) → 확인. 팔은 안 움직임 |
| `limo_arm.sh check` | 드라이버·데몬·rosbridge 9092·손목 노드·`/ts/arm/status` 확인 |
| `limo_arm.sh v <명령> 이름=값 ..` | 손목 노드 명령. 진행을 찍고, 끝나면 결과 JSON (예: `v get object=plate`, `v taught_pick preset=cup_2 tries=3`) |
| `limo_arm.sh stop` | 팔 멈춤 (`/ts/arm/stop`). `v` 가 도는 중 Ctrl+C 도 같음 |
| `limo_arm.sh torque off` / `on` | 손으로 가르치기. `off` 는 y 확인을 받는다 (팔이 떨어짐). `on` 은 먼저 목표를 지금 자세로 맞춘 뒤 힘을 넣는다 |

- `vision_cli.py` 는 physical_ai_server 컨테이너 안에서 돈다. 데스크탑의 가짜 손목 노드로 보내기 → 진행 표시 → 결과를 확인했다. LIMO 에서는 아직 안 돌려 봤다.
- 인자는 ssh 너머에서 따옴표가 깨지지 않게 base64 로 넘긴다.

### 9-18. 이어 받기 대기열과 단계 이벤트 (11/19, 임시책 C1·C2)
- **이어 받기 대기열 1개 (C1):** `chain: true` 이고 `end: hold` 인 traj 는 시작한 때부터 다음 traj 하나를 받아 둔다. 예전에는 hold 창이 열린 뒤에만 받았다.
  - 그래서 노드가 쥐기 단계가 끝나기 전에 다음 traj 를 보내도 거부되지 않고, hold 에 들어가자마자 이어 간다.
  - 앞 traj 가 실패하거나 멈추면 받아 둔 traj 는 실행하지 않는다. 대신 그 id 로 `{"ok": false, "code": 2, "chain_refused": true, "why": "앞 traj (id=..) 가 끝까지 못 가서 .. 이어 받기 취소"}` 를 `/ts/arm/result` 에 낸다.
  - `/ts/arm/status` 에 `chain_open`(받는 중인가)과 `chain_queued`(받아 둔 id)를 넣었다.
- **단계 이벤트 (C2):** `/ts/arm/events` (`std_msgs/String`, JSON 한 줄씩). 모든 줄에 `id`(traj id)와 `t`(유닉스 초)가 들어간다.

| phase | 언제 | 그 밖의 칸 |
|---|---|---|
| `start` | traj 시작 | `n_steps`, `chain` |
| `step_start` | 단계 시작 | `i`, `op` (A 팔, G 그리퍼, J 쥠 확인, W 기다림), `tag`, 그리퍼면 `g`·`closing` |
| `step_end` | 단계 끝 | 위와 같음 + `ok`, `elapsed_s`, `why`, `g`(지금 그리퍼 값), `judge`(닫은 뒤 쥠 판단) |
| `hold` | 끝 자세에서 기다리기 시작 | `hold_s`, `queued`(받아 둔 다음 traj id) |
| `end` | traj 끝 | `ok`, `code`, `chained`, `fold_done`, `holding_object` |

- 가짜 팔 검사에서 확인했다: 14n1 은 움직이는 중에 보낸 traj 가 거부 없이 이어지는지와 이벤트 순서, 14n2 는 앞 traj 를 멈추면 받아 둔 traj 에 거부 결과가 가는지다.

### 9-19. 실행기용 순간 알림과 요청 대기열 (손목 노드, 11/19 실행기 요청)
**목적:** 실행기가 팔 동작과 주행을 안전하게 겹치게 한다. 그래서 잡음·놓음·비킴 순간을 따로 알리고, 바쁠 때 온 명령도 거절하지 않고 하나는 받아 둔다.

**토픽:** `/ts/arm/vision_events` (`std_msgs/String`, JSON 한 줄씩).
- 모든 줄에 `id`(실행기가 보낸 요청 id), `phase`, `t`(유닉스 초)가 들어간다. 팔 쪽 줄에는 `traj`(데몬 traj id)도 있다.
- 같은 내용이 5 Hz `/ts/arm/vision` 의 `phase`(마지막), `phases`(지금까지)에도 들어간다. 그리고 요청이 끝나면 결과 JSON 의 `phases` 에 모두 남는다.

| phase | 언제 | 칸 | 실행기가 할 수 있는 것 |
|---|---|---|---|
| `queued` | 바쁠 때 온 요청을 받아 둠 (하나까지) | `after` (지금 처리 중인 id) | 기다리면 지금 것이 끝나는 대로 실행됨 |
| `refused` | 바쁘고 대기열도 참 | `why` (처리 중인 id, 몇 초째, 진행 메모, 받아 둔 id) | 나중에 다시 |
| `held` | 쥔 채 들어 올린 직후 (아직 식기함 위) | `held` (true/false/null), `grip` | false 면 곧 실패. 아직 주행 금지 |
| `grasped` | 쥔 채 운반 자세에 들어감 (`get` carry 모드, 손으로 가르친 들기) | `held` | 물건을 쥐고 있음 |
| `released` | 놓고 그리퍼를 연 순간 (팔은 아직 식탁 위) | `grip` | 다음 물건 준비. 아직 주행 금지 |
| `clear` | 팔이 가구에서 빠져 운반 자세나 접은 자세로 끝남 | — | **주행해도 됨** |

- `held` 의 판단 기준은 그리퍼 값이다 (접시 > −0.04, 컵 > 0.30). 숟가락·젓가락은 기준이 없어 `null` 이다.
- 팔 동작이 실패하면 `grasped`·`clear` 를 내지 않는다. 그때는 요청 결과(`ok: false`)와 `/ts/arm/status` 의 `busy: false` 를 보고 판단한다. 데몬이 실패 뒤 스스로 접는 데 몇 초 걸린다.
- 손목 노드는 데몬의 `/ts/arm/events`(9-18)를 받아 이 순간들로 바꾼다. 그래서 데몬과 손목 노드를 같이 올려야 한다 (`limo_arm.sh up`).
- 시험: 데스크탑에서 노드 함수를 직접 불러 확인했다. 잡기(carry) → held·grasped·clear, 놓기 → released·clear, 실패 → 알림 없음, 바쁠 때 첫째는 queued·둘째는 이유와 함께 refused, 끝나면 받아 둔 것을 바로 실행. LIMO 에서는 아직이다.

### 9-20. 숟가락·젓가락 방향 맞추기 준비 (OBB, 11/19, 모델 없음)
**결론:** 방향 상자(OBB) 모델만 넣으면, 손으로 가르친 경로가 물체 방향에 맞춰 손목(joint5)을 돌려 잡는다. 지금은 OBB 모델이 없어서 쓰이지 않는다.
- **방향 읽기:** 손목 노드는 YOLO 결과에 `obb` 가 있으면 긴 축 각도 `angle` (rad, 화면 기준, (−π/2, π/2])를 특징에 넣는다. 숟가락·젓가락은 앞뒤가 같다고 보고 180° 를 같은 것으로 둔다.
- **기준 잴 때 (`taught_calib`):** 기준 화면의 각도를 적고, 손목을 `probe_q5` (기본 0.3 rad) 돌려 화면 각도가 얼마나 변하는지 잰다 (`see.q5_gain`). 카메라가 그리퍼에 붙어 같이 돌지만 그리퍼 축에서 49° 기울어 있어서, 1:1 로 두지 않고 잰 비율을 쓴다.
- **잡을 때 (`taught_pick`):** 각도 차 × 비율만큼 pre 에서 손목을 미리 돌리고 내려간다. 들어 올릴 때와 물러날 때도 돌린 손목을 그대로 유지한다.
- **모델 바꾸기:** LIMO 에서 `WV_SPOON_MODEL`, `WV_CHOP_MODEL` (그리고 `*_IMGSZ`)로 파일 이름만 준다. 모델 파일은 `/tmp/wy_yolo/models/` 에 둔다.
- **시험:** 가짜 OBB 결과로 각도 읽기·접기·손목 보정 부호를 확인했다. 계획 검사로 손목을 ±0.5~2.0 rad 돌린 잡기도 통과했다. 실물과 모델은 아직이다.
- **실물에서 할 일 (확인 필요):** 손목 사진으로 OBB 학습용 사진을 모은다 (여러 방향·위치, `limo_tools/cam_burst.py`). 학습은 메인 세션 몫인지 정해야 한다.

### 9-21. 멈췄으면 도착 (`arrive: settled`, 11/19, 임시책 A1·E3, 기본은 꺼짐)
**결론:** traj 요청에 `"arrive": "settled"` 를 주면, 다음 셋을 모두 만족할 때 도착으로 본다. 그래서 처짐 때문에 목표와 허용 오차(tol)보다 더 차이 나도, 시간 초과로 실패하지 않는다.
1. 요청 시간이 지났다.
2. 팔이 실제로 멈췄다. 관절 속도가 `settle_v` (0.03 rad/s) 아래인 상태가 0.3 s 이어진다.
3. 오차가 안전 한계 `tol × settled_tol_mult` (3배) 안이다.

- 그 오차는 결과 단계의 `steady_err` (관절별 실제 − 목표)로 남는다. 이것을 자세마다 모으면 처짐 표가 되고, 다음에는 목표에 미리 더해 보상할 수 있다 (A1 ② 단계).
- **기본은 꺼짐:** 손이 물건에 막혀 멈춘 것도 '멈춤' 이라, 오차가 크면 막힌 것을 도착으로 볼 위험이 있다. 그래서 요청이나 자세 파일(`"arrive": "settled"`, `visual_req._taught_req` 가 넘김)에서 고를 때만 쓴다.
- **시험:** 가짜 팔 검사 14o. 손목이 0.12 덜 가는 가짜 팔에서 tol 0.05 로 보내면, 기본은 시간 초과로 실패한다. 반면 settled 는 1.3 s 에 도착하고 `steady_err` 손목 0.12 를 남긴다.
- **내일 실물 (리드 결정):** 컵 잡기 결과의 오차를 먼저 본다 (`limo_arm.sh v taught_pick ...` 뒤 데몬 로그의 err). 처짐이 tol 근처라 단계가 시간 초과로 실패하면, `cup_2_taught.json` 에 `"arrive": "settled"` 를 넣을지 정한다.

### 9-22. 식기 목록·마커와 식기함 어디서든 집기 (11/19 메인·팀장·리드 요청, `scripts/object_markers.py`)
RViz 와 휴대폰 앱에서 손목 카메라가 본 식기를 고르고, 고른 물체를 집는다. 모든 위치 계산은 팔 좌표(omx_ik)에서 한다. 팔 좌표는 base_link 와 같다 (센서 컨테이너 `arm_tf` 의 z 0.06 = omx_ik `MOUNT_Z` 0.06).

**토픽 (도메인 53, 프레임 odom):**
- `/ts/arm/objects` (`std_msgs/String` JSON, 2 Hz): `{"t", "frame", "objects": [{"id": "paper_cup#3", "kind", "name", "conf", "xyz", "yaw", "frame", "state": "seen|held|placed", "where": "holder|gripper|table", "age_s"}]}`
- `/ts/arm/object_markers` (`visualization_msgs/MarkerArray`): ns 는 물체 id 와 같다. id 0 은 도형, id 1 은 TEXT 라벨(id + 이름 + conf)이다. 본 물체 마커는 찍을 때만 나오고 lifetime 3 s 다. 쥔 물체(5 Hz, FK 손끝을 따라감)와 놓은 물체(계속 남음)는 늘 나온다.
- odom 변환은 노드 안에서 TF 로 한다. TF 가 없으면 base_link 로 내고 '확인 필요' 경고를 남긴다.

**위치:** 전체 보기 자세(overview_ref.json 의 `q` 에서 0.08 rad 안)에서 찍은 YOLO 상자만 쓴다. 상자 가운데에서 렌즈 왜곡을 빼고, `map_u` 로 바꿔 base_link x, y 를 얻는다. 높이는 식기함 판 위다.

**id 붙이기:**
1. 같은 종류가 odom 3 cm 안에 있으면 같은 물체로 본다.
2. 남은 것끼리는 10 cm 안에서 가장 가까운 쌍을 같은 물체로 본다 (다시 주차하면 odom 이 밀리므로).
3. 그래도 남은 검출은 새 id 를 받는다.
- 같은 종류를 찍었는데 두 번 연속 안 보이면 목록에서 뺀다.
- 본 물체는 목록에 600 s 남는다 (120 s 였는데 실물에서 집기·놓기 한 번 뒤 다른 물체가 빠짐).

**명령:**
- `{"cmd": "scan"}`: 팔을 전체 보기 자세로 보내 사진 한 장을 찍고, 2 s 뒤 데몬이 스스로 접는다. 네 모델은 그 사진에 접힌 동안 돌린다. 결과는 `counts` (종류별 수)와 `seen` (id 목록)이다.
- `{"cmd": "get", "object_id": "paper_cup#3"}`: 그 물체를 집는다 (지금은 종이컵만, 가르친 쥐기 자세가 컵뿐이라서).
  1. 저장한 odom 자리를 지금 base_link 로 바꾼다.
  2. 전체 보기 사진에서 6 cm 안의 같은 종류 상자를 다시 찾는다.
  3. 기준 자리가 가장 가까운 가르친 쥐기 자세(`*_taught.json` grasp_ref)를 그 자리만큼 옮긴다 (`shift_by_world`: 숙임·손목 굴림 그대로).
  4. 기존 overview_pick 과 같은 순서로 내려가 확인하고 쥔다.
  - 숙임과 굴림이 같으므로, 컵이 제자리에 있으면 쥐기 직전 손목 사진이 가르친 기준 사진과 같게 보인다. 그래서 쥐기 확인을 식기함 어디서든 그대로 쓴다.
  - 기준 자리는 FK 손끝이 아니라 그 자세의 기준 화면 점을 `map_u` 로 바꾼 값이다. 기존 방식과 같은 원점을 써야 같은 정확도가 나온다.
- **집지 않는 경우:**
  - 옆 물체가 8 cm 안에 있으면 손가락이 부딪힐 수 있어 집지 않는다.
  - 팔이 안 닿으면 `need_move` 를 낸다 (팔 축에서의 거리 − 약 0.33 m 만큼 LIMO 가 다가가야 함, 추정).
  - `need_move.along_x_m` (메인 요청, 식기함 옆면 평행 주차용): 옆면을 따라 앞(+)/뒤(−)로 이만큼 가면 닿는 가장 작은 이동이다. 실제 IK(쥐기·14 cm 위·높이 들기)로 1 cm 씩 찾는다. `along_x_to_taught_m` 은 가장 가까운 가르친 자리와 앞뒤가 같아지는 이동이다 (가장 검증된 자리). 앞뒤로 40 cm 안에서 안 닿으면(옆으로 너무 멂) None 이다.
  - 같은 값이 `scan` 결과 `reach` 와 `/ts/arm/objects` 의 컵마다 `reach` {ok, along_x_m, along_x_to_taught_m} 에도 들어간다. 찍은 순간의 주차 자리 기준이라 LIMO 가 움직이면 다시 scan 해야 한다.
  - 컵 쥐는 숙임의 도달은 팔 축에서 약 0.33~0.36 m 다 (격자 계산). 화면의 컵 줄(base_link y 0.10~0.38 m)은 닿고, 접시 줄(y 0.47 m)은 안 닿는다.
- **쥐기 확인이 어긋나면 (모든 overview_pick):** 어긋난 px 를 손-눈 보정(hand_eye.json)의 야코비안으로 바닥 이동량으로 바꿔 다음 시도에 더한다 (3 cm 넘으면 버림). 전에는 같은 자리로 다시 가서 같은 결과가 났다.

**크기:** 종이컵 CYLINDER 7×9.2 cm, 접시 지름 14 cm (`environment.yaml` 실측). 숟가락 16×3×1 cm, 젓가락 21×1.5×1 cm 는 추정이다 (확인 필요).

**확인한 것 (데스크탑 가짜 노드 + 움직이는 가짜 TF):**
- TF 받기 전에 저장된 물체가 받은 뒤에도 같은 id 를 유지했다.
- 3 px 밀림과 다시 주차 5 cm 에서도 같은 id 였다.
- 두 번 안 보이면 빠졌고, 다시 놓으면 새 id 를 받았다.
- 목표 물체 다시 찾기, 옆 물체 거리 거부, 안 닿을 때 `need_move`, 쥠 → 놓음(table), JSON 형식이 맞았다.

**실물 시험 (11/19 21:10~21:18, 리드 옆, 메인이 바퀴를 멈춘 동안):**
- `scan` (17 s): 처음에는 컵 4·접시 2 로 나왔다. 컵 모델이 접시 두 장을 컵으로 잡은 것이었다 (0.71·0.69). 접시 자리 거르기(4.5 cm)를 넣은 뒤 다시 하니 (14 s) 실제와 같이 흰 컵 2·접시 2 였다. 수저통 안 수저는 숟가락·젓가락 모델이 못 잡았다.
- `get object_id=paper_cup#1` (57 s): 가르친 cup_2 자리에서 (−6.2, +2.3) cm 떨어진 컵이었는데 **첫 시도에 쥐었다**. 쥐기 직전 확인 어긋남 (3.9, 1.5) mm, 그리퍼 0.21.
- 이어 `overview_place preset=cup_1` (37 s): 놓고 팔 접힘까지 끝났다. 목록에서 그 id 가 placed·holder 로 바뀌었다.
- 오른쪽 위 컵(#4)은 옆으로 0.48 m 라 안 닿음(along_x_m None)으로 나왔다.
- 팔 온도: 데몬 경보가 'unknown'(온도 값이 안 옴)이라 ID12 온도는 확인하지 못했다. 팔은 몇 초씩만 뻗었다.

**아직 확인 필요:**
- `scan` 결과의 위치가 실제 자리와 맞는지.
- 가르친 자리에서 3 cm 넘게 떨어진 컵에서 쥐기 확인이 통과하는지 (팔 처짐이 자리마다 달라서).
- 손-눈 보정 다시 맞추기의 부호와 크기 (데스크탑 계산으로는 화면 30 px 가 약 3 mm 다).

### 9-23. 팔 모터 온도 읽기와 경보 기준 (11/19 메인 요청·리드 결정)
- **왜:** 데몬 경보가 'unknown' 이었다. ID12 과부하 이력이 있는데 온도를 못 읽고 있었다. 원인은 팔 드라이버 설정(`open_manipulator` 컨테이너 `/root/ros2_ws/src/open_manipulator/open_manipulator_description/ros2_control/omx_f.ros2_control.xacro`)의 dxl11~16 에 `Present Temperature`·`Hardware Error Status` 상태 항목이 없어서, `/dynamic_joint_states` 에 값이 안 나왔기 때문이다. 데몬은 이미 그 토픽에서 두 값을 기다리고 있었다.
- **고친 것:** 6개 모터의 `Present Velocity` 다음 줄에 두 항목을 넣었다 (모터 모델 파일: 주소 146 Present Temperature, 70 Hardware Error Status). 원본은 LIMO `~/ts_backup/temp_2121/omx_f.ros2_control.xacro.orig` 에 있다. ROBOTIS 컨테이너 안의 파일이라 저장소에는 없다. 컨테이너를 새로 만들면 다시 넣어야 한다.
- **서비스로 읽기는 안 됨:** `/dynamixel_hardware_interface/get_dxl_data` 로 읽어 보니 시간 초과였다. 그래서 드라이버 주기 읽기에 넣었다.
- **경보 기준 (리드 결정, 메인 제안):**
  - 45 °C 이상은 경고만 낸다: status `alarm.state = warn`, `warnings`, 실행은 그대로.
  - 55 °C 이상은 새 실행을 거부하고, 실행 중이면 멈추고 접는다.
  - 52 °C 이하로 식으면 풀린다.
  - 예전 규칙은 45 °C 에서 멈춤이었다. XL430·XL330 기본 온도 상한은 72 °C 다.
- **status:** `/ts/arm/status` 의 `alarm` 에 `temp_c` (모터별), `temp_max_c`, `warnings`, `temp_warn_c` 45, `temp_stop_c` 55 가 들어간다.
- **시험:** 가짜 팔 검사의 온도 항목(13c0·13c·13d·13e·14h)이 새 기준으로 통과했다. 14c·14d 실패는 11/19 상태 기록에 이미 있던 것으로, 온도와 무관하다 (쥔 채 접지 않음 규칙).

### 9-24. 팔을 끄기 전에 내려놓기 (`scripts/arm_safe_stop.sh`, `limo_boot.sh restart-arm`, 11/19 메인 요청)
- **왜:** 팔 드라이버를 끄면 모터 힘이 빠져 팔이 떨어졌다 (접힌 자세 joint2 −0.78 → 쉬는 자세). 컵·사람·팔이 다칠 수 있다.
- **순서 (LIMO 호스트에서 `bash ~/ts_sim/scripts/arm_safe_stop.sh [--kill] [--force]`):**
  1. 데몬 상태를 본다. 바쁘면 stop 하고, 데몬이 접기를 끝낼 때까지 기다린다.
  2. 무언가 쥐고 있으면(그리퍼 0.2~0.55) 그만둔다. 먼저 놓아야 한다.
  3. 내려놓기 자세 `[0, −1.64, 1.66, 1.15, 0]` 으로 6 s 에 걸쳐 천천히 간다. 데몬이 도착을 확인한다.
  4. `--kill` 이면 손목 노드 → rosbridge 9092 → 데몬 → 팔 드라이버 순서로 끈다.
- **내려놓기 자세:** 11/19 21:29 드라이버를 다시 켰을 때 힘 없이 쉰 자세 `[−0.015, −1.657, 1.689, 1.146]` 에 맞췄다. 그래서 끌 때 남는 낙하는 관절마다 0.03 rad 안이다. 바꾸려면 환경 변수 `ARM_REST_Q`.
- **그만두는 경우:** 데몬이 응답하지 않을 때(3), 쥐고 있을 때(4), 내려놓기가 거부되거나 실패할 때(5)는 끄지 않는다. 리드가 팔을 손으로 받치고 있을 때만 `--force` 를 쓴다.
- **드라이버를 끄는 길은 이것 하나:** 팔 쪽을 다시 켤 때는 `bash ~/ts_sim/scripts/limo_boot.sh restart-arm` 을 쓴다 (안전 끄기 → 팔 쪽만 켜기). 다른 스크립트는 드라이버를 끄지 않는다 (11/19 찾아봄).
- **⚠ LIMO 전원 끄기 전에 꼭 (팀 공지 11/19):** LIMO 호스트에서 `bash ~/ts_sim/scripts/arm_safe_stop.sh` 를 실행한다. "내려놓기 도착" 이 뜬 뒤에 전원을 끈다. 전원 스위치는 하드웨어라 소프트웨어로 막을 수 없다. 그냥 끄면 팔 토크가 빠져 떨어질 수 있다.
- **팔 드라이버만 다시 켤 때:** `bash ~/ts_sim/scripts/limo_boot.sh restart-arm` 을 쓴다.
- **실물 첫 시험 (11/19 21:40, 메인이 전원 끄기 전에 실행):** `arm_safe_stop.sh` (끄지 않음) 로 내려놓기 자세에 도착했다. q [−0.0, −1.6552, 1.6843, 1.152, 0.0123] 이다. 아직 확인 못 한 것은 `--kill` 과 `restart-arm` 경로, 그리고 끈 뒤 남는 낙하량이다.

### 9-25. 팔 rosbridge 9092 막기 (11/19 메인 요청)
- **왜:** 9092 는 모든 주소(0.0.0.0)에서 받았고 보내기·받기 구분이 없었다. 그래서 같은 학교 와이파이의 누구나 팔 명령 토픽에 보낼 수 있었다. 폰 앱은 메인의 9093(허용 목록) → `/ts/fetch` → 실행기를 거치므로, 9092 는 데스크탑 MCP·도구용으로만 남긴다.
- **바꾼 것 (`scripts/rb9092.sh`, 메인 9093 `rosbridge_app.yaml` 과 같은 방식):**
  - 보내기는 `/ts/arm/run`·`traj`·`stop`·`vision_req` 넷만이다. 넷 다 데몬 또는 손목 노드의 검사를 거친다.
  - 받기는 `/ts/arm/*` 와 관절 상태다.
  - 서비스는 `/rosapi_9092/*`·`/rosapi/*` 만이고, 액션·파라미터는 모두 막는다 (빈 목록 `[]` 은 판에 따라 '검사 안 함' 이라 쓰지 않는다).
  - 주소는 LIMO Tailscale 주소에만 묶는다 (`limo_boot.sh`·`deploy_arm_daemon.sh` 가 `RB_ADDR` 로 넘김). 못 구하면 127.0.0.1 이다.
- **실물 확인 (11/19 21:39):**
  - 9092 는 100.74.196.60 에서만 듣고, 와이파이 주소(172.17.50.175)로는 연결이 거부됐다.
  - 받기 `/ts/arm/status` 는 됐다.
  - 허용 밖 `/ts/denied_test` 보내기는 rosbridge 가 "No match found for topic, cancelling publish" 로 버렸고, 토픽이 생기지 않았다.
  - 허용 밖 서비스도 거부됐다.
- **다음에 LIMO 를 켜면:** rosapi 서비스 이름을 고친 rb9092.sh 를 다시 올려야 한다 (`docker cp` → `/root/rb9092.sh`, 그 뒤 `rb9092.sh stop/start`). 11/19 에 올린 판은 `/rosapi/*` 만 허용이라, MCP 의 토픽 목록 묻기가 막힐 수 있다 (확인 필요).
