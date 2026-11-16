# 시뮬 코드로 실물 LIMO 움직이기 (따라 하기)

통합 시뮬(Webots LIMO + OMX-F, `table_setting_ws/src/ts_webots_sim`)에서 쓰는 스크립트를 **그대로** 실물 LIMO 에서 돌리는 방법.
스크립트는 `scripts/robot_io.py` 하나를 거쳐 명령을 보내고, `ROBOT_MODE=sim|real` 로 보낼 곳만 바뀐다. 2026-11-02 실물에서 확인한 순서다.

## 0. 개념 3개
| 말 | 뜻 |
|---|---|
| `ROBOT_MODE=real` | 시뮬 대신 실물 토픽(`/cmd_vel`, `/odom`, 팔 컨트롤러)으로 보낸다. 속도 제한이 느려진다 (0.04 m/s, 0.25 rad/s, 팔 시간 ×1.5) |
| `DRY_RUN=1` | **드라이 런 = 리허설.** 아무것도 보내지 않고 보낼 명령만 화면에 찍는다. 실물에서는 항상 이것부터 |
| `fastdds_udp.xml` | LIMO 안의 Humble(본체, 우리 스크립트)과 Jazzy(팔 Docker)는 공유 메모리로는 데이터가 안 넘어간다 → UDP 로만 통신하게 하는 설정 |

## 1. 준비 (LIMO)
1. **바퀴를 띄우거나** 앞에 1 m 이상 비운다. 팔 주변을 비운다. 처음에는 리더 팔 USB 를 뽑아 둔다 (리더가 켜지면 팔로워가 리더를 따라감).
2. 데스크탑/노트북에서 LIMO 에 접속: `tailscale ssh wego@100.74.196.60` (같은 Wi‑Fi 면 `ssh wego@<LIMO IP>`).
3. 스크립트를 LIMO 로 복사 (저장소 루트에서):
   ```bash
   tar -C table_setting_ws/src/ts_webots_sim -czf - scripts config | ssh wego@<LIMO> 'mkdir -p ~/ts_sim && tar -C ~/ts_sim -xzf -'
   ```
4. **주행 드라이버** 켜기 (LIMO 터미널 1, `wego_ws` 는 실행만, 수정 금지):
   ```bash
   source /opt/ros/humble/setup.bash && source ~/wego_ws/install/setup.bash
   ros2 launch limo_base limo_base.launch.py
   ```
5. **팔로워 팔** 켜기 (LIMO 터미널 2):
   ```bash
   docker exec -it open_manipulator bash
   ros2 launch open_manipulator_bringup omx_f_follower_ai.launch.py   # 팔로워만. 켜도 팔은 안 움직인다
   ```
6. 확인 (LIMO 터미널 3): `ros2 topic list` 에 `/cmd_vel`, `/odom`, `/leader/joint_trajectory`, `/joint_states` 가 보이면 OK.

## 2. 환경 설정 (LIMO 터미널 3, 매번)
```bash
cd ~/ts_sim && source /opt/ros/humble/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/config/fastdds_udp.xml   # Humble ↔ Jazzy 팔 (없으면 팔이 안 움직임)
export ROBOT_MODE=real
export RIO_ARM_TOPIC=/leader/joint_trajectory RIO_GRIPPER=arm_joint  # omx_f_follower_ai 로 켰을 때
```
- `run_one_chopstick.sh` 는 위 설정을 real 모드에서 자동으로 한다 (`RIO_GRIPPER=arm_joint` 만 주면 팔 토픽도 자동).
- 첫 동작 전에 `yes` 를 묻는다. 스크립트 하나씩 시험할 때 매번 묻지 않게 하려면 `export REAL_CONFIRMED=1`.

## 3. 하나씩 시험 (항상 DRY_RUN=1 먼저)
| 무엇 | 명령 | 11-02 결과 |
|---|---|---|
| 앞으로 10 cm | `DRY_RUN=1 python3 scripts/drive_distance.py 0.10` → 괜찮으면 `DRY_RUN` 빼고 | odom 0.1055 m |
| 제자리 회전 | `python3 scripts/turn_angle.py 30` (도) | (안 해 봄) |
| 팔 자세 (joint1..5, rad, 시간 s) | `python3 scripts/arm_move.py "[0, 0, 0, 0, 0]" 3` | 아래 표 |
| 그리퍼 (+ = 벌림, 최대 0.70) | `python3 scripts/gripper_cmd.py 0.5` / `0.0` | 0.50 / 0.01 |
| 지금 위치 | `python3 scripts/odom_pose.py` | |
| **즉시 정지** | `python3 scripts/robot_io.py stop` (또는 실행 중 Ctrl+C) | |

- 관절 한계 밖 자세, 그리퍼 0.70 초과는 스크립트가 **거부**한다 (`REFUSED`).
- 실물 팔로워 한계 (11-02): 어깨 joint2 ≥ −1.69 rad, 손목 joint4 −1.82 ~ +1.52 rad (`docs/setup/limo_omx_teleop.md`).
- 팔만 여러 번 원격으로 시험할 때는 컨테이너 안에 켜 두는 **팔 명령 데몬**이 빠르다 (도착 판정, 결과 바로 받음, 개발용 — 시연 전에는 끔): `docs/setup/arm_daemon.md`

### 팔 자세 6개 — 실물과 시뮬에 같은 명령 (11-02)
| 명령 [j1..j5] | 실물 | 시뮬 |
|---|---|---|
| 팔 들기 [0, −0.6, 0.3, 0.3, 0] | [0.00, −0.59, 0.35, 0.44, 0.00] | [0, −0.6, 0.3, 0.3, 0] |
| 세우기 [0, 0, 0, 0, 0] | [0.00, 0.02, 0.07, 0.15, 0.01] | [0, 0, 0, 0, 0] |
| 몸통 왼쪽 [0.5, 0, 0, 0, 0] | [0.49, 0.05, 0.07, 0.16, 0.01] | (읽기 실패) |
| 몸통 오른쪽 [−0.5, 0, 0, 0, 0] | [−0.50, 0.07, 0.05, 0.11, 0.00] | (읽기 실패) |
| 앞으로 숙이기 [0, 0.3, 0.3, −0.6, 0] | [0.00, 0.33, 0.31, −0.46, 0.00] | [0, 0.3, 0.3, −0.6, 0] |
| 접기 [0, −1.5, 1.4, 1.2, 0] | [0.00, −1.50, 1.42, 1.21, 0.00] | [0, −1.5, 1.4, 1.2, 0] |
- 실물 오차는 대부분 0.05 rad 이하. 손목 joint4 는 0.1~0.15 rad 덜 감 (게인을 공장값으로 낮췄고 손목 0점이 약 9° 남아 있음) — 확인 필요.

## 4. 실물과 시뮬을 같이 움직이기
데스크탑에서 시뮬을 켠 채로 (`ts_webots_sim/README.md` 실행 절, 예: `ROS_DOMAIN_ID=110`), 같은 자세를 양쪽에 보낸다.
```bash
# 데스크탑 (시뮬)
source /opt/ros/jazzy/setup.bash && source ~/webots_ros2_ws/install/setup.bash && source ~/limo_ws/install/setup.bash
ROS_DOMAIN_ID=110 ROBOT_MODE=sim python3 scripts/arm_move.py "[0.5, 0, 0, 0, 0]" 4.5
# LIMO (실물, 2번 환경 설정 뒤) — 실물은 팔 시간 ×1.5 라 3 을 주면 4.5 s
python3 scripts/arm_move.py "[0.5, 0, 0, 0, 0]" 3
```

## 5. 젓가락 1개 전체 (11/5 데모)
1. 실물 환경을 재서 `config/environment.yaml` 에 넣고 시뮬로 확인: `TRIALS=3 bash scripts/check_one_chopstick.sh` (데스크탑)
2. LIMO 로 다시 복사 (1-3번)
3. 로봇을 출발 표시에 두고 주행 드라이버를 **다시 켜서** odom 을 0 으로
4. `DRY_RUN=1 RIO_GRIPPER=arm_joint bash scripts/run_one_chopstick.sh` — 11-02 LIMO 에서 명령 136개, 끝까지 DONE
5. `RIO_GRIPPER=arm_joint bash scripts/run_one_chopstick.sh` — `yes` 입력, Ctrl+C = 정지

## 끝낼 때
- 스크립트 Ctrl+C → 팔로워 launch Ctrl+C → 주행 드라이버 Ctrl+C.
- 팔로워를 끈 뒤 모터 토크가 남는 경우가 있었다 → 팔이 힘을 주고 있으면 `omx_tools/dxl_probe.py info` 로 torque 확인 (`docs/setup/limo_omx_teleop.md`).

## 문제가 생기면
| 증상 | 원인 / 해결 |
|---|---|
| 팔이 안 움직임, 에러 없음 | ① `FASTRTPS_DEFAULT_PROFILES_FILE` 안 넣음 ② follower_ai 인데 `RIO_ARM_TOPIC` 안 바꿈. `ros2 topic echo /joint_states` 가 비어 있으면 ① |
| `sequence size exceeds remaining buffer` | Humble↔Jazzy 사이 다른 메시지 하나가 안 맞는 경고. 동작에는 영향 없었음 |
| 바퀴가 안 돎 | 주행 드라이버 안 켬 / 배터리 / `ros2 topic info /cmd_vel` 에 구독자 1 인지 |
| `FAIL: odom does not start at (0,0,0)` | 주행 드라이버를 출발 위치에서 다시 켠다 (또는 `ALLOW_ODOM_OFFSET=1`) |
| 모터 빨간불 깜빡 | Overload. `docs/setup/limo_omx_teleop.md` "11-02" 절 |
