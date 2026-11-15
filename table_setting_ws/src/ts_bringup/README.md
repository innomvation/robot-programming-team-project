# ts_bringup

> **요약:** Sprint 01(10/26~11/2) 데모용 통합 launch다. Webots 월드 쪽(LIMO + SLAM)과 Gazebo 팔 쪽(OMX-F + MoveIt)을 `part`로 골라 켠다.
> 지금 시뮬은 Webots 하나에 LIMO와 팔을 합친 [`ts_webots_sim`](../ts_webots_sim/README.md)을 쓰고, Gazebo 팔 단독 시뮬은 10/29부터 쓰지 않는다 ([설계 개요](../../../docs/design/overview.md) "기술 스택").
> 작성: 권혁신 ([PR #9](https://github.com/innomvation/robot-programming-team-project/pull/9)). 아래 표의 패키지 담당 이름은 11/8 재분배 기준이다.

자리 세팅 로봇을 한 번에 실행하는 launch 모음. 팀원 패키지가 아직 없어도 멈추지 않고 **건너뛴다** (경고 한 줄).

## Sprint 01 데모 (11/2)

Webots(LIMO)와 Gazebo(OMX 팔)는 각자 `/clock`을 내보내므로 **한 번에 켜지 않는다.** `part`로 고른다.

```bash
# 월드 쪽: 식당 맵 + SLAM(cartographer) + (있으면) 의자·식탁 인식
ros2 launch ts_bringup sprint01_demo.launch.py part:=world
ros2 launch ts_bringup sprint01_demo.launch.py part:=world webots_world:=/절대/경로/restaurant1.wbt

# 팔 쪽: Gazebo OMX-F + MoveIt 2 + (있으면) 젓가락 집기
ros2 launch ts_bringup sprint01_demo.launch.py part:=arm
```

따로 켜고 싶으면 `sim_world.launch.py`, `sim_arm.launch.py`를 직접 실행한다. 인자는 `--show-args`로 본다.

## 빌드와 source 순서

```bash
cd table_setting_ws
colcon build --packages-select ts_bringup --symlink-install
```

| 쪽 | 먼저 source 할 것 |
|---|---|
| 팔 | `/opt/ros/jazzy` → `~/omx_ws/install` (설치: [`docs/setup/omx_sim.md`](../../../docs/setup/omx_sim.md)) → `table_setting_ws/install` |
| 월드 | `/opt/ros/jazzy` → Webots 드라이버 워크스페이스 → `webots_ros2_limo` 워크스페이스 → `table_setting_ws/install` |

월드 쪽 주의: 교수님 `webots_ros2_limo`는 Humble 기준이다. Jazzy에서는 팀장 PC에 포팅한 버전(TwistStamped, Nav2 플러그인 이름)으로 확인했다. 팀 공유 방법은 **확인 필요**.

## 팀원 패키지 연결 규칙

각 패키지에 **`launch/<패키지이름>.launch.py`** 하나를 두면 여기서 자동으로 포함한다.

| 패키지 | 포함되는 곳 | 끄는 인자 |
|---|---|---|
| `ts_perception` (김정후) | `sim_world.launch.py` | `perception:=false` |
| `ts_manipulation` (김정후) | `sim_arm.launch.py` | `manipulation:=false` |

담당은 11/8 재분배 기준이다 (김정후 "팔 + 눈"). 출처: [`docs/status/2026-11-06-demo-scenario.md` 4-1절](https://github.com/innomvation/robot-programming-team-project/blob/docs/lead-scenario-schedule/docs/status/2026-11-06-demo-scenario.md) (PR #40에서 합치는 중). 그 전에는 `ts_manipulation`이 송우주 담당이었다.

## 확인한 것 (2026-10-28, 팀장 데스크탑, Jazzy)

- `part:=arm`: Gazebo에 팔이 뜨고 `/joint_states`에 관절 7개, MoveIt "You can start planning now!" 까지 확인
- `part:=world`: Webots LIMO, `/scan` 약 9.5Hz, cartographer `/map`, `/camera/color/image_raw` 확인
- 두 경우 모두 `ts_perception`, `ts_manipulation`이 없어서 건너뛴다는 메시지가 정상으로 나옴
