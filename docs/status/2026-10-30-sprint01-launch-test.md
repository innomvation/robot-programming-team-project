# 2026-10-30 — Sprint 01 통합 launch 실행 확인 (유하민)

`dev`(6f3924f)의 `ts_bringup/launch/sprint01_demo.launch.py`를 유하민 노트북(Ubuntu 24.04 + Jazzy)에서 실행해 봤다. 코드는 고치지 않았다.

## part:=world — 동작함
- Webots LIMO, `robot_state_publisher`, 라이다·카메라 TF, `diffdrive_controller`가 뜬다.
- cartographer + RViz가 같이 뜨고 scan 10Hz, odom 50Hz를 받아 지도를 만든다.
- `ts_perception`은 아직 없어서 건너뜀 (의도한 동작).
- 경고: `/scan`에 QoS(RELIABILITY)가 안 맞는 구독이 하나 있다. cartographer는 scan을 정상으로 받으므로 SLAM에는 영향 없음. 어느 노드인지는 확인 필요.

## part:=arm — 동작함
- 처음에는 `open_manipulator_*`가 없어서 아무것도 안 켜졌다 → `docs/setup/omx_sim.md`대로 `~/omx_ws`에 설치.
  - 이 PC에서 빠져 있던 apt 패키지: `ros-jazzy-gz-ros2-control`, `ros-jazzy-moveit`, `ros-jazzy-moveit-configs-utils`, `ros-jazzy-warehouse-ros-sqlite`, `ros-jazzy-moveit-setup-assistant`, `ros-jazzy-realsense2-description`
- Gazebo, `move_group`, RViz가 뜨고 `arm_controller`·`gripper_controller`·`joint_state_broadcaster` 모두 active. `ts_manipulation`은 없어서 건너뜀.
- 움직여 봄 (`/joint_states`로 확인):

| 시험 | 목표 | 결과 |
|---|---|---|
| `/arm_controller/follow_joint_trajectory` 직접 | joint1~3 = 0.5, -0.3, 0.3 | SUCCEEDED, 0.4999 / -0.2999 / 0.2999 |
| MoveIt `/move_action` (계획 + 실행) | joint1 = -0.5, 나머지 0 | SUCCEEDED, joint1 = -0.491 |
| `/gripper_controller/gripper_cmd` | position 0.01 | SUCCEEDED, `reached_goal: true` |

- `part:=bad`처럼 잘못된 값을 주면 world/arm만 된다는 오류로 바로 멈춘다.

## 막힌 것 / 확인 필요
- `/rviz2_moveit` 노드가 같은 이름으로 2개 뜬다. 동작에는 문제없음. 원인 확인 필요.
- Ctrl+C로 끌 때 Gazebo·`move_group`이 바로 안 꺼져 SIGTERM/SIGKILL로 정리된다. 다시 켜기 전에 남은 프로세스가 없는지 확인할 것.
- `WEBOTS_HOME`이 설정돼 있지 않으면 경고 후 `/usr/local/webots`를 쓴다.
