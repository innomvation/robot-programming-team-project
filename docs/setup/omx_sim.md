# OMX-F 팔 시뮬레이션 설치 (Gazebo + MoveIt 2)

Sprint 01의 "젓가락 집어 식탁에 놓기(시뮬)"를 위한 환경. 팀장 데스크탑에서 2026-10-26에 설치해 Gazebo에 `omx_f` 팔이 뜨는 것까지 확인했다.

## 필요 환경

- **Ubuntu 24.04 + ROS 2 Jazzy** (`/opt/ros/jazzy`가 있어야 한다)
- OMX-F 공식 패키지는 `jazzy` 브랜치에만 있다. **Humble에서는 설치되지 않는다.**
- 디스크 약 3GB, 빌드 몇 분

## 설치 (한 번만)

```bash
cd <이 저장소>
bash scripts/setup_omx_jazzy.sh
```

스크립트가 하는 일 ([`scripts/setup_omx_jazzy.sh`](../../scripts/setup_omx_jazzy.sh)):

1. ROS 2 Jazzy가 있는지 확인
2. `apt`로 Gazebo 연동, ros2_control, MoveIt 2 등 설치 (**sudo 비밀번호를 묻는다**)
3. ROBOTIS 저장소 5개를 `~/omx_ws/src`에 `jazzy` 브랜치로 받기 (이미 있으면 건너뜀)
4. `rosdep`으로 나머지 의존성 설치 (카메라용 `librealsense2`는 시뮬에 필요 없어 제외)
5. 시뮬에 필요한 패키지까지만 빌드 (`open_manipulator_bringup`, `open_manipulator_moveit_config`)

설치 위치를 바꾸려면 `OMX_WS=~/다른/폴더 bash scripts/setup_omx_jazzy.sh`.
여러 번 실행해도 된다.

출처: ROBOTIS-GIT/open_manipulator의 `docker/Dockerfile`(jazzy)에서 시뮬에 필요한 부분만 뽑았다. 실물 팔, 카메라, Docker, zenoh는 뺐다.

## 실행

터미널을 새로 열 때마다 아래 두 줄을 먼저 한다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/omx_ws/install/setup.bash
```

**터미널 1: Gazebo에 팔 띄우기**

```bash
ros2 launch open_manipulator_bringup omx_f_gazebo.launch.py
```

**터미널 2: MoveIt 2 (경로 계획 + RViz)**

```bash
ros2 launch open_manipulator_moveit_config omx_f_moveit.launch.py use_sim:=true
```

- `use_sim:=true`: Gazebo 시간을 쓰라는 뜻. 빠뜨리면 계획한 동작이 실행되지 않을 수 있다.
- RViz의 MotionPlanning 패널에서 목표 자세를 끌어 놓고 Plan → Execute 하면 Gazebo의 팔이 움직인다.

## 확인

- Gazebo 창 왼쪽 Entity Tree에 `omx_f`가 보이면 설치 성공.
- MoveIt으로 팔 움직이기: 2026-10-30 유하민 노트북에서 시뮬로 확인했다. `/move_action`으로 joint1 = -0.5 목표를 계획·실행해 Gazebo 팔이 -0.491까지 움직였다. 자세한 기록은 `docs/status/2026-10-30-sprint01-launch-test.md`.

## 자주 생기는 문제

| 증상 | 원인과 해결 |
|---|---|
| `/opt/ros/jazzy 가 없습니다` | Jazzy가 아니다. Ubuntu 24.04에 ROS 2 Jazzy부터 설치한다 |
| 다른 ROS 패키지를 못 찾는다는 경고가 실행 중에 나온다 | `~/.bashrc`가 자동으로 불러오는 다른 워크스페이스에 끊긴 바로가기가 있다 (예: BT 과제 `capture_service`가 `archive/`로 옮겨지며 끊김). 바로가기를 다시 걸거나 지운다 |
| `rosdep init` 오류 | 이미 초기화된 경우다. 스크립트는 처음 한 번만 `init` 한다 |
| Webots LIMO와 동시에 켜면 이상하다 | 두 시뮬레이터가 각자 `/clock`을 내보낸다. **Sprint 01에서는 팔 시뮬과 LIMO 시뮬을 따로 실행한다** |
