# 실행 매뉴얼

RViz에서 목적지를 찍으면 TurtleBot3가 **목적지로 이동 → 사진 촬영 → 처음 위치로 복귀**하는 Behaviour Tree를 실행하는 방법이다.

## 동작 확인한 환경

| 항목 | 버전 |
|---|---|
| OS | Ubuntu 24.04 |
| ROS 2 | Jazzy |
| 시뮬레이터 | Webots R2025a + `webots_ros2_turtlebot` (강의 "Nav2 Hello World" 세팅) |
| BT 프레임워크 | [py_bt_ros](https://github.com/inmo-jang/py_bt_ros) |

## Behaviour Tree

```
Sequence
├── GoalReceived      RViz에서 /bt/goal_pose로 새 목적지가 올 때까지 대기
├── SaveHomePose      /amcl_pose로 현재 위치를 Blackboard home_pose에 저장
├── MoveToGoal        Blackboard goal_pose로 이동 (Nav2 /navigate_to_pose)
├── Fallback
│   ├── CaptureImage  /capture_image 서비스 호출, 사진 저장
│   └── AlwaysSuccess 사진이 실패해도 복귀는 하도록
└── Return            Blackboard home_pose로 복귀 (Nav2 /navigate_to_pose)
```

한 번 끝나면 다시 `GoalReceived`에서 다음 목적지를 기다린다.

## 1. 준비 (처음 한 번)

### py_bt_ros 받기

```bash
cd ~
git clone https://github.com/inmo-jang/py_bt_ros.git
sudo apt install -y python3-pygame
```

### 시나리오 연결

이 저장소의 `scenarios/tb3_capture` 폴더를 py_bt_ros의 `scenarios` 안에 둔다. 복사해도 되고, 바로가기를 만들어도 된다.

```bash
ln -s <이 저장소 경로>/scenarios/tb3_capture ~/py_bt_ros/scenarios/tb3_capture
```

### 사진 서비스 빌드

`capture_service`는 ROS 2 패키지이므로 워크스페이스에서 빌드한다.

```bash
mkdir -p ~/ros2_ws/src
ln -s <이 저장소 경로>/capture_service ~/ros2_ws/src/capture_service
cd ~/ros2_ws
colcon build --packages-select capture_service --symlink-install
```

끝에 `Summary: 1 package finished`가 나오면 성공이다.

## 2. 실행 (터미널 3개)

### 터미널 1: Webots + Nav2 + RViz

```bash
cd ~/webots_ros2_ws
source install/local_setup.bash
ros2 launch webots_ros2_turtlebot robot_launch.py nav:=true
```

`Velocity command timed out. Braking.` 경고가 계속 나오는 것은 정상이다.

### RViz에 목적지 도구 추가

1. RViz 도구 막대 오른쪽 끝의 `+` 버튼을 누른다.
2. **SetGoal**을 고르고 OK를 누른다. 도구 막대에 **2D Goal Pose**가 생긴다.
3. 왼쪽 **Tool Properties**에서 2D Goal Pose의 **Topic**을 `/bt/goal_pose`로 바꾸고 Enter를 누른다.

원래 있던 **Nav2 Goal** 버튼은 BT를 거치지 않고 Nav2로 바로 보내므로 쓰지 않는다.

### 터미널 2: 사진 서비스

```bash
source ~/ros2_ws/install/setup.bash
ros2 run capture_service capture_image_server
```

`구독: /TurtleBot3Burger/front_camera/image_color, 서비스: /capture_image, 저장 위치: ...`가 나오면 준비된 것이다.

### 터미널 3: Behaviour Tree

```bash
cd ~/py_bt_ros
python3 main.py --config=scenarios/tb3_capture/config.yaml
```

## 3. 시연

1. RViz에서 **2D Goal Pose**를 누른다.
2. 지도의 빈 곳을 클릭한 채로 드래그했다가 놓는다. 클릭한 곳이 목적지, 드래그 방향이 도착 후 로봇이 바라볼 방향(사진 방향)이다.
3. 로봇이 이동 → 사진 → 복귀한다.

터미널 3에 아래 순서로 로그가 나오면 성공이다.

```
Goal received on /bt/goal_pose: frame=map, x=..., y=...
Home pose saved: frame=map, x=..., y=...
Sending goal to /navigate_to_pose
Nav2 goal succeeded
Photo saved: /home/<사용자>/bt_captures/capture_YYYYMMDD_HHMMSS.png
Return: sending home_pose to /navigate_to_pose
Return: succeeded: Nav2 return result: succeeded
```

사진은 `~/bt_captures/`에 저장된다.

## 문제 해결

| 증상 | 원인과 해결 |
|---|---|
| 목적지를 찍어도 BT 로그가 없다 | 2D Goal Pose의 Topic이 `/bt/goal_pose`가 아니다. `ros2 topic info /bt/goal_pose`에서 Publisher가 1개인지 확인한다 |
| 로봇은 가는데 사진·복귀를 안 한다 | Nav2 Goal 버튼이나 Topic `/goal_pose`로 찍었다. 위 도구 설정을 다시 한다 |
| `Photo capture failed` 또는 `/capture_image service unavailable` | 터미널 2의 사진 서비스가 꺼져 있다. 사진이 실패해도 로봇은 복귀한다 |
| `Nav2 goal failed: aborted`, 로봇이 멈칫거린다 | 컴퓨터 부하로 센서가 늦는 경우다 (`collision_monitor ... timestamps differ` 경고). 화면 녹화 등 무거운 프로그램을 끈다. 녹화는 GPU 인코딩(예: `ffmpeg ... -c:v h264_nvenc`)을 쓴다 |
| `ros2 run capture_service ...`가 패키지를 못 찾는다 | 빌드 후 `source ~/ros2_ws/install/setup.bash`를 하지 않았다 |
