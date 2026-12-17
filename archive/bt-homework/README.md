# BT 과제 (보관)

> **보관용 (BT 과제, 2026-10 제출).** 기말 프로젝트 이전의 py_bt_ros 과제 코드다. 내용과 이력은 그대로 두었고 폴더만 `archive/bt-homework/`로 옮겼다.
> 제출 시점 그대로의 상태는 태그 `bt-homework-submitted`로 볼 수 있다.
> 폴더를 옮겼으므로 `~/py_bt_ros/scenarios`나 `~/ros2_ws/src`에 걸어 둔 바로가기가 있으면 새 위치(`archive/bt-homework/...`)로 다시 걸어야 한다.

로봇 프로그래밍 팀 프로젝트 저장소입니다.

## 현재 과제: py_bt_ros Homework

RViz에서 `/bt/goal_pose`로 목적지를 찍으면, 로봇이 아래 순서로 움직이도록 Behaviour Tree를 만든다.

1. 목적지로 이동 (`MoveToGoal`, Nav2 `/navigate_to_pose`)
2. 도착 후 사진 촬영 (`CaptureImage`, `/capture_image` 서비스)
3. 원래 위치로 복귀 (`Return`, Nav2 `/navigate_to_pose`)

## 실행 방법

[docs/MANUAL.md](docs/MANUAL.md)에 준비, 실행, 시연, 문제 해결을 정리했다. 요약:

```bash
ros2 launch webots_ros2_turtlebot robot_launch.py nav:=true      # 터미널 1 (RViz 2D Goal Pose Topic → /bt/goal_pose)
ros2 run capture_service capture_image_server                    # 터미널 2
cd ~/py_bt_ros && python3 main.py --config=scenarios/tb3_capture/config.yaml   # 터미널 3
```

## 문서

| 문서 | 내용 |
|---|---|
| [docs/MANUAL.md](docs/MANUAL.md) | 실행 매뉴얼 |
| [TEAM_ROLES.md](TEAM_ROLES.md) | 4인 업무 분담, 확정한 이름(Blackboard 키, 서비스, 노드, 브랜치) |
| [CONTRIBUTING.md](../../CONTRIBUTING.md) | 협업 규칙: 브랜치, 커밋 메시지, Pull Request |
| [TODO.md](TODO.md) | 할 일 체크리스트: 팀 준비, 공통, 역할별, 통합 테스트, 제출 |

## 폴더 구조

```
.
├── scenarios/tb3_capture/   # py_bt_ros 시나리오: bt_nodes.py, default_bt.xml, config.yaml
├── capture_service/         # 사진 찍는 ROS 2 Service 패키지
├── docs/                    # 실행 매뉴얼(MANUAL.md), 역할별 설명
├── tests/                   # 단위 테스트
├── TEAM_ROLES.md
├── TODO.md
└── CONTRIBUTING.md
```

## 처음 시작하기

```bash
git clone https://github.com/innomvation/robot-programming-team-project.git
cd robot-programming-team-project
git switch -c feature/2-move      # 자기 브랜치 이름은 TEAM_ROLES.md 참고
```

작업 후 올리는 방법은 [CONTRIBUTING.md](../../CONTRIBUTING.md)에 있습니다.

## 개발 환경

- Ubuntu 24.04, ROS 2 Jazzy + Nav2, Webots R2025a Turtlebot3 (강의 "Nav2 Hello World" 세팅)
- py_bt_ros
