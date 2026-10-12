# robot-programming-team-project

로봇 프로그래밍 팀 프로젝트 저장소입니다.

## 현재 과제: py_bt_ros Homework

RViz에서 `/bt/goal_pose`로 목적지를 찍으면, 로봇이 아래 순서로 움직이도록 Behaviour Tree를 만든다.

1. 목적지로 이동 (`MoveToGoal`, Nav2 `/navigate_to_pose`)
2. 도착 후 사진 촬영 (`CaptureImage`, `/capture_image` 서비스)
3. 원래 위치로 복귀 (`Return`, Nav2 `/navigate_to_pose`)

## 문서

| 문서 | 내용 |
|---|---|
| [TEAM_ROLES.md](TEAM_ROLES.md) | 4인 업무 분담, 확정한 이름(Blackboard 키, 서비스, 노드, 브랜치) |
| [CONTRIBUTING.md](CONTRIBUTING.md) | 협업 규칙: 브랜치, 커밋 메시지, Pull Request |
| [TODO.md](TODO.md) | 할 일 체크리스트: 팀 준비, 공통, 역할별, 통합 테스트, 제출 |

## 폴더 구조 (예정)

```
.
├── scenarios/tb3_capture/   # py_bt_ros 시나리오: bt_nodes.py, default_bt.xml, config.yaml
├── capture_service/         # 사진 찍는 ROS 2 Service 패키지
├── docs/                    # 실행 매뉴얼, 시연 자료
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

작업 후 올리는 방법은 [CONTRIBUTING.md](CONTRIBUTING.md)에 있습니다.

## 개발 환경

- ROS 2 + Nav2, Webots Turtlebot3 (강의 "Nav2 Hello World" 세팅)
- py_bt_ros
