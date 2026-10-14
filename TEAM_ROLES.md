# py_bt_ros Homework 업무 분담 (4인)

과제: RViz에서 `/bt/goal_pose`로 목적지를 찍으면, 로봇이 목적지로 이동 → 사진 촬영 → 원래 위치로 복귀.

## 분담

| 담당 | 이름 | 맡는 일 | 결과물 | 혼자 테스트하는 방법 |
|---|---|---|---|---|
| 1번: 트리거·위치 | 김정후 | RViz에 SetGoal 도구 추가 후 토픽을 `/bt/goal_pose`로 변경. 목표 수신 여부를 확인하는 Condition 노드. 출발 전 처음 위치를 Blackboard에 저장. `MoveToGoal` Action 노드 (Nav2 `/navigate_to_pose`). 시나리오 폴더와 `config.yaml` 뼈대 | RViz 설정 파일, Condition 노드, 위치 저장 코드, `MoveToGoal`, 폴더 뼈대 | RViz에서 클릭하면 `goal_pose`, `home_pose`가 Blackboard에 들어가는지 로그로 확인 |
| 2번: 이동 | 송우주 | `Return` Action 노드 (`home_pose`로 이동, 1번의 `MoveToGoal` 참고). 이동 실패 처리 (갈 수 없는 목적지, Nav2 거부·취소) | `bt_nodes.py`의 `Return` 노드, 실패 처리 | Blackboard에 좌표를 직접 넣고 로봇이 가는지 확인 |
| 3번: 사진 | 유하민 | 사진 찍는 ROS Service 노드 (`/TurtleBot3Burger/front_camera/image_color` 수신 후 이미지 저장). BT의 `CaptureImage` 노드 (Service Client) | 별도 Service 노드, `bt_nodes.py`의 노드 1개 | `ros2 service call`로 사진 파일이 생기는지 확인 |
| 4번: 통합·문서 | 팀장 | git 저장소 생성과 병합 관리. `default_bt.xml`로 나무 조립. 전체 시나리오 테스트. 실행 매뉴얼과 시연 영상 | 저장소, 나무 XML, 매뉴얼, 영상 | 항상 `SUCCESS`를 돌려주는 가짜 노드로 나무 구조를 먼저 검증 |

최종 통합 테스트는 4명이 함께 한다.

> 10월 14일 조정: `MoveToGoal`은 1번(김정후)이 PR #2에서 이미 구현해 1번으로 옮겼다. 2번은 `Return`과 이동 실패 처리를 맡는다.

## 4명 모두 각자 할 일

- Webots Turtlebot3 + Nav2가 자기 PC에서 실행되는 상태 만들기
- py_bt_ros를 clone 해서 Simple Demo(turtlesim 예제) 실행해 보기
- `modules/base_bt_nodes_ros.py` 읽기

## 확정한 이름

| 항목 | 값 |
|---|---|
| Blackboard 키: 목적지 | `goal_pose` |
| Blackboard 키: 처음 위치 | `home_pose` |
| 사진 서비스 이름 | `/capture_image` |
| 사진 서비스 타입 | `std_srvs/srv/Trigger` |
| BT Condition 노드 (1번) | `GoalReceived` |
| BT Action 노드: 처음 위치 저장 (1번) | `SaveHomePose` |
| BT Action 노드: 이동 | `MoveToGoal` (1번), `Return` (2번) |
| BT Action 노드: 사진 (3번) | `CaptureImage` |
| 사진 Service 노드 (3번) | 패키지 `capture_service`, 노드 `capture_image_server` |
| 시나리오 폴더 | `scenarios/tb3_capture/` |
| 사진 저장 위치 | `~/bt_captures/` |
| 사진 파일 이름 | `capture_YYYYMMDD_HHMMSS.png` |
| 브랜치 이름 | `feature/1-trigger`, `feature/2-move`, `feature/3-capture`, `feature/4-integration` |

바꿔야 할 이유가 생기면 팀장에게 말하고 이 표를 먼저 고친다.

## 진행 순서

1. ~~1~3번 담당 정하기~~ (완료: 김정후 1번, 송우주 2번, 유하민 3번)
2. 4번이 저장소와 폴더 뼈대를 올림 (1번과 같이 정리)
3. 1, 2, 3번이 동시에 개발
4. 4번이 병합하고 4명이 함께 전체 시나리오 테스트
5. 매뉴얼과 영상 마무리

## 충돌 방지 규칙

- `bt_nodes.py`는 1, 2, 3번이 모두 고치는 파일이다. 각자 자기 클래스만 추가한다.
- 파일 상단의 `CUSTOM_ACTION_NODES`, `CUSTOM_CONDITION_NODES` 목록은 4번이 병합할 때 한 번에 정리한다.
- 각자 자기 브랜치에서 작업한다.

## 확인이 필요한 것

- 과제 페이지에 제출물과 배점이 적혀 있지 않다. 매뉴얼과 영상 제출 여부는 강의 공지로 확인한다.
- Blackboard에 값을 넣고 읽는 방법은 py_bt_ros 코드를 확인한 뒤 확정한다. 키 이름은 위 표대로 쓴다.
