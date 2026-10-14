# 할 일 (py_bt_ros Homework)

**마감: 10월 25일**

끝낸 항목은 `- [x]`로 바꾼다. 담당과 이름 규칙은 [TEAM_ROLES.md](TEAM_ROLES.md), 올리는 방법은 [CONTRIBUTING.md](CONTRIBUTING.md) 참고.

## 0. 팀 준비 (팀장)

- [x] 업무 분담표 작성 (`TEAM_ROLES.md`)
- [x] 이름 확정 (Blackboard 키, 서비스, 노드, 브랜치)
- [x] 협업 규칙과 PR·이슈 양식 올리기
- [x] 만료된 초대 다시 보내고 팀원에게 안내 (수락, 담당 고르기, 노션 체크)
- [x] 팀원 3명 저장소 초대 수락 확인
- [x] 1~3번 담당 정하고 `TEAM_ROLES.md` 이름 칸 채우기 (김정후 1번, 송우주 2번, 유하민 3번)
- [x] 마감일 확인: 10월 25일 (강의 공지)
- [ ] 제출 방법 확인 (강의 공지)

## 1. 공통 (4명 모두, 각자 PC에서)

- [ ] 저장소 초대 수락하고 clone
- [ ] `TEAM_ROLES.md`, `CONTRIBUTING.md` 읽기
- [ ] Webots Turtlebot3 + Nav2 실행 확인 (강의 "Nav2 Hello World")
- [ ] py_bt_ros 받기: `git clone https://github.com/inmo-jang/py_bt_ros.git`
- [ ] Simple Demo(turtlesim 예제) 실행해 보기
- [ ] `scenarios/example_turtlesim/bt_nodes.py`, `default_bt.xml` 읽기
- [ ] `modules/base_bt_nodes_ros.py` 읽기 (`ConditionWithROSTopics`, `ActionWithROSService`, `ActionWithROSAction`)
- [ ] 자기 브랜치 만들기 (`feature/번호-이름`)

## 2. 역할별

### 1번: 트리거·위치 — 김정후 (`feature/1-trigger`)

- [ ] RViz에 SetGoal 도구 추가, 토픽을 `/bt/goal_pose`로 변경하고 설정 저장
- [ ] RViz에서 클릭하면 `/bt/goal_pose`가 나오는지 `ros2 topic echo`로 확인
- [ ] `GoalReceived` Condition 노드: 목표를 받으면 Blackboard `goal_pose`에 저장
- [ ] `SaveHomePose` Action 노드: 출발 전 현재 위치를 Blackboard `home_pose`에 저장
- [ ] `MoveToGoal` Action 노드: `goal_pose`를 Nav2 `/navigate_to_pose`로 전송 (2번에서 이관)
- [ ] `scenarios/tb3_capture/` 폴더와 `config.yaml` 뼈대
- [x] PR 열기 (#2)
- [x] PR #2 리뷰 반영 (합침): `BTNodeList` 등록 틀 추가, `/amcl_pose` QoS 확인

### 2번: 이동 — 송우주 (`feature/2-move`)

- [x] `/navigate_to_pose` 액션을 명령줄로 보내 로봇이 가는지 먼저 확인
- [x] `Return` Action 노드: `home_pose`를 Nav2 `/navigate_to_pose`로 전송 (1번의 `MoveToGoal` 참고)
- [x] 이동 실패 처리: 갈 수 없는 목적지, Nav2 거부·취소 시 BT가 멈추지 않고 실패로 끝나는지
- [x] 이동 중 `RUNNING`, 도착 `SUCCESS`, 실패 `FAILURE`가 맞게 나오는지 확인
- [x] PR 열기 (#3)

> 검증: Humble에서 명령줄 이동·Return 복귀 성공, 18개 테스트 통과. 거절·ABORTED·CANCELED·타임아웃은 테스트 대역으로 실패 반환을 확인했다. Jazzy 전체 통합은 팀장 PC에서 별도 확인한다.

### 3번: 사진 — 유하민 (`feature/3-capture`)

- [x] `/TurtleBot3Burger/front_camera/image_color` 토픽이 나오는지 확인
- [x] `capture_service` 패키지, `capture_image_server` 노드: `/capture_image` (`std_srvs/srv/Trigger`) 요청을 받으면 최신 이미지를 `~/bt_captures/capture_YYYYMMDD_HHMMSS.png`로 저장
- [x] `ros2 service call /capture_image std_srvs/srv/Trigger`로 사진 파일이 생기는지 확인
- [x] `CaptureImage` Action 노드: `/capture_image` 서비스 호출
- [x] PR 열기 (#5)

> 검증: Jazzy + Webots TurtleBot3에서 카메라 토픽(640px, `bgra8`) 확인, `ros2 service call`로 PNG 저장 확인, 11개 테스트 통과. py_bt_ros에서 `CaptureImage`가 성공 시 SUCCESS, 서버 실패 응답·서버 없음(10초) 시 FAILURE인 것을 확인했다. Humble 실행과 전체 시나리오는 통합 테스트에서 확인한다.

### 4번: 통합·문서 — 팀장 (`feature/4-integration`)

- [ ] 항상 `SUCCESS`를 돌려주는 가짜 노드로 `default_bt.xml` 나무 구조 먼저 만들기
- [ ] 1~3번 PR 검토하고 합치기
- [ ] `CUSTOM_ACTION_NODES`, `CUSTOM_CONDITION_NODES` 목록 정리
- [ ] 가짜 노드를 실제 노드로 교체
- [ ] 실행 매뉴얼 작성 (`docs/`)

## 3. 통합 테스트 (4명 함께)

- [ ] RViz 클릭 → 목적지 이동 → 사진 저장 → 처음 위치 복귀가 한 번에 되는지
- [ ] 목적지를 여러 번 바꿔 가며 반복해도 되는지
- [ ] 갈 수 없는 곳을 찍었을 때 멈추지 않고 실패 처리되는지
- [ ] 다른 팀원 PC에서 매뉴얼만 보고 실행되는지

## 4. 제출

- [ ] 시연 영상 촬영
- [ ] 매뉴얼 최종 확인
- [ ] 공지된 방법으로 제출
