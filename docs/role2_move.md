# 2번 이동: Return / 실패 처리

팀의 2026-10-14 역할 조정에 맞춰 Return만 추가한다. MoveToGoal은 1번의 PR #2에서 제공한다. 이 코드는 py_trees 노드가 아니라 **py_bt_ros의 ActionWithROSAction을 상속한 노드**다.

## 4번 통합 담당에게

- PR #2는 main에 병합되었다. 최신 main을 반영해 GoalReceived / SaveHomePose / MoveToGoal을 그대로 보존하고 Return만 추가했다.
- `CUSTOM_ACTION_NODES` / `BTNodeList.ACTION_NODES`에 **Return**을 등록한다. 이 PR에서는 담당 규칙에 따라 등록 목록이나 XML을 수정하지 않았다.
- 나무에서 `MoveToGoal → CaptureImage → Return` 순서로 실행한다.
- Blackboard는 py_bt_ros의 **dict**이며 `home_pose`는 `geometry_msgs/PoseStamped`다. 보통 frame_id는 map이다. 1번이 출발 전에 저장한 값을 그대로 사용한다.
- home_pose에는 유효한 quaternion이 필요하다. 회전 0이면 orientation.w=1이다.
- Return은 goal_pose나 home_pose를 수정하지 않는다. 진단 키 `return_result`, `return_error` 및 `blackboard[node_name]['status']`를 갱신한다.
- 목표 시간은 최신 TF를 쓰도록 0으로 지정해 ROSBridge의 벽시계와 시뮬레이션 시계 불일치를 피한다.
- ROSBridge executor가 백그라운드에서 spin하는 실제 구조에 맞춰 run / halt / callbacks의 상태를 RLock으로 보호한다.

## 상태와 실패 처리

| 경우 | BT 상태 | return_result |
|---|---|---|
| 서버 준비·수락·주행 대기 | RUNNING | 종료 전에는 기존 값 또는 없음 |
| Nav2 SUCCEEDED | SUCCESS | succeeded |
| Nav2 ABORTED | FAILURE | aborted |
| Nav2 CANCELED | FAILURE | canceled |
| Nav2 목표 거절 | FAILURE | rejected |
| home_pose 누락·유효하지 않음 | FAILURE | invalid_home |
| 서버 10초 대기 만료 | FAILURE | server_timeout |
| 수락 응답 10초 만료 | FAILURE | response_timeout |
| 이동 요청부터 180초 만료 | FAILURE | navigation_timeout |
| 전송·응답 예외 | FAILURE | error |
| 이전 요청이 아직 끝나지 않음 | RUNNING, 10초 후 FAILURE | previous_goal_pending |

서버를 동기적으로 기다리지 않고 다음 BT tick에서 다시 확인한다. 결과는 Result의 버전별 error_code가 아닌 ROS action status로 판정한다. 거절이나 예외가 영원히 RUNNING으로 남거나 목표를 계속 재전송하지 않는다.

`halt()`는 진행 중인 요청을 취소한다. 수락 전 중단에서도 늦게 수락된 목표를 취소한다. 이전 요청의 terminal result가 오기 전에는 새 복귀 요청을 보내지 않는다. 정상 완료 후 Sequence가 halt를 호출해도 완료된 목표를 취소하지 않는다.

취소는 비동기다. 종료 시 halt 이후에도 ROSBridge executor를 잠시 돌려 결과를 받아야 한다. 취소 요청만 보냈다고 로봇 정지를 확정하지 않는다. 테스트 스크립트는 최대 10초 동안 취소 결과를 처리하며 `cancellation_drained`로 확인한다.

Return의 실패 처리는 이 클래스에 적용된다. 팀원 PR #2의 MoveToGoal 자체나 upstream base 클래스는 이 PR에서 수정하지 않았다. 전체 프로젝트에서 동일한 타임아웃 정책을 원하면 별도 리뷰 후 공통 이동 클래스로 추출할 수 있다.

## 준비

ROS 2 Humble / Nav2를 준비하고 py_bt_ros를 별도 위치에 clone한다. 이 프로젝트의 시나리오 폴더가 아직 완전한 runnable BT는 아니므로, 이동 노드만 테스트하는 스크립트를 제공한다.

```bash
git clone https://github.com/inmo-jang/py_bt_ros.git ~/py_bt_ros
source /opt/ros/humble/setup.bash
export PYTHONPATH="$HOME/py_bt_ros:$PYTHONPATH"
```

검증에 사용한 py_bt_ros commit: `8b0db36cbcb2357f9dc6854d678e665d35d1cc71`.

## 명령줄 Nav2 기본 확인

Nav2가 active이며 로봇 위치 추정이 준비된 상태에서 같은 ROS_DOMAIN_ID/RMW를 사용한다. 실제 map 안의 안전한 목적지를 선택한다.

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: -0.4, y: -1.5}, orientation: {w: 1.0}}}}" --feedback
```

## Return 단독 확인

repo 루트에서 실행한다. home의 세 숫자는 x(m), y(m), yaw(rad)다. 실제 시작점이 (0,0)이 아닐 수 있으므로 저장할 출발 위치를 먼저 확인한다.

```bash
python3 scripts/test_return.py --home 0 0 0 --use-sim-time
```

실물 로봇이면 --use-sim-time을 생략한다. 기존 강의 Webots 환경은 ROS_DOMAIN_ID=42와 별도 RMW 설정을 사용하므로, 테스트 터미널에서 먼저 다음을 source한다.

```bash
source ~/webots_ros2_ws/lecture_env.sh
```

서버/거절/실패를 검사할 때도 script는 FAILURE로 종료하고 진단을 출력한다. Ctrl+C로 중단하면 현재 목표를 취소한다. 결과 파일 기본값은 `/tmp/return-test.json`이며 `--output`으로 바꿀 수 있다. 생성 파일·빌드 로그는 저장소에 올리지 않는다.

## 로직 테스트

```bash
python3 -m unittest discover -s tests -v
```

18개 테스트: home_pose 선택·복사, 중복 전송 방지, 성공·실패·취소·거절, 누락·잘못된 pose, 서버·응답·주행 타임아웃, 응답 예외, 수락 전/후 halt, 이전 요청 종료 대기, 즉시 도착한 결과를 검사한다. 실제 로봇 없는 테스트는 ActionClient를 대체하고, py_bt_ros Node/Status와 ROS 메시지는 실제 모듈을 사용한다.

## 실제 실행 결과 (2026-10-14)

- 팀 py_bt_ros Return을 `home_pose=(0,0,0)`으로 실행: RUNNING → SUCCESS, return_result=succeeded, cancellation_drained=true.
- 명령줄 `ros2 action send_goal /navigate_to_pose ...`로 목적지 (-0.4,-1.5) 요청: Goal accepted, 최종 SUCCEEDED 확인.
- 로직 테스트 18개 통과. Nav2 거절·ABORTED·CANCELED와 오류/타임아웃은 테스트 대역으로 재현해 FAILURE 반환을 확인했다.
- 사진 촬영 및 PR #2의 트리거와 연결한 전체 시나리오는 4번 담당 통합 후 함께 검증해야 한다.

## 최신 요구사항 대조 (2026-10-14)

- README / TEAM_ROLES / CONTRIBUTING / TODO와 PR #2 리뷰를 확인했다.
- 브랜치 feature/2-move, Conventional Commit, PR #3, 자기 Return 클래스 추가 규칙을 따른다.
- Python 3.10 AST 문법 검사를 통과했다. NavigateToPose Result.error_code는 사용하지 않는다.
- 시나리오 폴더를 py_bt_ros에 심볼릭 링크로 연결하고 실제 import를 확인했다. 다른 PC에서는 다음을 실행한다.

```bash
ln -s ~/robot-programming-team-project/scenarios/tb3_capture ~/py_bt_ros/scenarios/tb3_capture
```

같은 이름의 폴더/링크가 이미 있으면 먼저 그 내용을 확인한다. 이 명령은 기존 것을 삭제하거나 덮어쓰지 않는다.

**아직 완료로 표시하지 않은 공통/통합 항목:** 이 PC에서 py_bt_ros Simple Demo(turtlesim)는 실행하지 않았다. pygame/imageio/pandas/seaborn 등 demo 의존성 일부가 아직 없다. 팀장은 Return 등록 목록과 default_bt.xml을 완성하고, 사진 노드 연결·Jazzy 환경·전체 시나리오를 확인해야 한다. Return 클래스 검증과 전체 프로젝트 완성은 구분한다.
