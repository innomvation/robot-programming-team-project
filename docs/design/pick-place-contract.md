# 집기·놓기 액션 서버 규칙 (2026-11-18)

결론: BT 와 집기·놓기 서버(`/ts/pick_object`, `/ts/place_object`) 사이 약속을 아래 6가지로 정한다.
인터페이스(`ts_interfaces/action/PickObject.action`, `PlaceObject.action`)에는 **필드만 덧붙였다** (기존 필드·의미는 그대로).
그래서 예전 서버도 그대로 돌고, 새 필드는 기본값(0, 빈 글, false)으로 온다. 가짜 서버(`mock_servers.py`)는 6가지를 모두 따르고,
`scripts/test_contract.sh` 가 확인한다. 진짜 서버(김정후)는 이 문서대로 만들어 달라는 요청이다 — 확인 필요.

아이디어 참고: boss123516/limo-omx-webots (`PickPlace.action`, README "ROS 2 계약"). 그 저장소는 라이선스가 없어 파일·코드는 가져오지 않았고,
필드 이름·규칙은 우리 기존 인터페이스에 맞춰 새로 정했다.

## 1. 결과 (Result)
| 필드 | 뜻 |
|---|---|
| `success`, `holding_object`, `message` | 예전과 같음. `holding_object` = 끝난 순간 실제로 쥐고 있나 (정직하게) |
| `error_code` | 실패 이유 번호. 상수는 action 파일에 (`ERR_EMPTY_GRASP`, `ERR_SLIPPED`, `ERR_UNREACHABLE`, `ERR_COLLISION`, `ERR_TIMEOUT`, `ERR_CANCELED`, `ERR_ARM_ALARM` …). 성공이면 0 |
| `held_object_id` | 들고 있는 물체 이름 (지금은 goal 의 `object`). 빈손이면 빈 글 |
| `duplicate` | 같은 `task_id` 재요청이라 움직이지 않고 처음 결과를 돌려준 것 |
| `judged_by_gripper` · `judged_by_wrist_camera` · `judged_by_body_camera` | 쥠(놓음) 판정 근거. 여러 개 가능 |
| `gripper_position` | 판정 때 gripper_joint_1 실제 값 (rad). 모르면 NaN |

판정 근거를 따로 두는 이유: 지금 쥠 판정은 그리퍼 위치(닫기 명령인데 중간에서 멈춤)뿐이다. 팔 데몬 기록에서 접시·수저는 쥔 값(-0.06~0.13)이 빈손(-0.06~-0.09)과
겹쳐 그리퍼만으로는 판정할 수 없다 (`arm_daemon.yaml traj_hold_min` 주석). 손목·본체 카메라를 더하면 BT·기록이 무엇을 믿었는지 알아야 한다.

## 2. 같은 task_id 재요청 = 처음 결과 (멱등)
- goal 에 `task_id` (글) 를 넣는다. BT 는 **보낼 때마다 새 이름**을 만든다 (`bt_nodes.new_task_id`: `PID-번호-물건@자리-pick`). 다시 시도도 새 요청이다.
- 서버는 끝난 task_id 를 기억했다가 같은 이름이 오면 **움직이지 않고** 처음 결과를 `duplicate=true` 로 돌려준다.
  응답이 사라져 BT(또는 사람이 CLI 로)가 같은 요청을 다시 보내도 물건을 두 번 집지 않는다.
- 진행 중인 task_id 와 같은 이름이 오면 거절한다. `task_id` 가 비어 있으면 이 규칙을 쓰지 않는다 (예전 클라이언트).

## 3. 동시 요청 거절
팔은 하나다. 집기·놓기 중 하나가 진행 중이면 새 집기·놓기 goal 은 **거절**(goal 응답 REJECT)한다. BT 는 이미 거절을 바로 실패로 처리한다
(`TimedAction`: "서버가 요청을 거절함"). 기다렸다가 받는 방식은 쓰지 않는다 — 어느 요청이 팔을 움직이는지 모호해진다.

## 4. 취소 = 멈춤 → 접기 (쥐고 있으면 carry)
- 취소를 받으면 정책·동작을 바로 멈춘다.
- 그 뒤 빈손이면 접은 자세, 쥐고 있으면 **그리퍼를 열지 않고** carry 자세로 만든다. 놓기 도중이면 그리퍼는 열지 않는다.
- 접기·carry 가 끝난 뒤에 canceled 로 끝낸다 (`error_code = ERR_CANCELED`, `holding_object` 정직하게). 그래서 BT 의 '멈춤 확인'은 팔이 안전한 자세가 된 뒤에 온다.
- 예전 규칙 "취소하면 그 자세 그대로"와 바뀐 점: 팔을 뻗은 채로 두지 않는다 (팔 데몬 traj 규칙과 같음, 리드 11/18). BT 는 그 뒤에도 `/ts/fold_arm`·`/ts/carry_arm` 을
  부르지만 이미 그 자세라 바로 끝난다.

## 5. feedback 단계
`state` (사람이 읽는 글, 예전과 같음) + `stage` (번호, 상수는 action 파일).
- 집기: 다가가기 → 쥐기 → 들기 → carry 자세로 → 쥠 확인, 취소·실패 뒤 멈추는 중
- 놓기: 놓을 곳 위로 → 내려놓기 → 그리퍼 열기 → 위로 빠지기 → 접기, 멈추는 중

## 6. 실패 때 그리퍼
예전 action 머리말 그대로: 쥔 채 실패하면 그리퍼를 열지 않는다. 놓기는 지지면 위에 내려앉은 것이 확인된 뒤에만 연다.

## 시험
- `scripts/test_contract.sh` (약 15초): 결과 필드 · 같은 task_id 재요청 · 동시 요청 거절 · feedback 단계 순서 · 쥔 뒤 취소 → carry → canceled · 취소 뒤 새 요청.
- 기존 BT 시험: `test_mock.sh 1 2`, `test_replan.sh` (리플랜 + 정지 보장) 그대로 통과해야 한다.

## 확인 필요
- 진짜 서버(김정후)가 이 규칙을 따를 수 있는지, task_id 결과를 얼마나 오래 기억할지 (지금 가짜 서버는 실행 동안 전부).
- `held_object_id` 를 물체 이름 대신 인식 결과 id(FindObject 후보 번호 등)로 할지.
- 손목·본체 카메라 판정은 아직 없음 (지금은 그리퍼만).
