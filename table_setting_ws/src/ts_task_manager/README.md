# ts_task_manager — 자리 세팅 Behavior Tree

주문("1번 테이블 2자리")을 받아 **물건 × 자리** 작업을 하나씩 처리하는 BT(Behavior Tree, 작업 순서를 나무 모양으로 묶는 방법)다. 프레임워크는 py_bt_ros(ADR-5)를 쓴다.
BT는 순서와 실패 처리만 맡는다. 실제 이동·찾기·집기·놓기는 각 담당자가 만드는 **ROS 액션/서비스 서버**가 한다. 그래서 서버 이름과 메시지 형식(아래 "인터페이스")만 맞추면, 각자 따로 만들어도 BT에 바로 붙는다.

지금은 진짜 서버가 없다. 그래서 `scripts/mock_servers.py`(가짜 서버)로 전체 흐름만 확인했다 (11/9).

## 흐름 (11/19 PPA 재설계 — 자세한 설명: `docs/design/bt-ppa.md`)

교수님 피드백("Sequence만 쓰면 상태 기계와 같다. Fallback으로 반응성을, Backward 방식으로")에 따라 트리를 **목표 조건에서 거꾸로** 다시 짰다.
사후조건마다 `Fallback[조건 확인, 그 조건을 만드는 Sequence(사전조건들 …, 행동)]` 꼴이다.

```
주문 받기 (/ts/order)
└─ [매 tick: 비상 정지 아님, 배터리 OK — 깨지면 하던 동작 취소 → 팔 접기 → 홈]
   모든 자리 완료? ── 아니면: 남은 순서 정렬 → 작업마다 ↓ → 완료 확인 (빠진 것 있으면 한 바퀴 더)
     물건이 자리에 놓임? ── 아니면 [매 tick 다시 봄]:
       물건을 쥐고 있음? (떨어뜨림 감지) ── 아니면 집기 방법 Fallback: 보통 / 물러났다 다시 / 다음 후보 / 팔 접고 실패
           각 방법 = 팔 접기(펴져 있으면) → 이 방법 써도 되나? → 식기함 옆에 서기 → 찾기 → 집기
       자리 옆에 서 있음? ── 아니면 자리 옆에 서기
       놓기 (실패하면 팔 정리하고 실패)
     작업 결과 처리 (task_outcome): 성공 / 중단 / 넘김 / 다시 / 미룸 / 포기 → 시간 충분? → 순서 정렬
   팔 접기 → 홈 (팔 정리가 실패하면 안 감) → 결과 한 줄 (MISSION_DONE …) + 못 한 것 음성 안내 → 다음 주문 대기

식기함·자리 옆에 서기 (Fallback, 11/19 실물 구조. 사람이 가까이 오면 주행·주차를 멈추고 기다림):
  이미 옆에 서 있나? / 출발점 확보(Nav2 / 30 cm 물러나 costmap 비우고 Nav2 / 반대쪽 출발점) → 옆면 따라 주차
  / (출발점까진 왔으면) 30 cm 물러났다 다시 주차 / 반대쪽 출발점 / 위치·가구 다시 찾고 주차 / 기다렸다 다시
  / 모두 안 되면 실패만 기록 → 작업을 미뤘다가 다른 작업 뒤 한 번 더 → 또 안 되면 포기 기록하고 계속

사람에게 도움을 요청하지 않는다 (11/19 팀장 결정). 멈추는 것은 안전 잠금(비상 정지, 팔 안전 자세 확인 실패, 정지 확인 실패)뿐이다.
```

그림: `docs/assets/bt-ppa.png`, `docs/assets/bt-ppa-outcome.png` (`scripts/bt_graph.py`로 XML에서 다시 만든다).

- 트리: `scenarios/table_setting/table_setting.xml`(전체), `set_one_item.xml`(작업 하나), `at_holder.xml`·`at_seat.xml`(옆에 서기), `task_outcome.xml`(작업 결과 처리)
- 노드 코드: `scenarios/table_setting/bt_nodes.py`
- 설정: `scenarios/table_setting/config.yaml`(물건 목록, 시간 제한, 서버 이름), `config/places.yaml`(지도 위 위치)

실패 처리 규칙 (가장 중요한 평가 요소가 "안 멈추고 끝까지"라서):
- 작업 하나가 실패해도 전체를 멈추지 않는다. 실패 원인에 따라 방법을 바꿔 다시 시도하고(최대 `max_attempts`=3번), 그래도 안 되면 건너뛴다 (아래 "리플랜").
- 집기·놓기 서버는 결과에 **실제로 쥐고 있나(`holding_object`)**를 보고한다. BT는 이 값으로 다음 행동을 정한다 (11/11, 송우주 리뷰 반영):

  | 경우 | BT가 하는 것 |
  |---|---|
  | 집기 실패, 빈손 | 팔 접기(`/ts/fold_arm`) → 다시 시도 또는 다음 작업 |
  | 집기 실패, 쥔 채 | 쥔 채 이동 자세(`/ts/carry_arm`) → 새로 집지 않고 그대로 자리로 가서 놓기 (11/19) |
  | 놓기 실패, 쥔 채 (놓기 전 실패) | 그리퍼를 열지 않음. 쥔 채 이동 자세 → 다시 집지 않고 자리에서 놓기만 다시 → 끝내 안 되면 남은 작업을 끝내고 쥔 채 이동 자세로 홈 (11/19) |
  | 놓기 실패, 빈손 (놓은 뒤 실패) | 팔 접기 → 다음 작업. 완료 확인이 빠졌다고 하면 다시 가져옴 |
  | 결과를 못 받음 (시간 초과 등) | 취소하고 멈춤 확인을 기다림 → 쥐었는지 모름 → 쥔 채 이동 자세 → 쥔 것으로 보고 놓기 (빈손이면 놓기 서버가 `ERR_NOT_HOLDING` → 다시 집기) (11/19) |
  | 팔 정리(`/ts/fold_arm`·`/ts/carry_arm`) 실패 (서버 없음·실패 응답·시간 초과) | **안전 잠금.** 팔 상태 모름 → 다시 시도·다음 작업·홈 주행 없이 제자리 정지 (해제: `/ts/human_ok`) |
  | 취소했는데 멈춤 확인이 안 옴 | **안전 잠금.** 어떤 동작도 더 보내지 않고 제자리 정지 |

- 안전 잠금(팔 상태 모름 포함)이면 홈으로 주행하지 않고 제자리에서 멈춘다. 쥐고 있어도 팔 정리(carry)가 성공했으면 홈으로 간다 (11/19).
- 팔을 편 채 두지 않는다. 편 채로 두면 어깨 ID12가 과부하로 꺼진다.
- 서버가 5초 안에 안 뜨거나 시간 제한을 넘기면 그 단계는 실패로 처리한다. 시간 제한을 넘기면 액션을 cancel 하고, **서버가 멈췄다고 확인해 준 뒤에** 실패로 넘어간다 (아래 "정지 보장").
- 배터리가 `battery_min_v` 아래면 남은 작업을 멈추고 홈으로 간다.

## 인터페이스 (담당자가 맞출 것)

메시지 정의는 `ts_interfaces/`에 있고, 파일 안 주석이 약속 내용이다.

| 이름 | 종류 | 담당 | 하는 일 |
|---|---|---|---|
| `/navigate_to_pose` | 액션 `nav2_msgs/NavigateToPose` | 권혁신 | Nav2 목표점 이동 |
| `/ts/park_along_side` | 액션 `ts_interfaces/ParkAlongSide` (11/19) | 권혁신 | Nav2 출발점에서 라이다로 긴 옆면을 따라 들어가 간격 3 cm 로 주차. 결과에 간격·앞뒤·방향 측정값과 `error_code` |
| `/global_costmap/clear_entirely_global_costmap` 등 | 서비스 `nav2_msgs/ClearEntireCostmap` | Nav2 | "물러나 costmap 비우고 다시" 가지에서 부름. 없으면 건너뜀 |
| `/ts/align_to_station` | 액션 `ts_interfaces/AlignToStation` (예전 트리) | 권혁신 | 도착 뒤 받침·식탁과의 거리·각도 맞추기. `station` = 서는 자리 이름 (`holder_a`·`holder_b` 또는 `table1_seat2`) |
| `/ts/find_object` | 액션 `ts_interfaces/FindObject` | 김정후 | 목표 식기 찾기 (YOLO + 깊이). 보낼 때 `candidate_index`(몇 번째 후보, 남은 것 중 맨 왼쪽부터), 받을 때 `item_absent`(물건 없음 ↔ 인식 실패 구분), `candidates_total` |
| `/ts/pick_object` | 액션 `ts_interfaces/PickObject` | 김정후 (모델: 송우주 컵·접시, 유하민 수저) | 모델이 다가가 쥐고 들면, 서버의 정해진 동작이 이동 자세까지. 쥠 확인 뒤 성공 |
| `/ts/place_object` | 액션 `ts_interfaces/PlaceObject` | 김정후 | 정해진 동작으로 자리에 놓고 팔 접기. 지지면에 내려앉은 게 확인된 뒤에만 그리퍼를 연다 |
| `/ts/fold_arm` | 서비스 `std_srvs/Trigger` | 김정후 | 빈손일 때 팔을 천천히 접기 (실패 복구용) |
| `/ts/carry_arm` | 서비스 `std_srvs/Trigger` | 김정후 | 쥔 채로 이동 자세 만들기 (집기 서버 안의 정해진 동작과 같음, 복구용. 그리퍼를 열지 않음) |
| `/ts/human_ok` | 토픽 `std_msgs/String` | 권혁신 | 사람이 로봇을 확인했다는 신호. 중단 잠금을 푼다 (내용은 상관없음) |
| `/ts/check_setting` | 서비스 `ts_interfaces/CheckSetting` | 김정후 | 자리에 빠진 물건 알려 주기 |
| `/ts/order` | 토픽 `std_msgs/String` | 권혁신 | 주문 ("1 2" = 1번 테이블 2자리) |
| `/ts/status` | 토픽 `std_msgs/String` | 권혁신 | 진행 상황 한 줄 (발표 화면용) |
| `/ts/say` | 토픽 `std_msgs/String` (BT가 보냄) | 송우주 (`ts_voice`) | 스피커로 말할 문장. 주문 확인·시작·완료·사람 가까이·도움 요청 (아래 "스피커 안내") |
| `person_near_topic` (기본 꺼짐) | 토픽 `std_msgs/Bool` (BT가 받음) | 미정 (사람 감지 없음) | 사람이 가까이 있으면 true. BT는 false → true 로 바뀔 때 한 번 말만 한다 |

모든 액션 서버가 지켜야 할 것: **cancel이 오면 그 자리에서 멈추고 현재 자세와 그리퍼를 유지한다 (그리퍼를 열지 않는다).** 그리고 **실제로 멈춘 뒤에** goal 을 끝 상태(취소됨)로 만든다. BT는 시간 제한을 넘기거나 상위 단계가 실패하면 cancel 하고, 이 끝 상태를 받아야 다음 동작을 보낸다 (5초 안에 안 오면 중단).

## 실행

```bash
# 1. 인터페이스 빌드 (처음 한 번, 그리고 .action/.srv 를 고쳤을 때)
cd table_setting_ws && colcon build --packages-select ts_interfaces

# 2. 가짜 서버로 전체 흐름 시험 (주문 1번 테이블 2자리, 약 15초)
src/ts_task_manager/scripts/test_mock.sh 1 2
#    실패 섞기:  MOCK_FAIL=nav:0.1,find:0.3,pick:0.3,place:0.15 MOCK_SEED=3 TS_ITEMS=plate,cup,spoon src/ts_task_manager/scripts/test_mock.sh 1 2
#    빠진 물건:  MOCK_LOSE=cup@table1_seat2 …

# 2-2. PPA 트리 시험 (11/19: Nav2 제자리걸음, 주차 실패 → 다시 → 다른 출발점 → 미룸 → 나중에 성공 또는 포기 후 계속, 떨어뜨림 → 다시 집기, 배터리 부족, 자리 막힘 → 미룸, 시간 부족)
src/ts_task_manager/scripts/test_ppa.sh                  # 약 5분. 시나리오마다 실행된 가지가 "· 가지[…]" 줄로 나온다
#    진행 중인 노드 경로를 보려면 TS_TRACE_S=1 (1초마다 "진행: 물건이 자리에 놓임 > … > GoTo[holder]")

# 2-1. 집기·놓기 서버 규칙 시험 (task_id 재요청·동시 요청 거절·취소 뒤 접기·feedback 단계, 약 15초, docs/design/pick-place-contract.md)
src/ts_task_manager/scripts/test_contract.sh

# 3. 따로 띄우기 (진짜 서버를 하나씩 붙일 때)
python3 src/ts_task_manager/scripts/mock_servers.py      # MOCK_ONLY=find,pick 처럼 아직 없는 것만 가짜로
src/ts_task_manager/scripts/run_bt.sh                     # ~/py_bt_ros 필요 (PY_BT_ROS 로 다른 위치 지정)
python3 src/ts_task_manager/scripts/order.py 1 2          # 주문
ros2 topic echo /ts/status                                # 진행 상황
```

11/11 쥔 상태 시험 (`MOCK_FAIL`의 `pick_hold`, `place`, `place_drop`):
- 놓기 전 실패(계속 쥠): 그리퍼를 열지 않고 쥔 채 이동 자세 → 놓기만 다시 → 성공했다. 두 번 다 실패하면 제자리에서 멈췄다.
- 놓은 뒤 실패(빈손): 팔을 접고 다음 작업 → 완료 확인이 빠졌다고 해서 다시 가져와 성공했다.
- 쥔 채 집기 실패: 쥔 채 이동 자세로 만들고 홈으로 가지 않고 멈췄다.

11/9 가짜 서버 시험 결과:
- 성공 경로: 1번 테이블 2자리, 컵 → 2개 성공, 11초 (MOCK_TIME 0.15).
- 실패 섞기 (물건 3종 × 2자리, 단계별 실패 10~35%, 컵 하나 빠짐): 작업 7개 중 6개 성공, 1개 포기. BT는 멈추지 않고 홈까지 갔다.
- 맞추기·완료 확인 서버가 없을 때: 5초 뒤 실패·건너뜀 처리하고 끝까지 갔다.
- 집기 시간 초과: cancel 하고 다시 시도했다.

## 정지 보장 (11/16, PR #45 송우주 리뷰 1·2번)

**결론: 앞 동작이 멈춘 것을 서버에서 확인받기 전에는 다음 팔·주행 명령을 보내지 않는다. 팔 정리가 실패하면 중단하고, 사람이 확인하기 전에는 아무것도 움직이지 않는다.**

1. **동작 잠금 (`bt_nodes.py`의 `MotionLock`, 전역 `MOTION`).** 움직이는 명령(이동·맞추기·찾기·집기·놓기·팔 접기·쥔 채 이동 자세)은 보낼 때 표를 하나 받는다. 표가 남아 있으면 다른 노드는 명령을 보내지 않고 기다린다. 표는 서버가 goal 의 끝 상태(취소됨·실패·성공)를 돌려줘야 지워진다. 취소를 보냈다는 것만으로는 지우지 않는다.
2. **시간 초과 (`TimedAction`).** 취소를 보낸 뒤 노드는 "멈추는 중" 상태로 RUNNING 을 계속 돌려준다. 끝 상태가 오면 그때 실패로 넘어간다. 그래서 뒤따르는 팔 정리(`SafeArm`)는 앞 동작이 멈춘 뒤에 시작한다.
3. **늦게 온 goal 응답.** 이미 포기한 goal 의 응답(받아들임)이 나중에 오면 그 자리에서 바로 취소하고, 끝날 때까지 표로 지켜본다. 응답은 표 번호로만 기록되고 노드 상태는 BT tick 에서만 바뀐다. 그래서 늦은 응답이 노드를 다시 "실행 중"으로 되돌리지 못한다. 프레임워크(py_bt_ros)의 `ActionWithROSAction.run/halt/_on_goal_response`는 고치지 않고 `TimedAction`에서 다시 만들었다.
4. **상위 단계가 멈출 때 (`halt`).** 프레임워크에서 `halt()`는 바로 끝나야 해서 그 안에서 기다릴 수 없다. 그래서 취소만 보내고 표를 남긴다. 다음에 움직이려는 노드가 그 표가 끝날 때까지 기다린다.
5. **멈춤 확인이 안 올 때.** 취소 뒤 `stop_confirm_timeout_s`(기본 5초) 안에 끝 상태가 안 오면 중단(`abort`: "집기 정지 확인 실패 — 사람 확인")하고 잠금을 건다. 잠금 중에는 팔 정리·주행·다시 시도를 하지 않고, 결과 보고와 도움 요청만 한다.
6. **팔 정리 실패 = 중단 (`SafeArm`).** `/ts/fold_arm`·`/ts/carry_arm`이 없거나, `success=false`로 답하거나, 시간 제한을 넘기면 팔 상태를 "모름"으로 두고 중단한다 (`abort`: "팔 정리 실패(…) — 사람 확인"). 이 작업을 다시 하지 않고, 다음 작업도 시작하지 않고, 홈으로도 가지 않는다. 마지막 "팔 정리 → 홈"도 같은 규칙을 따른다 (`table_setting.xml`).
7. **잠금 풀기.** 사람이 로봇을 확인한 뒤 `ros2 topic pub --once /ts/human_ok std_msgs/String "{data: ok}"`를 보낸다. 잠금 중에 들어온 주문은 거절한다.

시험 (`scripts/test_safety.sh`, 약 6분, 가짜 서버 + 도메인 77):

```bash
src/ts_task_manager/scripts/test_safety.sh                    # 전부
src/ts_task_manager/scripts/test_safety.sh 3_ignore_cancel    # 하나만
```

판정은 세 가지 기록으로 한다: BT 로그, 가짜 서버의 `MOTION 시작/취소요청/정지` 줄(시각 포함), 결과 기록 `runs.jsonl`. 모든 시나리오에서 "두 동작이 동시에 움직인 적이 없다"를 함께 확인한다.

| 시나리오 | 가짜 서버 설정 | 확인하는 것 |
|---|---|---|
| 1a 집기 시간 초과 + 느린 취소 | `MOCK_HANG=pick:1 MOCK_SLOW_CANCEL=pick:10` | 취소~정지(1.5초) 사이에 다른 동작 없음, 정지 뒤 첫 동작이 쥔 채 이동 자세, 홈 안 감 |
| 1b 찾기 시간 초과 + 느린 취소 | `MOCK_HANG=find:1 MOCK_SLOW_CANCEL=find:10` | 정지 뒤 팔 접기 → 다시 시도해서 2개 다 성공 |
| 2 goal 응답 지연 | `MOCK_SLOW_ACCEPT=pick:20` (집기 시간 제한 1.5초) | 늦게 온 goal 을 바로 취소, 결과를 해석하지 않음, 겹침 없음 |
| 3 취소 확인이 끝내 안 옴 | `MOCK_HANG=pick:1 MOCK_IGNORE_CANCEL=pick` | 중단·잠금, 이후 동작 0개, 홈 안 감, 도움 요청 문장 |
| 4·5·6 팔 정리 서버 없음 / 실패 응답 / 시간 초과 | `MOCK_ARM=missing\|fail\|slow MOCK_FAIL=pick:1.0` | 중단 기록, 다시 시도·다음 작업·주행 없음, 도움 요청 문장 |
| 7a·7b 회귀 | 실패 없음 / `MOCK_SEED=3 MOCK_FAIL=pick:0.3,place_drop:0.2,find:0.2` | 8/8, 실패 섞여도 중단 없이 홈까지. 7a는 `/ts/say` 주문 확인·시작·완료가 한 번씩 |
| 8 스피커 안내 | `MOCK_PERSON=5:2,9:2` + `person_near_topic=/ts/person_near` | 주문 확인·시작·완료 한 번씩, 사람 가까이 안내는 신호가 켜진 2번만, 작업은 끝까지 |

시험용 설정 덮어쓰기: `TS_CFG='{"timeouts_s": {"pick": 1.5}}'` (JSON), 결과 기록 폴더 `TS_LOG_DIR` (시험이 `~/.ros/ts_runs`를 더럽히지 않게), 시험 로그 폴더 `TS_TEST_DIR` (기본 `/tmp/ts_bt_tests`).

**가짜 서버로만 확인했다.** 진짜 서버가 cancel 뒤 실제로 멈춘 다음에 끝 상태를 보내는지, 멈추는 데 몇 초 걸리는지(`stop_confirm_timeout_s` 5초가 맞는지)는 서버를 붙일 때 확인해야 한다 (확인 필요).

## 리플랜 (남은 일을 다시 짜기, 11/16)

> **11/19 바뀜 (PPA 재설계, `docs/design/bt-ppa.md` 6절):** 아래 규칙의 *판단 내용*은 그대로지만 자리가 바뀌었다.
> ① 시도 계획(`PlanAttempt`)은 없어지고, 방법은 `set_one_item.xml`의 Fallback 자식 + `UseMethod` 조건이 됐다 (alt_approach 는 `at_holder.xml` 출발점 확보 가지로, replace_only 는 `Holding`·`AtStation` 이 참이면 건너뛰는 것으로).
> ② 작업 결과 판단(`Replan`/`decide()`)은 `task_outcome.xml`의 조건 노드 + Fallback 이, ③ 순서 정렬은 `SortQueue` 가 한다.
> 시간 상한은 기본 2명 10분(`time_limit_s_per_seat`), 목표 2명 6분(`time_target_s_per_seat`)보다 늦으면 물건 우선순위 순으로 바꾼다 (R-pace).
> 시도 횟수는 작업을 꺼낸 뒤 쓴 방법 수다. 아래 표의 "시도 계획" 설명은 11/16 기준 기록으로 남겨 둔다.

**결론: 실패하면 같은 방법을 반복하지 않고, 실패한 단계에 맞춰 다른 방법으로 다시 한다. 그리고 작업 결과가 나올 때마다 남은 작업 순서를 다시 짠다.**

- **여기서 리플랜은 "작업 수준"이다.** 무엇을, 어떤 순서로, 어떤 방법으로 할지를 BT가 다시 정한다. 반면 주행 중 장애물을 피해 길을 다시 찾는 것(경로 재계획)은 Nav2 안의 BT가 하는 일이라 여기서 다루지 않는다.
- 전에는 같은 작업을 같은 방법으로 2번 → 건너뜀 → 완료 확인 뒤 한 번 더였다. 그래서 두 번째 시도도 처음과 똑같이 실패했고, 물건 하나·자리 하나·서는 위치 하나가 나쁘면 시도를 다 써 버렸다.
- 안전 규칙은 그대로다. 쥐고 있거나 쥐었는지 모를 때, 팔 상태를 모를 때, 정지 확인 실패 때는 리플랜이 이를 바꾸지 않는다 (멈추고 사람 호출). 미루기·순서 바꾸기는 빈손일 때만 하고, 쥔 채로는 같은 물건이 필요한 자리로만 넘긴다.

**① 시도 계획 (`PlanAttempt`, 작업 서브트리 맨 앞)** — 직전 실패 단계를 보고 이번 시도의 방법을 고른다 (`replan.strategies`, 이 작업에서 이미 쓴 방법은 건너뜀, 다 썼으면 normal):

| 직전 실패 | 다음 방법 (차례로) | 하는 것 |
|---|---|---|
| 없음 (첫 시도) | normal | 보통대로 |
| 찾기·집기 (빈손) | reapproach → next_candidate | 팔이 접혔는지 확인(필요하면 접기) → 경유점으로 물러났다가 다시 들어와 맞추기 / 실패한 후보를 적고 다음 후보 |
| 식기함 맞추기 | reapproach → alt_approach | 물러났다가 다시 맞추기 / 경유점으로 다른 길 |
| 식기함 앞 이동 | alt_approach → reapproach | 경유점을 거쳐 들어오기 |
| 놓기 전 실패, 자리 이동·맞추기 실패 (쥔 채) | replace_only | 집기를 건너뛰고 자리에서 맞추기·놓기만 다시 (`Holding`) |
| 미뤄 둔 빈 물건 | probe | 한 번만 찾아보고, 없으면 바로 포기 |

경유점은 `places.yaml`의 `approach_alt`이고, 없으면 서는 방향 반대로 `replan.backoff_m`(0.3 m) 물러난 점이다. 시도는 작업마다 최대 `max_attempts`(3)번이라 사다리는 반드시 끝난다.

**② 작업 목록 다시 짜기 (`Replan`, `ForEachTask` 둘째 자식 + 완료 확인 뒤)** — 결정마다 로그에 `리플랜: …` 한 줄을 남기고 결과 기록(`replans`)에 시각과 함께 넣는다:

| 규칙 | 언제 | 하는 것 |
|---|---|---|
| R-empty (`rules.empty`) | 찾기가 "식기함에 없음"(`item_absent`)을 `empty_after`(2)번 보고 | 그 물건 작업을 모두 맨 뒤로 미루고, 사람에게 한 번 말한다 ("식기함에 숟가락이 없습니다. 숟가락을 식기함에 채워 주세요."). 미룬 작업 차례가 오면 한 번만 찾아보고, 여전히 없으면 그 물건 작업을 모두 포기 (작업마다 3번씩 쓰지 않음) |
| R-seat (`rules.seat`) | 자리 이동·맞추기가 `seat_block_after`(2)번 실패 | 그 자리를 막힘으로 보고 다른 자리 작업을 먼저 한다. 들고 있던 물건은 같은 물건이 필요한 다른 자리에 먼저 놓는다. 마지막에 한 번 더 가 보고, 그래도 안 되면 그 자리를 콕 집어 보고 |
| R-order (`order`) | 항상 | `seat_first`(기본, 11/18 팀장: 한 사람 자리를 다 차리고 다음 사람) 또는 `item_first`(접시를 자리마다 → 컵 → 수저) |
| R-budget (`rules.budget`) | `time_budget_s`를 넘을 것 같거나 배터리가 `battery_drop_v` 아래 | 우선순위 낮은 물건부터 남은 작업을 뺀다 (`dropped`, 실패와 따로 기록). 무엇을 뺐는지 말하고 홈으로 (팔 상태가 안전할 때만) |
| R-requeue (`rules.requeue`) | 완료 확인에서 빠졌다고 나옴 | 시도 기록을 이어서 다시 넣고 `recheck_attempts`(1)번, 안 쓴 방법부터. 포기한 빈 물건·막힌 자리·뺀 작업은 다시 넣지 않는다 |

**세계 모델 (blackboard, 주문마다 새로 만듦):** 물건별 `supply` (상태 unknown/available/empty, 없음 보고 횟수, 안 되는 후보), 자리별 `seat_state` (이동 실패 횟수, 막힘), 작업별 시도 기록 `history` (실패 단계, 이유, 쓴 방법), 단계별 실패 횟수 `stage_fail`, 걸린 시간, 배터리.

**설정 (`config.yaml`의 `table_setting.replan`, 기본값은 `bt_nodes.py` DEFAULTS):** `enabled`(true, 환경 변수 `TS_REPLAN=0`으로 끔 — 예전 방식과 비교용), `order`, `strategies`, `backoff_m`, `empty_after`, `seat_block_after`, `recheck_attempts`, `time_budget_s`, `home_reserve_s`, `battery_drop_v`, `rules`. 물건별 서는 자리는 `item_spot` (접시 `holder_a`, 컵·수저 `holder_b`. 11/16 팀장 확정), 위치는 `places.yaml`의 `holder_spots` (없으면 예전 `holder` 하나).

**결과 기록:** `runs.jsonl`에 `replans`(시각 포함), 작업별 `strategies`, `dropped`, `supply`·`seat_state` 요약이 들어가고, `MISSION_DONE` 줄에 리플랜 횟수가 나온다.

**가짜 서버 설정 (리플랜 시험용, `mock_servers.py` 맨 위 설명):** `MOCK_EMPTY="spoon"`, `MOCK_REFILL="spoon:40"`, `MOCK_BAD_CANDIDATE="cup:0"`, `MOCK_STOCK="cup:3"`, `MOCK_BLOCK="table1_seat1:2"`, `MOCK_BAD_POSE="holder_a:1"`.

**시험 (`scripts/test_replan.sh`, 리플랜 약 10분 + 정지 보장 약 6분):**

```bash
src/ts_task_manager/scripts/test_replan.sh                 # 전부 (마지막에 test_safety.sh 도)
src/ts_task_manager/scripts/test_replan.sh 2_bad_pose      # 하나만
```

| 시나리오 | 가짜 서버 설정 | 확인하는 것 |
|---|---|---|
| 1 기준 | 없음 | 8/8, 리플랜 0회 |
| 2 나쁜 정차 자세 (A/B) | `MOCK_BAD_POSE=holder_a:1` | 켬: 2번째 시도에 reapproach 로 성공 / 끔(`TS_REPLAN=0`): 같은 방법 3번 뒤 포기 |
| 3 안 되는 후보 | `MOCK_BAD_CANDIDATE=cup:0` | normal → reapproach → next_candidate 로 성공, 다음 컵은 처음부터 다른 후보 |
| 4 빈 물건 | `MOCK_EMPTY=spoon` | 숟가락만 미루고 나머지 6개 성공, 채워 달라는 문장 1번, 숟가락 찾기 3번 이하, 홈 복귀 |
| 5 비었다가 채워짐 | `MOCK_EMPTY=spoon MOCK_REFILL=spoon:40` | 8/8 |
| 6 막힌 자리 | `MOCK_BLOCK=table1_seat1:2` | 든 접시를 2번 자리에 먼저, 2번 자리를 다 한 뒤 1번 자리 완료 |
| 7 자리 먼저 | `replan.order=seat_first` | 기록의 성공 순서가 자리별 |
| 8 시간 예산 | `replan.time_budget_s=14` | 우선순위 낮은 것부터 뺌(실패와 따로), 홈 복귀 |
| 9 회귀 | 실패 섞기 / `MOCK_FAIL=pick_hold:1.0` / test_safety.sh | 끝까지 감 / 쥔 채면 제자리 정지·사람 호출 / 정지 보장 그대로 |

**가짜 서버로만 확인했다.** 실물에서 다시 봐야 할 것 (확인 필요):
- 경유점(`approach_alt`)과 `backoff_m` 0.3 m: 식기함 앞 공간에서 물러날 자리가 있는지, 물러났다 다시 들어오면 정말 자세가 좋아지는지 (가짜 서버는 그렇다고 가정한다).
- 인식 서버가 `item_absent`(물건 없음)와 인식 실패를 실제로 구분할 수 있는지, `candidate_index` 순서("남은 것 중 맨 왼쪽부터")를 지키는지, 후보 번호가 집은 뒤에도 같은 물건을 가리키는지.
- 막힌 자리 판단: Nav2 실패가 "길이 막힘" 때문인지 다른 이유인지 BT는 구분하지 못한다. 2번 실패를 막힘으로 보는 기준이 맞는지.
- 시간 예산: 작업당 평균 시간으로 남은 시간을 어림한다. 실제 작업 시간 편차가 크면 너무 일찍·늦게 뺄 수 있다. `home_reserve_s`(20 s)도 실측이 필요하다.
- 같은 물건을 든 채 다른 자리로 넘기기(R-seat): 실물에서 자리 사이 이동이 물건을 든 채 안전한지.

## 아직 정해야 할 것 (확인 필요)

- **집기 약속 (11/16 기준, ADR-9 12·14번).** 집기 **모델**(모방학습 정책)은 다가가기 → 쥐기 → 들기까지만 한다. 넘김 조건(`config/arm_provisional.yaml`의 `handover`: 닫은 순간보다 어깨가 0.3 rad 들린 상태가 0.3초 유지)이 되면 **집기 서버**가 정해진 동작으로 이동 자세까지 간다 (`carry_path` 경유점 → `carry_pose.common`). 이 동안 그리퍼에는 닫는 명령을 계속 보내고, 이동 자세에 도착한 뒤 쥠을 판정한다. 그래서 `PickObject`는 **이동 자세에 도착하고 쥠이 확인된 뒤에만** `success=true, holding_object=true`로 끝난다.
  - `/ts/carry_arm`은 같은 정해진 동작이다. BT가 실패 복구 때 부른다.
  - 시범은 지금도 이동 자세까지 찍는다. 학습할 때 시범을 넘김 지점에서 잘라 쓰는 것은 비교해 볼 계획이다 (지금 학습은 시범 전체를 쓴다).
- **이동 자세 = 11/13 시범 84개 끝 자세의 중간값 (11/16 팀장 결정, ADR-9 14번).** 값은 `config/arm_provisional.yaml`의 `carry_pose.common`에 있고 4종 공통이다. 실물 확인 전이다 (손목이 관절 한계에 가깝고, 든 채 주행할 때 흔들림·가림은 아직 안 봤다). 11/11에 잰 컵 이동 자세는 더 이상 기준이 아니고, 같은 파일의 `previous_1111`에 되돌아갈 값으로만 남겼다.
- **놓기는 우선 정해진 동작으로 한다 (11/16).** 놓기용 모방학습 모델은 지금 만들지 않는다. `PlaceObject` 서버가 이동 자세 → 놓을 곳 → (지지면에 내려앉은 것을 확인한 뒤) 그리퍼 열기 → 이동 자세를 정해진 동작으로 한다. 지지면 확인 전에는 그리퍼를 열지 않는다.
  - 지금 있는 컵 ACT 시범(PR #44)은 집기 → 놓기 → 접기가 한 에피소드라 `PickObject` 모델 학습에 그대로 쓰지 않는다.
- **쥐는 세기는 4종 모두 끝까지 닫기 (11/16, ADR-9 13번).** 그리퍼 기본값은 최대로 연 상태(1.39 rad)다 (시작 자세와 놓은 뒤).
- **쥠 판정 범위와 도착 허용 오차는 반복 측정 전 임시값이다.** `config/arm_provisional.yaml`에 파라미터로 두었다 (컵: 명령 0.35 이하인데 실제 0.35~0.50에 0.5초 머물면 쥠). 서버는 이 파일을 읽어 쓰고, 코드에 상수로 박지 않는다.
- **주행 전환 지연 줄이기 (제안, 미구현):** 팔이 이동 자세로 접히는 동안 BT가 Nav2 경로 계산을 미리 시작하면 집기 뒤 출발이 빨라진다.
- **데스크탑 ↔ LIMO ROS 연결:** BT는 데스크탑(Jazzy)에서 돈다. 반면 팔 토픽은 LIMO 컨테이너 안(zenoh)에 있고, LIMO 본체는 Humble에 `ROS_LOCALHOST_ONLY=1`이다. 그래서 BT가 LIMO 쪽 서버를 부를 수 있는지 아직 확인하지 않았다. 집기 서버를 LIMO 컨테이너에 두고 정책 계산만 데스크탑에 묻는 안이 현실적이다.
- **서는 방향을 고정한다 (11/16 팀장 확정):** 식기함 앞 두 자리 모두 LIMO는 벽을 보고 선다. 그래서 접시는 LIMO 오른쪽(`holder_a`), 컵·수저는 왼쪽(`holder_b`)에 온다. ACT는 시범에서 본 쪽으로만 팔을 돌린다. 그래서 물건마다 시범과 같은 쪽에 와야 하고, 반대쪽이면 못 집는다 (joint1 = 0이 LIMO의 어느 쪽인지는 실물 확인 필요). `places.yaml`의 식기함 앞 목표 방향과 마지막 맞추기가 이 규칙을 지킨다.
- **식탁과 식기함은 검정색으로 정했다 (11/11).** 지금까지 시범은 판지·나무색 위에서 찍었다. 그래서 최종 모델은 검정 바탕에서 새로 찍은 시범으로 학습한다.
- **마지막 맞추기는 바닥 노란 테이프로 한다 (11/11 결정, ADR-9).** 모방학습 정책은 시범과 같은 위치(±2~3 cm, 같은 방향)에서만 믿을 수 있다. 반면 Nav2 정밀도는 5~10 cm다. 그래서 LIMO가 서는 자리를 바닥에 노란 마스킹 테이프로 표시하고, 도착 뒤 앞 카메라로 테이프를 보고 방향과 거리(식탁·식기함과 5 cm, 바퀴 기준)를 맞춘다. 서버는 권혁신이 만든다 (미구현). 서버가 생기기 전에는 `use_align: false`로 둔다. 확인 필요: 테이프 모양과 위치, 앞 카메라가 바로 앞 바닥을 볼 수 있는지.
- **위치 숫자:** `config/places.yaml`은 가짜 값이다. 실물 식당 지도를 만든 뒤, LIMO를 각 위치에 세워 두고 `/amcl_pose`를 읽어 채운다.
- **배터리 토픽:** LIMO가 전압을 어떤 토픽으로 내보내는지 확인해야 한다. LIMO는 9.4 V에서 경고음을 내고 꺼진다.
- **BT 노드 이름:** 김정후 3-1 BT 구조 조사와 맞춘다. 지금 이름은 가칭이다.
- 맵 갱신(시나리오 1단계)과 사람 지나가면 멈춤(3-1단계)은 BT가 아니라 Nav2 쪽에서 처리한다.

## 결과 기록·점수 (11/16 추가, 11/19 도움 요청 없앰)

다른 로봇 과제(RoboCup@Home 식탁 차리기, 서빙로봇)에서 쓰는 방식을 가져왔다. 근거와 전체 적용 목록은 `docs/design/applied-practices.md`.

- **사람에게 요청하지 않고 결과만 말한다 (11/19 팀장 결정).** 주문이 끝날 때 다 놓았으면 "완료", 아니면 "1번 테이블, 4개 중 3개를 놓았습니다." 한 문장. 무엇을 왜 못 했는지는 `runs.jsonl`의 `failed`·`given_up`·`deferred`·`dropped`에 남는다. 그래서 도움 요청 횟수(`helps`)는 항상 0이다.
- **주문마다 결과 한 줄을 남긴다.** `~/.ros/ts_runs/runs.jsonl` (설정 `log_dir`). 들어가는 것: 전부 성공 여부, 걸린 시간, 자리당 시간, 도움 요청 문장, 놓다가 실패한 횟수, 단계별 실패 횟수(`stage_fail`), 작업별 시도 횟수와 시간. 연습 때마다 성공률·자리당 시간·도움 횟수를 이 파일로 모은다.
- **점수를 계산한다.** 집기 +50, 놓기 +100, 전부 성공 보너스 +250, 도움 요청 −100, 놓다가 실패 −40 (설정 `score`, 임시 점수). `MISSION_DONE` 줄에 점수와 도움 요청 횟수가 같이 나온다.

## 스피커 안내 (11/16, PR #53 송우주 요청)

**결론: BT는 `/ts/say`(std_msgs/String)에 문장만 보낸다. 소리로 내는 것은 `ts_voice`의 `say_node`다.** 문장은 `docs/design/speaker.md`의 표를 따르고, `config.yaml`의 `speech`에서 바꾼다. 문장을 빈 문자열로 두면 그 안내는 말하지 않는다.

| 안내 | 문장 (기본값) | 어디서 | 몇 번 |
|---|---|---|---|
| 주문 확인 | `{table}번 테이블 {people}명 세팅 주문을 확인했습니다.` | `OrderReceived` 가 주문을 받아들였을 때 | 주문마다 한 번. 거절한 주문은 말하지 않음 |
| 시작 | `{table}번 테이블 세팅을 시작합니다.` | 주문 확인 바로 뒤 | 주문마다 한 번 |
| 완료 | `{table}번 테이블 세팅을 완료했습니다.` | `ReportDone` | 모든 작업이 성공하고 실패·뺀 작업·중단·잠금이 없을 때만 한 번 |
| 사람 가까이 | `사람이 가까이에 있습니다. 잠시 멈추겠습니다.` | `person_near_topic` 구독 | 신호가 false → true 로 바뀔 때 한 번. true 가 계속 와도 다시 말하지 않음 |
| 결과 (11/19) | `{table}번 테이블, {total}개 중 {placed}개를 놓았습니다.` | `ReportDone` | 다 못 놓았을 때 끝에 한 번 |
| 안전 잠금 (11/19) | `안전을 위해 멈췄습니다. {reason}` | `ReportDone` | 비상 정지·팔 안전 자세 확인 실패·정지 확인 실패 때 한 번 (요청이 아니라 상태 안내) |

- **인원:** 주문 `"1 2"`의 두 번째 숫자(자리 수)를 인원으로 쓴다. 주문에 인원이 따로 들어오지는 않는다. 1인 1자리라서 같다고 본다.
- **일부만 놓았을 때:** "완료"라고 하지 않는다. 대신 결과 문장("4개 중 3개를 놓았습니다")만 말한다. 사람에게 부탁하는 문장은 없다 (11/19).
- **사람 가까이:** 저장소에 아직 사람 감지 기능이 없다 (11/16 검색). 그래서 기본은 꺼짐(`person_near_topic: null`)이고, 감지가 생기면 그 `std_msgs/Bool` 토픽 이름만 넣으면 된다. BT는 이 신호로 **말만** 한다. 실제 정지는 주행 제어(Nav2 쪽)가 하고, 음성이 안 나와도 정지는 그대로다.
- `/ts/say` 는 전달 확인이 없다. 그래서 안전 동작은 음성이 나왔는지에 기대지 않는다.

**실행 (launch 없음):** BT는 `run_bt.sh`(py_bt_ros)로 데스크탑에서 돈다. 반면 `say_node`는 스피커가 꽂힌 LIMO 호스트(Humble)에서 돈다. 그리고 지금 `ts_bringup`에는 시뮬레이션 launch만 있고 실물 통합 launch는 없다. 그래서 BT 쪽에 launch 인자를 따로 만들지 않았다. `ts_voice`(PR #53)가 `dev`에 합쳐진 뒤 LIMO에서 따로 켠다 (설치는 `ts_voice/README.md`):

```bash
# LIMO 호스트 (table_setting_ws 를 빌드하고 source 한 뒤)
ros2 run ts_voice say_node --ros-args -p alsa_device:=default
```

BT와 LIMO가 같은 ROS 네트워크에 있어야 `/ts/say`가 닿는다. 데스크탑 ↔ LIMO 연결은 아직 확인하지 않았다 (위 "아직 정해야 할 것"). 가짜 서버 시험에서는 `mock_servers.py`가 스피커 대신 `/ts/say`를 받아 `SAY` 줄로 적는다. `test_mock.sh`는 끝에 그 문장들을 보여 준다.
