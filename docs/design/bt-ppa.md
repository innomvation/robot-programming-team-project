# BT 재설계: PPA(Backward chaining) 방식 (11/19)

담당: 권혁신 · 브랜치 `feature/bt-ppa-redesign` · 바탕: 11/19 교수님 미팅(BT 지적), 11/19 실물에서 정한 이동·주차 구조

## 결론 먼저

- 예전 트리는 위쪽이 거의 **Sequence(차례로 하기)만** 있었다. 그래서 상태 기계와 다를 게 없었고, "다른 방법 고르기"는 Python 코드(`Replan`, `PlanAttempt`) 안에 숨어 있었다.
- 새 트리는 **목표 조건 "모든 자리 완료"에서 거꾸로** 펼쳤다. 사후조건마다 `Fallback[조건 확인, 그 조건을 만드는 Sequence(사전조건들 …, 행동)]` 꼴이다. 이 방식을 PPA(Postcondition-Precondition-Action)라고 한다.
- **반응성(Reactivity)**: 매 tick 다시 봐야 하는 것(비상 정지, 배터리, 사람 접근, 쥔 물건 떨어뜨림)은 `ReactiveSequence`가 본다. 조건이 깨지면 그 tick에 하던 동작을 취소한다.
- **다른 방법 고르기는 Fallback 자식**이 됐다. 예: 집기 = 보통 → 물러났다 다시 → 다음 후보 → 팔 접고 실패. 식기함 옆에 서기 = Nav2 → 물러나 costmap 비우고 Nav2 → 물러났다 다시 주차 → 반대쪽 출발점 → 위치·가구 다시 찾기 → 기다렸다 다시.
- **사람에게 도움을 요청하지 않는다** (11/19 팀장 결정). 방법을 다 써도 안 되면 그 작업을 **미루고** 다른 작업을 먼저 한 뒤 한 번 더 하고, 그래도 안 되면 **포기로 기록하고 계속**한다. 끝에는 결과만 말한다 ("4개 중 3개를 놓았습니다"). 멈추는 것은 **안전 잠금**뿐이다 (아래 "안전 잠금과 사람 요청의 구분").
- 예전 `Replan` 한 노드가 하던 일은 셋으로 나눴다: ① 방법 고르기(Fallback 자식), ② 작업 결과 판단(조건 노드 + Fallback, `task_outcome.xml`), ③ 순서 정렬(`SortQueue`).
- 기존 기능(정지 보장, 순서 다시 정렬, 음성 안내, 팔 안전 접기)은 그대로 두었다. 가짜 서버 시험 정지 보장 10, 리플랜 10, PPA 9, 서버 규칙 6개가 모두 통과한다 (아래 "시험"). 사람 요청을 없애면서 바뀐 기대 동작은 시험도 같이 고쳤다 (8절 표).

![새 트리](../assets/bt-ppa.png)

작업 결과 처리 서브트리(④)는 [`bt-ppa-outcome.png`](../assets/bt-ppa-outcome.png)에 따로 그렸다. 그림은 `scripts/bt_graph.py`가 XML에서 만든다 (트리를 고치면 다시 실행).

---

## 1. BT와 상태 기계 비교

상태 기계(FSM, Finite State Machine)는 "지금 상태 + 일어난 일 → 다음 상태" 전환표로 행동을 정한다. BT(Behavior Tree, 행동 트리)는 매 tick 뿌리에서 아래로 내려가며 조건과 행동을 다시 평가한다.

| 특징 | 상태 기계 | BT |
|---|---|---|
| 모듈성 (일부를 떼어 재사용) | 전환이 상태마다 묶여 있어서, 상태 하나를 옮기면 들어오고 나가는 전환을 모두 고쳐야 한다 | 서브트리는 성공·실패만 돌려주므로 그대로 떼어 붙인다 (예: `at_holder.xml`을 집기 방법 3곳에서 씀) |
| 가독성 | 단순한 순서 작업은 상태 기계가 더 읽기 쉽다 | 위에서 아래, 왼쪽에서 오른쪽으로 읽으면 우선순위가 보인다 |
| 반응성 (조건이 바뀌면 바로 다른 행동) | 모든 상태에서 "배터리 부족" 같은 전환을 각각 넣어야 해서 전환 수가 크게 는다 | `ReactiveSequence` 맨 앞에 조건 하나를 두면 그 아래 모든 행동에 적용된다 |

- 교수님 말씀: "Sequence만 쓰면 상태 기계도 표현할 수 있다. Fallback으로 반응성을 살려라."
- 그래서 이번 재설계의 기준은 "Sequence 나열을 줄이고, 사후조건마다 Fallback으로 대안을 두고, 감시가 필요한 곳은 Reactive로" 이다.

## 2. 관련 논문 (교수님이 말한 것)

| 문헌 | 내용 | 링크 |
|---|---|---|
| Colledanchise & Ögren, *Behavior Trees in Robotics and AI: An Introduction* (CRC Press, 2018) | BT 교과서. 상태 기계의 전환은 goto 문과 같아서 반응성과 모듈성을 함께 얻기 어렵다고 설명한다. PPA와 Backward chaining도 이 책에 나온다 | [arXiv 1709.00084](https://arxiv.org/abs/1709.00084) |
| Colledanchise, Almeida, Ögren, "Towards Blended Reactive Planning and Acting using Behavior Trees", ICRA 2019 | PPA로 트리를 자동으로 펼치는 방법. 옮기다 떨어뜨리면 다시 계획하지 않고 자동으로 다시 줍는 예시가 우리 과제와 같다 | [arXiv 1611.00230](https://arxiv.org/abs/1611.00230) |
| Iovino, Förster, Falco, Chung, Siegwart, Smith, "On the programming effort required to generate Behavior Trees and Finite State Machines for robotic applications", ICRA 2023 | **교수님이 말한 "약 3년 전 학회 논문"으로 보인다** (2022년 9월 arXiv, ICRA 2023 투고). 모바일 매니퓰레이터 작업에서 Backward chaining BT가 상태 기계보다 고치는 데 드는 노력이 적다고 보고했다 | [arXiv 2209.07392](https://arxiv.org/abs/2209.07392) |
| Iovino 외, "Comparison between Behavior Trees and Finite State Machines" (2024, T-RO 투고) | 같은 그룹의 후속 논문. 반응성·모듈성·가독성을 지표로 정해 직접 비교했다 | [arXiv 2405.16137](https://arxiv.org/abs/2405.16137) |

- 확인한 것: 위 링크의 제목·저자·연도 (11/19 arXiv 페이지 확인). Iovino 2022 논문의 arXiv 페이지에는 "ICRA 2023에 투고"라고만 적혀 있다. 실제 게재 여부는 **확인 필요**.
- 확인 못 한 것: "상태 기계는 세 가지 중 **두 가지만** 가질 수 있다"는 문장 그대로는 어느 논문에서도 찾지 못했다 (**확인 필요**). Iovino 2024가 세 가지를 함께 비교한 논문이라서, 교수님 말씀은 이 그룹의 연구를 요약한 것일 가능성이 크다 [추측].

## 3. PPA (사후조건 ← 행동 ← 사전조건)

```
Fallback(                      ← "이 사후조건을 만족시켜라"
  사후조건 확인,               ← 이미 되어 있으면 아무것도 안 함
  Sequence(사전조건1, 사전조건2, …, 행동)   ← 아니면 사전조건을 갖춘 뒤 행동
)
각 사전조건도 같은 꼴로 다시 펼친다 (Backward chaining).
```

- **Forward 트리**(1단계 → 2단계 → 3단계 나열)는 상태 기계와 같다. 이미 된 일도 다시 하고, 되돌려진 일(떨어뜨림)은 알아채지 못한다.
- **Backward 트리**는 매 tick 조건을 다시 본다. 그래서 이미 된 일은 건너뛰고, 되돌려진 일은 다시 한다.
- 우리 트리에서 펼친 모양:

```
모든 자리 완료                     = Fallback[ AllSeatsDone, 작업 처리 → 완료 확인 ]
 └ 물건이 자리에 놓임 (작업마다)    = Fallback[ ItemAtSeat, ReactiveSequence( 쥐고 있음, 자리 옆에 서 있음, 놓기 ) ]
    ├ 물건을 쥐고 있음             = Fallback[ Holding, 집기 방법 Fallback( 보통 / 물러났다 다시 / 다음 후보 / 팔 접고 실패 ) ]
    │   └ 각 방법 = Sequence( 팔 접기(펴져 있으면), UseMethod(이 방법 써도 되나?), 식기함 옆에 서 있음, 찾기, 집기 )
    │       └ 식기함 옆에 서 있음 = Fallback[ AtStation, ReactiveSequence( 사람 없음, 서기 방법 Fallback(…) ) ]
    └ 자리 옆에 서 있음            = (식기함과 같은 모양, at_seat.xml)
```

## 4. 반응성: 어디에 Reactive를 넣었나

| 위치 | 매 tick 보는 조건 | 깨지면 |
|---|---|---|
| 최상위 `ReactiveSequence` "매 tick 안전 확인" | `NoEStop`(비상 정지), `BatteryOk`(배터리) | 하던 동작을 모두 취소(halt) → 팔 접기 → 홈 → 결과 보고. 비상 정지는 잠금까지 건다 |
| `set_one_item` 의 `ReactiveSequence` "놓기 사전조건" | `Holding`(쥐고 있나, `holding_topic`이 있으면 떨어뜨림 감지) | 자리로 가던 이동을 취소하고 바로 다시 집으러 간다 |
| `at_holder`·`at_seat` 의 `ReactiveSequence` | `WaitPersonClear`(사람 가까이) | 주행·주차를 취소하고 기다렸다가, 사람이 비키면 다시 보낸다. 팔 동작 중(이미 주차함)에는 멈추지 않는다 |

- **py_bt_ros에 `ReactiveSequence`·`ReactiveFallback`이 정말 있나?** 있다 (`py_bt_ros/modules/base_bt_nodes.py`). 하지만 그대로 쓰면 안 되는 점 두 가지를 찾았다.
  1. 프레임워크의 `Sequence`·`Fallback.halt()`는 인덱스만 되돌리고 **자식에게 halt를 전하지 않는다.** `ReactiveSequence`·`ReactiveFallback`에는 halt가 아예 없다. 그러면 Reactive의 조건이 깨져도 손자인 `GoTo`가 취소되지 않는다.
  2. Reactive 노드가 앞 자식이 다시 RUNNING이 되었을 때 뒤에서 하던 자식을 멈추지 않는다 (BT.CPP는 멈춘다).
  - 그래서 `bt_nodes.py`에 같은 이름의 클래스를 다시 만들었다 (프레임워크 코드는 고치지 않음, `bt_constructor`가 시나리오 모듈에서 이름으로 클래스를 찾기 때문에 가능). 프레임워크가 매 tick `tree.reset()`으로 상태를 지우므로, `reset()`에서 진행 위치(인덱스)는 지우지 않는다.
- Reactive 노드는 매 tick 첫 자식부터 다시 돌기 때문에, 진행 중인 행동보다 앞에는 **조건 노드만** 둔다. 행동이 취소되면 `TimedAction.halt`가 취소를 보내고, 다음 동작은 서버가 멈췄다고 확인해 준 뒤에만 나간다 (정지 보장 규칙 그대로).
- 집기·놓기가 위에서 취소되면 BT는 결과를 못 보므로 "쥐었는지 모름"으로 둔다. 그래서 팔은 carry 자세로 정리하고 홈으로 가지 않는다.

## 5. 이동·주차 (11/19 실물 구조)

```
식기함 옆에 서기 (Fallback)
├─ 이미 옆에 서 있나? (AtStation)
├─ [사람 없음 확인하며] Fallback
│   ├─ Sequence: 출발점 확보 → 옆면 따라 들어가기(Park)
│   │    출발점 확보 = Fallback: Nav2 / 30 cm 물러나고 costmap 비운 뒤 Nav2
│   ├─ (출발점까지는 왔으면) 30 cm 물러났다가 옆면 따라 다시 주차
│   ├─ 반대쪽(다른) 출발점으로 Nav2 → 주차
│   ├─ 위치 다시 맞추기 + 가구 다시 찾기 (Relocalize) → Nav2 → 주차
│   ├─ 기다렸다 다시 (block_wait_s 10 s, 사람이 지나가는 경우) → costmap 비우기 → Nav2 → 주차
│   └─ 실패 기록만 남김 (StationFailed) → 작업 결과 처리가 미룸 또는 포기
```

- 11/19 오후 팀장 결정으로 맨 끝의 "도움 요청 안내 후 멈춤"을 없애고 ②~④ 가지(반대쪽 출발점, 위치·가구 다시 찾기, 기다렸다 다시)를 넣었다.
- `Relocalize`는 `/ts/relocalize`(std_srvs/Trigger)를 부른다. 실행기가 "AMCL 위치 다시 맞추기 + 라이다로 식기함·식탁 옆면 다시 찾기"를 하고 결과로 출발점을 고친다 (**실행기 구현 필요**). 서버가 없으면 이 가지는 건너뛴다.

- 출발점 = 식기함·식탁의 긴 옆면과 평행, 옆면에서 13 cm, 판 뒤 끝보다 25 cm 뒤 (`places.yaml`의 `approach`). 반대쪽 출발점은 `approach_opposite`이고, 아직 실물 값이 없어서 그 가지는 움직이지 않고 건너뛴다 (**실측 필요**). 반대쪽에서 들어가면 식기가 LIMO의 반대편에 오므로, 팔이 어느 쪽으로 집는지와 맞는 점인지도 **확인 필요**. 시험은 임시 좌표를 넣은 사본으로 돌렸다.
- 주차 성공 범위: 간격 0.5~8 cm (목표 3 cm), 앞뒤 ±5 cm, 방향 ±5° (`config.yaml park`). 서버가 성공이라고 해도 BT가 결과 측정값으로 한 번 더 본다.
- **행동마다 시간 제한**: Nav2는 `nav_progress_s`(30 s) 동안 남은 거리(`distance_remaining` feedback)를 `nav_min_progress_m`(5 cm)도 못 줄이면 취소하고 실패한다 (11/19 실물에서 2분 동안 제자리걸음). 전체 시간 제한(`timeouts_s.nav` 120 s)은 따로 있다. 주차는 `timeouts_s.park` 40 s.
- "30 cm 물러나기"는 지금 **임시로 Nav2 목표**(마지막 목표에서 30 cm 뒤)로 보낸다. 실행기에 라이다로 막힘을 보며 똑바로 후진하는 동작이 생기면 그것으로 바꾼다 (아래 7절).

## 6. 안전 잠금과 사람 요청의 구분 (11/19 팀장 결정)

**결론: BT는 사람에게 아무것도 부탁하지 않는다. 멈추는 것은 안전 잠금 세 가지뿐이고, 이것은 요청이 아니라 잠금이다.**

| 경우 | 지금 동작 | 사람 개입 |
|---|---|---|
| 서기·집기·놓기 방법을 다 써도 안 됨 | 미룸 → 다른 작업 먼저 → 한 번 더 → 또 안 되면 포기 기록하고 계속 | 없음 |
| 식기함에 물건 없음 | 그 물건 작업을 뒤로 미룸 → 한 번만 다시 확인 → 포기 기록하고 계속 (예전: "채워 주세요") | 없음 |
| 쥔 채 집기 실패 (이동 자세까지 못 감) | 쥔 채 이동 자세(carry)로 만든 뒤 새로 집지 않고 그대로 자리에 가서 놓음 (예전: 멈추고 사람 호출) | 없음 |
| 집기·놓기 결과를 못 받음 (쥐었는지 모름) | carry 자세 → 쥔 것으로 보고 놓기 시도. 실제로 빈손이면 놓기 서버가 `ERR_NOT_HOLDING`으로 알려 주고, 그때 다시 집음 (예전: 멈추고 사람 호출) | 없음 |
| 쥔 채로 놓기를 끝내 못 함 | 남은 작업을 끝내고 쥔 채 이동 자세로 홈 (예전: 제자리 정지) | 없음 |
| 시간·배터리 부족 | 우선순위 낮은 것부터 빼거나 남은 작업을 멈추고 홈 | 없음 |
| **비상 정지** | **안전 잠금**: 모든 동작 취소, 제자리 정지 | 해제 신호(`/ts/human_ok`) |
| **팔 안전 자세 확인 실패** (`/ts/fold_arm`·`carry_arm` 없음·실패·시간 초과) | **안전 잠금**: 팔이 펴진 채일 수 있어 주행·다시 시도를 하지 않음 | 해제 신호 |
| **취소한 동작의 정지 확인 실패** | **안전 잠금**: 멈췄는지 모르는 채 다음 동작을 보내지 않음 (정지 보장 규칙) | 해제 신호 |

- 안전 잠금 때 스피커는 "안전을 위해 멈췄습니다. (이유)"라고 **상태만** 말한다. "도와주세요", "직접 놓아 주세요" 같은 부탁 문장은 없앴다.
- 세 번째(정지 확인 실패)는 팀장이 말한 두 가지(비상 정지, 팔 안전 접기 실패)에 없던 것이다. 하지만 정지 보장의 핵심이라 안전 잠금으로 분류했다 (**팀장 확인 필요**).
- 끝날 때 음성: 다 놓았으면 "N번 테이블 세팅을 완료했습니다.", 아니면 "N번 테이블, 4개 중 3개를 놓았습니다." 한 문장만 말한다. 무엇을 못 했는지는 `runs.jsonl`의 `failed`·`given_up`·`deferred`·`dropped`에 남는다.

## 7. Replan을 나눔: 바뀐 점 표

### 6-1. 트리 전체

| 항목 | 바꾸기 전 (3dc7ba6) | 바꾼 뒤 |
|---|---|---|
| 맨 위 구조 | `Sequence`: 주문 → ForEachTask → 완료 확인 → Replan → ForEachTask 한 번 더 → 홈 | 목표 조건 `Fallback[AllSeatsDone, RetryUntilSuccessful(Sequence(SortQueue, ForEachTask, CheckAndRequeue))]` |
| 빠진 것 다시 가져오기 | 두 번째 ForEachTask를 그대로 복사 | 완료 확인이 빠진 것을 넣으면 실패 → 같은 가지를 한 번 더 (`recheck_rounds`까지) |
| 배터리 | 작업을 시작할 때 한 번만 봄 | 매 tick (최상위 Reactive). 낮아지면 하던 동작 취소 |
| 비상 정지 | 없음 | 매 tick (`estop_topic`), 잠금까지 |
| 사람 접근 | 말만 함 | 말하고, 주행·주차를 멈추고 기다림 (`person_pause_nav`) |
| 작업 하나 | `Sequence(PlanAttempt, BatteryOk, Fallback(Holding, …), GoTo seat, Align seat, Fallback(Place, …))` | `Fallback[ItemAtSeat, ReactiveSequence(쥐고 있음, 자리 옆에 서 있음, 놓기)]` |
| 떨어뜨림 | 자리까지 가서 놓기가 실패해야 앎 | 운반 중 바로 알아채고 이동 취소 → 다시 집기 |
| 쥔 채 놓기 실패 | 다시 할 때 자리로 다시 Nav2 | 이미 주차해 있으면 놓기만 다시 |
| 이동 | Nav2 한 번 + 테이프·라이다 맞추기(Align) | 출발점까지 Nav2 + 옆면 따라 주차(Park). 각 단계마다 대안 가지 |
| 가지 로그 | 없음 | `가지[식기함 출발점 확보] GoTo[holder] 실패 → 30 cm 물러나 costmap 비우고 Nav2` 같은 줄, `작업 결과: plate@table1_seat1 → retarget` |
| 도움 요청 | 서기 실패, 빈 물건, 쥔 채 실패, 못 한 작업마다 사람에게 부탁 | 없음. 안전 잠금 3가지만 멈춤 (6절) |

### 6-2. Replan이 하던 일

| 하던 일 | 바꾸기 전 | 바꾼 뒤 |
|---|---|---|
| ① 다시 시도할 방법 고르기 | `PlanAttempt`(Python)가 직전 실패 단계로 normal/reapproach/alt_approach/next_candidate/replace_only/probe 중 하나를 골라 `bb['plan']`에 적음. 트리에는 한 경로만 있음 | 방법이 `set_one_item`의 **Fallback 자식**이다. 각 자식 맨 앞 `UseMethod`가 "이 방법을 지금 써도 되나"(직전 실패 단계, 시도 횟수, 빈 물건, 중단)만 본다. alt_approach는 `at_holder`의 출발점 확보 가지로, replace_only는 `Holding`·`AtStation`이 참이면 건너뛰는 PPA 성질로 대신했다 |
| ② 이 작업을 다시/넘김/미룸/포기 | `decide()` 함수 안의 if 문 | `task_outcome.xml`: 조건 노드(`AttemptsLeft` 시도 남음?, `TimeEnough` 남은 시간 충분?, `ItemEmpty` 물건 다 떨어짐?, `SeatBlocked` 자리 막힘? …) + Fallback. 고른 결과는 `Decide`가 `bb['decision']`에 적고, `ForEachTask`는 큐에 반영만 한다 |
| ③ 남은 순서 정렬 | `Replan` 안에서 같이 | `SortQueue` 노드 하나. seat_first(같은 자리 먼저)가 기본이고, 시간 **목표**(2명 6분, `time_target_s_per_seat` 180 s)보다 늦어지면 물건 우선순위 순으로 바꿔 모든 자리에 중요한 물건부터 놓는다 |
| 시간 예산 | `time_budget_s`를 줄 때만 | 기본 **상한** 2명 10분 (`time_limit_s_per_seat` 300 s). 넘을 것 같으면 `TimeEnough` 실패 → `DropLowPriority`가 우선순위 낮은 물건부터 뺀다 |
| 미룬·포기한 작업 | `records`에 결과만 | 블랙보드 `bb['deferred']`, `bb['given_up']`, `bb['dropped']`에 이유·시각과 함께 남기고 `runs.jsonl`에도 적는다. 끝에 결과 한 문장만 음성으로 ("4개 중 3개를 놓았습니다") |
| 방법을 다 쓴 작업 | 포기 (사람 호출) | R-defer: 한 번 미뤄 다른 작업 뒤에 한 번 더 (`max_defers` 1), 또 안 되면 포기 기록 후 계속 |
| 시도 횟수 | 서브트리를 돌린 횟수 | 이번 라운드에서 쓴 방법 수 (`history`). 한 번 돌릴 때 Fallback이 여러 방법을 써도 `max_attempts`(3)를 넘지 않는다 |

## 8. 액션 노드 인터페이스와 실행기 연결 계획

지금 실물 데모의 다시 시도는 실행기 `demo_runner.py`(저장소 `rpt-demo`, 브랜치 `feature/limo-demo-nav2-v2`) 안의 Python 반복문에 숨어 있다. 그 코드는 다른 작업자가 고치고 있어서 이번에 건드리지 않았다. 대신 BT 쪽에서 액션 인터페이스를 정했다. 실패 이유 코드는 BT가 `bb['last_fail']['code']`에 남긴다.

| BT 노드 | ROS 인터페이스 | 목표 (goal) | 결과 (result) | 실패 이유 코드 (BT) |
|---|---|---|---|---|
| `GoTo` | `nav2_msgs/NavigateToPose` | 출발점 자세 (map, `places.yaml`) | Nav2 상태 | `NO_PROGRESS`(제자리걸음), `TIMEOUT`, `NAV_FAILED`(abort), `REJECTED`, `NO_SERVER`, `NO_TARGET`(반대쪽 출발점 없음), `STOP_UNCONFIRMED` |
| `Park` | `ts_interfaces/ParkAlongSide` (새로 추가) | `station`, `target_gap_m` | `success`, `error_code`, `gap_m`, `along_error_m`, `yaw_error_deg` | `PARK_ERR_<n>`(서버 코드: 1 옆면 못 찾음, 2 범위 밖, 3 장애물, 4 시간 초과, 5 취소, 6 진척 없음, 9 기타), `OUT_OF_TOLERANCE`(BT 재판정), `TIMEOUT` |
| `FindObject` | `ts_interfaces/FindObject` | `object`, `candidate_index` | `found`, `item_absent`, `candidates_total`, `pose` | 실패 단계 `find` + `absent`(식기함에 없음) |
| `PickObject` | `ts_interfaces/PickObject` | `object`, `pose`, `task_id` | `success`, `holding_object`, `error_code`(ERR_EMPTY_GRASP 등) | 서버 `error_code` 그대로 기록, 쥔 채 실패는 중단 |
| `PlaceObject` | `ts_interfaces/PlaceObject` | `object`, `seat`, `target`, `task_id` | `success`, `holding_object`, `error_code` | 놓기 전 실패(쥔 채) / 놓은 뒤 실패(빈손) / `ERR_NOT_HOLDING`(떨어뜨림) |
| `ClearCostmap` | `nav2_msgs/ClearEntireCostmap` (global·local) | 없음 | 없음 | 서비스가 없으면 건너뜀 |
| `Relocalize` | `std_srvs/Trigger` `/ts/relocalize` (새로) | 없음 | `success`, `message` | 서버 없음·실패·시간 초과(20 s)면 그 가지 건너뜀 |
| `WaitFor` | 없음 (BT 안에서 기다림) | `block_wait_s` | — | — |

**실행기 연결 순서 (다음 단계)**
1. 실행기 단계 함수를 액션 서버로 감싼다. `go_station` → `NavigateToPose`는 Nav2 그대로 쓰고, 실행기 안의 "다시 시도·물러나기" 반복은 **지운다** (그 판단은 이제 BT Fallback이 한다).
2. `park_side` → `ParkAlongSide` 서버. 실행기의 옆면 따라가기 코드를 그대로 쓰되, 한 번만 시도하고 측정값과 `error_code`를 돌려준다. cancel이 오면 바로 멈춘 뒤 canceled로 끝낸다.
3. `get` → `FindObject` + `PickObject`, `place` → `PlaceObject`. 이미 정한 서버 규칙(`docs/design/pick-place-contract.md`)을 따른다.
4. `relocalize` → `/ts/relocalize` 서비스. AMCL 위치를 다시 맞추고 라이다로 가구 옆면을 다시 찾아 출발점을 고친다.
5. "30 cm 물러나기"를 실행기의 똑바로 후진 동작으로 바꾼다 (지금은 Nav2 목표로 임시 처리). 그때 `BackOff` 액션(거리, 장애물 정지)을 추가하고 `at_*.xml`의 `GoTo target="back"`을 바꾼다.
6. 그리퍼 쥠 판정을 `holding_topic`(std_msgs/Bool)으로 내보내면 떨어뜨림 감지가 켜진다. 배터리 토픽(`battery_topic`)과 비상 정지(`estop_topic`)도 실물 이름을 확인해 넣는다.
7. 가짜 서버 대신 실행기 서버를 하나씩 붙여(`MOCK_ONLY`) 같은 시험을 다시 돌린다.

## 8-1. BT 단계 `/ts/phase` (11/26 리드)

결론: BT 가 지금 주행 중인지, 팔이 일하는지, 쉬는지를 `/ts/phase` (`std_msgs/String`, transient_local = 늦게 붙은 구독자도 마지막 값을 받음) 로 낸다. 그래서 Jetson CPU 를 많이 쓰는 노드가 자기 차례가 아닐 때 쉴 수 있다.

| 값 | 언제 |
|---|---|
| `drive` | 주행 (`GoTo`, `Turn`, `Dock`, `Park`, `Align`, `Relocalize`, `LeaveStation`, `FindFurniture`) |
| `arm` | 팔 (`FindObject`, `PickObject`, `PlaceObject`, `SafeArm` 접기·쥔 채 자세) |
| `idle` | 시작 때 한 번, 주문 기다림, 결과 보고 뒤 (끝·포기·중단) |

- 한 곳에서 정한다: 움직이는 명령은 모두 `MOTION.begin(이름, key)` 를 지나므로 거기서 key 로 고른다. 동작 잠금을 안 쓰는 `LeaveStation`(cmd_vel)·`FindFurniture` 만 시작할 때 직접 부른다.
- 바뀔 때만 낸다. 동작이 끝나도 다음 동작이 시작될 때까지 앞 값을 유지한다.
- 쉬는 쪽: Nav2 쪽 `ts_dock_detector` 는 `arm` 동안 라이다 계산을 건너뛴다 (구독은 유지, `drive` 가 오면 다음 장부터 바로). 팔 쪽 (손목 카메라 YOLO·arm_daemon) 은 담당자가 `drive` 동안 쉬게 한다.
- 시험: `scripts/test_phase.sh` (1자리 컵 1개: `idle → drive → arm → drive → arm → drive → idle`, 실물 실행 스크립트가 흉내 서버를 안 켜는지).

## 9. 시험 (가짜 서버, 11/19)

| 묶음 | 실행 | 결과 |
|---|---|---|
| 정지 보장 (기존) | `scripts/test_safety.sh` | 10/10 통과 |
| 리플랜 (기존) | `scripts/test_replan.sh` | 10/10 통과 |
| PPA (새로) | `scripts/test_ppa.sh` | 9/9 통과 |
| 집기·놓기 서버 규칙 (기존) | `scripts/test_contract.sh` | 6/6 통과 |
| 단계 `/ts/phase`·실물 흉내 서버 안 켬 (11/26) | `scripts/test_phase.sh` | 9/9 통과 |

새 시험 (`bt_test_cases.py ppa`). 시나리오마다 실행된 가지가 "· 가지[…]" 줄로 출력된다.

| 이름 | 장면 | 확인하는 것 |
|---|---|---|
| P1 | 식기함 가는 Nav2가 제자리걸음 | 1 s(시험값) 뒤 취소, 정지 확인 뒤 "30 cm 물러나 costmap 비우고 Nav2" 가지, costmap 서비스 호출, 2/2 성공 |
| P2 | 주차 한 번 실패 | "30 cm 물러났다가 다시 주차" 가지로 성공, 도움 요청 없음 |
| P3a | 식기함 주차가 5번 연속 실패 | 물러났다 다시 → 반대쪽 출발점 → 위치·가구 다시 찾기 → 기다렸다 다시 → 미룸 → 다른 자리 먼저 → 미룬 작업을 나중에 성공 (2/2) |
| P3b | 컵 자리 주차가 끝까지 안 됨 | 컵 작업마다 미룸 → 한 번 더 → 포기 기록, 접시는 계속 놓음 → "4개 중 2개를 놓았습니다", 홈 복귀 |
| P4 | 운반 중 떨어뜨림 | 하던 Nav2 취소, 다시 집기(집기 3번), 2/2 성공 |
| P5 | 식기함 가는 중 배터리 부족 | 그 tick에 Nav2 취소 → 멈춤 확인 → 팔 접기 → 홈, 중단 기록 |
| P6 | 자리 막힘 | 든 접시는 다른 자리로 넘기고 막힌 자리를 미룸 → 다른 자리 먼저 → 나중에 성공 (`deferred` 기록) |
| P7 | 시간 부족 | 우선순위 낮은 것부터 뺌 → 결과 한 문장 음성 안내 |
| P8 | 전체 흐름: 집기·찾기·놓기 실패, 주차 실패, 자리 막힘, 떨어뜨림, Nav2 제자리걸음을 섞음 | 사람 개입 없이 끝까지 (도움 요청 0, 부탁 문장 0, 잠금 없음, 홈 복귀) |

P3a·P3b·P6·P7·P8과, 예전에 사람 요청이 있던 기존 시나리오(정지 1a·3~6, 리플랜 4·5·9b)는 도움 요청 0회와 부탁 음성 문장 0개도 확인한다. 안전 잠금 시나리오는 "안전을 위해 멈췄습니다" 상태 안내를 확인한다.

사람 요청을 없애면서 기대 동작을 바꾼 기존 시험:

| 시험 | 예전 기대 | 지금 기대 |
|---|---|---|
| 정지 1a 집기 시간 초과 | 쥐었는지 모름 → 중단, 홈 안 감 | carry → 쥔 것으로 보고 놓기 → 2/2, 홈 |
| 정지 2 goal 응답 지연 | 집기 1번, 중단 | 같음 (자리 1개·시도 1번으로 시험 조건을 줄임) |
| 정지 3·4·5·6 (정지 확인 실패, 팔 정리 실패) | 도움 요청 문장 | 안전 잠금 상태 안내 (잠금 동작은 그대로) |
| 리플랜 4·5 빈 물건 | "채워 주세요" 요청 1번 | 요청 없음, 판단 기록 1번, 결과 안내 |
| 리플랜 6 막힌 자리 | 2번 막히면 막힘 | 서기 방법이 늘어 4번 막혀야 막힘 (가짜 서버 막힘 횟수를 4로) |
| 리플랜 8 시간 예산 | "시간이 모자라 … 직접 놓아 주세요" | 결과 한 문장 |
| 리플랜 9b 쥔 채 집기 실패 | 제자리 정지, 사람 호출 | carry → 그대로 놓기 → 2/2 |

**아직 시험하지 않은 것**: 비상 정지(가짜 서버에 발행 기능 없음), 사람 접근 때 주행 정지(기존 8번 시험은 안내와 완주만 본다), 반대쪽 출발점의 실물 좌표.

## 관련 파일
- 트리: `table_setting_ws/src/ts_task_manager/scenarios/table_setting/{table_setting,set_one_item,at_holder,at_seat,task_outcome}.xml`
- 노드: `…/table_setting/bt_nodes.py` (제어 노드 다시 만들기, 조건 노드, `UseMethod`, `Park`, `ClearCostmap`, `Relocalize`, `WaitFor`, `StationFailed`, `CanDefer`, 결과 판단 노드)
- 인터페이스: `table_setting_ws/src/ts_interfaces/action/ParkAlongSide.action`
- 시험: `…/scripts/mock_servers.py`, `bt_test_cases.py`, `test_ppa.sh` / 그림: `…/scripts/bt_graph.py`
