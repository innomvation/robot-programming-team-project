# LIMO 이동 로직과 BT 구조 (그림으로 보기)

> 2026-11-16 작성, 같은 날 정지 보장·리플랜 반영. LIMO가 주문 하나를 처리하며 어디로 어떻게 움직이는지, 그리고 그 순서를 정하는 BT(Behavior Tree, 작업 순서를 나무 모양으로 묶는 방법)가 어떻게 생겼는지를 그림으로 정리했다.
> 사실은 저장소 문서와 BT 코드(브랜치 `feature/bt-table-setting`, PR #45, 커밋 09a140c·29cab33)에서만 가져왔다. 모르는 것은 "확인 필요"로 적었다. 6절(ArUco 마커)은 **결정이 아니라 검토 중인 제안**이다.

## 1. 한 줄 요약과 지금 상태

**한 줄 요약:** LIMO는 물건 하나마다 "식기함 서는 자리 → 식탁 자리 앞"을 왕복하고, 매번 두 단계로 선다. 먼저 Nav2(ROS 표준 자율주행 도구)로 지도 위 목표점 근처까지 가고, 그다음 마지막 맞추기(`AlignToStation`)로 식탁·식기함과의 거리 5 cm와 방향을 맞춘다. 실패하면 같은 방법을 반복하지 않고 **실패 원인에 맞춰 다른 방법으로** 다시 하며, 작업이 끝날 때마다 **남은 작업 순서를 다시 짠다**(리플랜, 5절). 움직이는 명령은 **앞 동작이 멈춘 것을 확인한 뒤에만** 보낸다(정지 보장, 3절).

- **된 것 (가짜 서버로만 확인):** BT 전체 흐름. 진짜 서버 대신 가짜 서버(`mock_servers.py`)를 붙여 시험했다.
  - 성공 경로, 실패 섞기, 쥔 채 실패 (11/9, 11/11).
  - **정지 보장** (11/16, 09a140c): `scripts/test_safety.sh` 9개 시나리오 통과.
  - **리플랜** (11/16, 29cab33): `scripts/test_replan.sh` 10개 시나리오 통과 (리플랜 켬/끔 비교 포함).
  - 자세한 내용: [BT README](https://github.com/innomvation/robot-programming-team-project/blob/feature/bt-table-setting/table_setting_ws/src/ts_task_manager/README.md).
- **안 된 것:** 실물 Nav2 목표점 이동 (실물은 거리 명령 이동만 확인), 마지막 맞추기 서버, 실물 위치 숫자, 진짜 서버로 정지 보장·리플랜 확인. `places.yaml`의 좌표는 **전부 가짜 값**이다. `ts_navigation` 패키지는 빈 폴더다.

## 2. 전체 시나리오에서 LIMO가 움직이는 순서

주문 하나("1번 테이블 2자리")를 받으면 BT는 작업 목록을 **물건 × 자리**로 만든다. 기본 순서는 물건 우선순위가 바깥이다 (접시를 자리마다 다 놓고 → 컵 → 수저, `replan.order: item_first`). 설정을 `seat_first`로 바꾸면 한 자리를 다 차리고 다음 자리로 간다. 2자리 × 4종이면 식기함 왕복이 8번이다. 지금 설정(`config.yaml`)은 중간평가용으로 컵만 한다.

```mermaid
flowchart TD
    Home["홈에서 주문 대기"] --> Order["주문 받음 /ts/order"]
    Order --> Next{"남은 작업이 있나"}
    Next -- "있음" --> Plan["시도 계획 PlanAttempt: 이번엔 어떤 방법으로"]
    Plan --> Bat{"배터리 충분한가"}
    Bat -- "예" --> Hold{"이 물건을 이미 들고 있나"}
    Hold -- "아니오" --> Back["필요할 때만: 팔 접기 확인, 경유점으로 물러남"]
    Back --> NavH["식기함 서는 자리로 이동 - Nav2, holder_a 또는 holder_b"]
    NavH --> AlignH["마지막 위치 맞추기"]
    AlignH --> Pick["팔: 찾기, 후보 번호 지정 · 집기"]
    Pick --> NavS["자리 앞으로 이동 - Nav2, 든 채"]
    Hold -- "예, 집기 건너뜀" --> NavS
    NavS --> AlignS["마지막 위치 맞추기"]
    AlignS --> Place["팔: 놓기"]
    Place -- "성공" --> RP["Replan: 남은 순서 다시 정렬"]
    NavH -. "실패" .-> Fail{"어느 단계든 실패"}
    AlignH -. "실패" .-> Fail
    Pick -. "실패" .-> Fail
    NavS -. "실패" .-> Fail
    AlignS -. "실패" .-> Fail
    Place -. "실패" .-> Fail
    Fail --> RP
    RP -- "시도가 남음: 다른 방법으로, 작업당 최대 3번" --> Plan
    RP -- "든 채 자리가 막힘: 다른 자리로 넘김" --> Plan
    RP -- "다음 작업 / 미룸 / 포기 / 뺌" --> Next
    RP -- "쥔 채 실패 또는 결과 모름: 중단" --> Stop["중단: 쥔 채 이동 자세, 홈으로 안 감"]
    Fail -- "정지 확인 실패 또는 팔 정리 실패" --> Latch["잠금: 제자리 정지, 사람이 /ts/human_ok 보낼 때까지 아무것도 안 움직임"]
    Next -- "없음" --> Check["완료 확인: 빠진 것만 다시 넣고 순서 다시 정렬, 한 번만"]
    Check -- "빠진 것 있음" --> Next
    Check -- "다 있음 또는 이미 한 번 함" --> Fold["팔 정리"]
    Bat -- "아니오, 남은 작업 멈춤" --> Fold
    Fold -- "성공" --> GoHome["홈으로 이동 - Nav2"]
    Fold -- "실패" --> Latch
    GoHome --> Report["결과 보고 · 도움 요청 문장"]
    Stop --> Report
    Latch --> Report
    Report --> Home
```

- **미룸(defer):** 식기함에 물건이 없거나(R-empty) 자리로 가는 길이 막혔으면(R-seat) 그 작업을 맨 뒤로 보내고 다른 작업을 먼저 한다. 빈손일 때만 한다.
- **다른 자리로 넘김(retarget):** 물건을 든 채 자리가 막혔으면, 같은 물건이 필요한 다른 자리에 먼저 놓는다. 원래 자리는 뒤로 간다.
- **뺌(dropped):** 시간 예산이나 배터리가 모자랄 것 같으면 우선순위 낮은 물건부터 남은 작업을 뺀다. 실패와 따로 기록한다 (`time_budget_s`·`battery_drop_v`, 지금 설정은 둘 다 `null`이라 꺼져 있다).
- **놓은 뒤 실패**(빈손이지만 위치가 틀림)는 바로 다시 하지 않는다. 물건이 어디 있는지 모르기 때문이다. 완료 확인이 빠졌다고 하면 다시 가져온다.
- **잠금(latch):** 취소한 동작이 5초 안에 멈췄다는 확인이 없거나, 팔 정리(`/ts/fold_arm`·`/ts/carry_arm`)가 실패하면 건다. 잠금 중에는 다시 시도·다음 작업·홈 주행·새 주문을 모두 하지 않고, 결과 보고와 도움 요청만 한다. 사람이 로봇을 확인한 뒤 `/ts/human_ok`를 보내면 풀린다.
- 지도 자동 갱신(데모 도입)과 이동 중 사람이 지나가면 멈춤은 BT가 아니라 Nav2 쪽에서 처리한다 (BT README). 둘 다 아직 조사 중이다. 반면 "세팅 중 사람이 팔에 다가오면 팔 정지"(설계 개요 8단계)는 BT에도 서버 약속에도 아직 없다 (확인 필요).

**이동 단계별 정리:**

| 이동 | 어디서 어디로 | 무엇으로 | 성공 기준 | 실패하면 | 지금 구현 |
|---|---|---|---|---|---|
| ① 식기함 가기 | 홈 또는 직전 자리 → 이 물건의 서는 자리 | Nav2 목표 `holder_spots.holder_a`/`holder_b` (물건별로 `item_spot`이 고름) | Nav2가 도착 성공을 돌려줌 | 다음 시도는 alt_approach(경유점 거쳐 들어오기) → reapproach(물러났다가 다시) | 가짜 서버만 |
| ② 식기함 맞추기 | 서는 자리 근처 → 정확한 자리 | `AlignToStation` station=`holder_a`/`holder_b` | `success`=true | reapproach → alt_approach | 서버 없음 |
| ③ 자리 가기 | 식기함 → 자리 앞 (물건을 든 채) | Nav2 목표 `tables.N.seats.M.approach` | Nav2 도착 성공 | 놓기만 다시(집기 건너뜀). 2번 실패하면 그 자리를 "막힘"으로 보고 뒤로 미룸, 든 물건은 같은 물건이 필요한 다른 자리로 넘김 | 가짜 서버만 |
| ④ 자리 맞추기 | 자리 앞 근처 → 정확한 자리 | `AlignToStation` station=`table1_seat2` 형식 | `success`=true | ③과 같음 | 서버 없음 |
| ⑤ 홈 복귀 | 마지막 위치 → 홈 | Nav2 목표 `home` | 결과와 상관없이 다음으로 (ForceSuccess) | 쥐었거나 쥐었는지 모를 때, 팔 상태를 모를 때, 잠금일 때는 출발하지 않음. 바로 앞 팔 정리가 실패해도 안 감 | 가짜 서버만 |

**방 배치 (위에서 본 그림, ADR-7·ADR-9 범위만):** 식탁 3개를 오른쪽 벽에 세로 한 줄로 붙이고 위에서부터 1·2·3번이다. 식기함(60×40 cm)은 짧은 변을 왼쪽 벽에 붙인다. 전체 약 2 m × 3.6 m이고, 식탁 사이 50 cm 이상, 식기함 위·아래 50 cm 이상, 식기함~식탁 줄 1 m 이상 띄운다.

```
 왼쪽 벽                                    오른쪽 벽
  ‖                                          ‖
  ‖                          자리 앞 → [식탁 1]‖
  ‖ ← ①  holder_b (컵·수저, 벽을 봄, 테이프)  ‖
  ‖[==== 식기함 60x40 ====]  자리 앞 → [식탁 2]‖
  ‖ ← ②  holder_a (접시, 벽을 봄, 테이프)     ‖
  ‖                          자리 앞 → [식탁 3]‖
  ‖      H = 홈 (위치 확인 필요)               ‖
```

- ①② = 식기함 앞에서 LIMO가 서는 두 자리다 (ADR-9 6번). 위쪽 ①은 `holder_b`(컵·수저 자리, ADR-7의 B), 아래쪽 ②는 `holder_a`(접시 자리, ADR-7의 A)다. 물건별 자리는 `config.yaml`의 `item_spot`이 정한다: 접시 `holder_a`, 컵·숟가락·젓가락 `holder_b` (11/16 팀장 확정).
- LIMO는 식기함 긴 변에 **나란히**, 두 자리 모두 **벽(왼쪽 벽)을 보고** 선다 (그림의 ←, ADR-9 12번, 11/16 팀장 확정). 그래서 위쪽 ①에서는 식기함이 LIMO 왼쪽(컵·수저가 왼쪽), 아래쪽 ②에서는 식기함이 LIMO 오른쪽(접시가 오른쪽)에 온다. 식기함의 어느 지점 옆에 서는지는 **확인 필요**다. `places.yaml`의 좌표는 가짜다.
- 홈 위치, 식탁 앞에서 나란히 서는지 정면으로 서는지(ADR-4 비교 예정)도 **확인 필요**다. 그림의 칸 크기는 비율이 맞지 않는다.

## 3. 이동 한 번의 속 구조 (두 단계)

이동 한 번은 "큰 이동"과 "마지막 맞추기" 두 단계다. 둘로 나눈 이유는 정밀도 차이다. 모방학습 정책(사람 시범을 보고 배운 팔 동작 모델)은 시범과 같은 위치 ±2~3 cm, 같은 방향에서만 믿을 수 있다. 반면 Nav2만으로는 그보다 크게 어긋난다.

1. **큰 이동 (Nav2):** 저장된 지도 위 목표점(`places.yaml`)까지 경로를 계산해 간다. 문서에 적힌 정밀도는 "5~10 cm"(BT README, `AlignToStation.action` 주석)이고, 시뮬 시험(11/3)에서는 목표와 실제 위치가 5.4~14.9 cm 달랐다 ([2026-11-03 기록](../status/2026-11-03-restaurant-map.md)). 실물 값은 아직 없어 **측정 필요**다 (applied-practices L9).
2. **마지막 맞추기 (`AlignToStation`):** 도착한 뒤 앞 카메라로 바닥 노란 테이프를 보고 방향을 테이프와 나란히, 거리를 식탁·식기함과 5 cm(바퀴 바깥면 기준)로 맞춘다 (ADR-9 5번). 식기함에서는 두 자리 모두 벽을 보게 맞춘다. 그래서 접시는 LIMO 오른쪽, 컵·수저는 왼쪽에 온다 (ADR-9 12번, 11/16 팀장 확정). 결과로 남은 거리 오차(m)와 각도 오차(°)를 돌려준다.

```mermaid
sequenceDiagram
    participant BT as BT 작업 관리
    participant Nav as Nav2 /navigate_to_pose
    participant Al as 맞추기 서버 /ts/align_to_station
    participant Arm as 팔 서버 find · pick · place
    BT->>Nav: 목표 holder_a 좌표 (places.yaml), 제한 120 s
    Nav-->>BT: 도착 성공 (끝 상태)
    BT->>Al: station = holder_a, 제한 30 s
    Al-->>BT: success, 거리 오차 m, 각도 오차 도
    BT->>Arm: /ts/find_object 컵, candidate_index 0, 제한 30 s
    Arm-->>BT: found, item_absent, candidates_total, 물건 위치
    BT->>Arm: /ts/pick_object 컵, 제한 45 s
    Note over BT,Arm: 시간 초과 예시: 45 s가 지나도 결과가 없으면
    BT->>Arm: cancel
    Note over BT: 멈추는 중. 다른 명령은 보내지 않고 기다린다
    Arm-->>BT: 끝 상태 취소됨 (실제로 멈춘 뒤)
    Note over BT,Arm: 5 s 안에 끝 상태가 안 오면 중단과 잠금, 사람 호출
    BT->>Arm: /ts/carry_arm 쥔 채 이동 자세 (끝 상태를 받은 뒤에만)
```

- **정지 보장 규칙 (09a140c):** 움직이는 명령(이동·맞추기·찾기·집기·놓기·팔 접기·쥔 채 이동 자세)은 **한 번에 하나만** 보낸다. 다음 명령은 서버가 앞 goal의 **끝 상태**(성공·실패·취소됨)를 돌려준 뒤에만 보낸다. cancel을 보냈다는 것만으로는 다음으로 넘어가지 않는다.
  - 시간 초과면 cancel을 보내고, 그 노드는 "멈추는 중"으로 RUNNING을 계속 돌려준다. 끝 상태가 오면 그때 실패로 넘어간다. 그래서 뒤따르는 팔 정리는 앞 동작이 멈춘 뒤에 시작한다.
  - 이미 포기한 goal의 응답(받아들임)이 늦게 오면 바로 취소한다. 늦은 응답이 노드를 다시 "실행 중"으로 되돌리지 못한다.
  - cancel 뒤 `stop_confirm_timeout_s`(5초) 안에 끝 상태가 안 오면 중단하고 잠근다. 5초는 가짜 서버 기준이고, 진짜 서버가 멈추는 데 몇 초 걸리는지는 **확인 필요**다.
  - **진짜 서버가 지킬 것:** cancel이 오면 그 자리에서 멈추고 자세와 그리퍼를 유지한다(그리퍼를 열지 않는다). 그리고 **실제로 멈춘 뒤에** goal을 끝 상태로 만든다.
- 시간 제한은 `config.yaml`의 `timeouts_s` 값이다: nav 120, align 30, find 30, pick 45, place 45, fold 20, carry 20, check 15초, 서버 대기 5초, 정지 확인 5초.
- 맞추기 서버가 아직 없어서 실물에 붙일 때는 `use_align: false`로 둔다 (BT README). 지금 `config.yaml`은 `true`인데, 가짜 서버가 맞추기도 흉내 내기 때문이다.

## 4. BT 구조

아래 그림은 두 XML 파일을 그대로 옮긴 것이다. 모양으로 노드 종류를 구분했다: 네모 = Sequence(자식을 차례로, 하나라도 실패하면 실패), 육각형 = Fallback(앞 자식이 실패하면 다음 자식), 평행사변형 = 데코레이터(자식 하나의 결과를 바꿈), 사다리꼴 = ForEachTask(자식 둘을 가진 반복 노드), 알약 = 조건 검사, 둥근 네모 = 행동.

```mermaid
flowchart TD
    subgraph T1["table_setting.xml - 주문 하나 전체"]
        R["Sequence 차례로"]
        R --> ORD(["OrderReceived 주문 대기"])
        R --> FS1[/"ForceSuccess 결과 무시"/]
        FS1 --> FE1[\"ForEachTask 작업마다 반복"/]
        FE1 --> ST1("SubTree set_one_item")
        FE1 --> RP1("Replan 남은 일 다시 짜기")
        R --> CR("CheckAndRequeue 완료 확인")
        R --> RP2("Replan 다시 정렬")
        R --> FS2[/"ForceSuccess 결과 무시"/]
        FS2 --> FE2[\"ForEachTask 빠진 것 다시"/]
        FE2 --> ST2("SubTree set_one_item")
        FE2 --> RP3("Replan 남은 일 다시 짜기")
        R --> FS3[/"ForceSuccess 결과 무시"/]
        FS3 --> SQH["Sequence 팔 정리 뒤 홈"]
        SQH --> SA0("SafeArm 팔 정리")
        SQH --> GH("GoTo target=home")
        R --> RD("ReportDone 결과 보고")
    end
    subgraph T2["set_one_item.xml - 작업 하나"]
        S["Sequence 차례로"]
        S --> PA("PlanAttempt 이번 시도 방법")
        S --> B(["BatteryOk 배터리"])
        S --> F1{{"Fallback"}}
        F1 --> HO(["Holding 이미 들고 있나"])
        F1 --> S2["Sequence 가서 집기"]
        S2 --> SAP("SafeArm when=pre_fold")
        S2 --> GB("GoTo target=holder_back")
        S2 --> G1("GoTo target=holder")
        S2 --> A1("Align target=holder")
        S2 --> F2{{"Fallback"}}
        F2 --> S3["Sequence"]
        S3 --> FO("FindObject 찾기")
        S3 --> PO("PickObject 집기")
        F2 --> S4["Sequence 실패 정리"]
        S4 --> SA1("SafeArm 팔 정리")
        S4 --> AF1("AlwaysFailure 실패 알림")
        S --> G2("GoTo target=seat")
        S --> A2("Align target=seat")
        S --> F3{{"Fallback"}}
        F3 --> PL("PlaceObject 놓기")
        F3 --> S5["Sequence 실패 정리"]
        S5 --> SA2("SafeArm 팔 정리")
        S5 --> AF2("AlwaysFailure 실패 알림")
    end
    ST1 -.-> S
    ST2 -.-> S
```

| 노드 | 하는 일 | 성공/실패 조건 | 실패하면 무슨 일이 |
|---|---|---|---|
| OrderReceived | `/ts/order`("1 2")를 기다려 작업 목록을 만든다. `/ts/human_ok`가 오면 잠금을 푼다 | places.yaml에 있는 테이블·자리 수면 성공 | 없는 주문, 잠금 중 주문은 거절하고 계속 기다린다 |
| ForEachTask | 제어 노드(자식 둘). 목록에서 작업을 꺼내 set_one_item을 돌리고, **결과가 나올 때마다** 둘째 자식 Replan을 부른다 | 목록이 비면 성공 | 작업마다 최대 3번(`max_attempts`) 시도, 완료 확인으로 다시 넣은 작업은 `recheck_attempts`(1)번. 중단(abort) 표시가 있으면 남은 작업을 멈춘다 |
| PlanAttempt | 직전 실패 단계를 보고 이번 시도의 방법을 고른다 (normal / reapproach / alt_approach / next_candidate / replace_only / probe, 아래 표) | 항상 성공 | - |
| Replan | 작업 결과로 다음 할 일(다시 / 넘김 / 미룸 / 포기 / 중단)을 정하고 남은 순서를 다시 정렬, 시간·배터리 규칙을 본다. 완료 확인 뒤에도 한 번 | 항상 성공 | 중단은 바꾸지 않는다 |
| BatteryOk | 전압이 10.0 V 이상인지 본다 | 토픽 미정이면 항상 통과 (토픽 확인 필요) | 중단 표시 → 남은 작업 멈추고 홈으로 |
| Holding | 이 물건을 이미 들고 있나 | 들고 있으면 성공 → 집기 건너뜀 (replace_only) | 들고 있지 않으면 식기함으로 간다 |
| GoTo | Nav2에 목표점을 보낸다. holder = 이 물건의 서는 자리(`holder_a`/`holder_b`), holder_back = reapproach·alt_approach일 때만 경유점(`approach_alt`, 없으면 0.3 m 뒤)으로, 그 밖에는 움직이지 않고 통과. seat / home | Nav2가 성공을 돌려주면 성공 | 작업 실패. home은 쥐었거나 모를 때, 팔 상태 모름·잠금일 때 출발하지 않는다 |
| Align | `AlignToStation` 호출, station = `holder_a`/`holder_b` 또는 `table1_seat2`. 남은 오차를 로그에 남긴다 | `success`=true | 작업 실패. `use_align: false`면 건너뛴다 |
| FindObject | 목표 식기를 찾는다. 몇 번째 후보인지(`candidate_index`)를 보낸다 | `found`=true | 팔 정리 뒤 작업 실패. `item_absent`=true(물건 없음)가 2번이면 그 물건을 "비었음"으로 보고 사람에게 채워 달라고 한 번 말한다 |
| PickObject | 집어서 이동 자세로 (모델은 들기까지, 이동 자세는 서버 안 정해진 동작. 이동 자세에서 쥠 확인 뒤 성공, ADR-9 14번) | `success`이고 `holding_object`=true | 빈손이면 팔 접기 후 다른 방법으로 재시도. 쥔 채 실패나 결과 모름이면 중단 |
| PlaceObject | 자리에 놓고 팔을 이동 자세로 | `success`이고 `holding_object`=false | 쥔 채면 놓기만 다시. 놓은 뒤 실패면 바로 다시 하지 않고 완료 확인에 맡긴다 |
| SafeArm | 빈손이면 `/ts/fold_arm`, 쥐었거나 모르면 `/ts/carry_arm`. `when="pre_fold"`는 reapproach 앞에서 팔이 접힌 것이 확인 안 됐을 때만 접는다 | 서버가 성공을 돌려주면 성공 | **서버 없음·실패 응답·시간 초과 = 중단 + 잠금.** 다시 시도·다음 작업·홈 주행 없이 사람 호출 |
| CheckAndRequeue | 자리마다 `/ts/check_setting`으로 빠진 물건을 다시 목록에 넣는다 (`recheck_rounds` 1번). 다시 넣은 작업은 시도 기록을 이어서 `recheck_attempts`(1)번, 안 쓴 방법부터 | 서버가 없으면 건너뛴다 | 포기한 빈 물건·막힌 자리·뺀 작업은 다시 넣지 않는다. 중단이나 뺀 작업이 있으면 확인 자체를 안 한다 |
| ReportDone | 도움 요청 문장, 점수, 결과 기록 | 항상 성공 → 다음 주문 대기 | - |

**실패 → 다음 방법 (`replan.strategies`, 시도 사다리):** 이 작업에서 이미 쓴 방법은 건너뛰고, 다 썼으면 normal이다. 작업당 최대 3번이라 반드시 끝난다.

| 직전 실패 | 다음 방법 (차례로) | 하는 것 |
|---|---|---|
| 없음 (첫 시도) | normal | 보통대로 |
| 찾기·집기 (빈손) | reapproach → next_candidate | 팔 접기 확인 → 경유점으로 물러났다가 다시 들어와 맞추기 / 실패한 후보를 적고 다음 후보 |
| 식기함 맞추기 | reapproach → alt_approach | 물러났다가 다시 맞추기 / 경유점으로 다른 길 |
| 식기함 앞 이동 | alt_approach → reapproach | 경유점을 거쳐 들어오기 |
| 쥔 채 실패 (놓기 전, 자리 이동·맞추기) | replace_only | 집기를 건너뛰고 자리에서 맞추기·놓기만 다시 |
| 미뤄 둔 빈 물건 차례 | probe | 한 번만 찾아보고, 없으면 그 물건 작업을 모두 포기 |
| 빈손으로 자리 이동·맞추기 실패 | normal (사다리 없음) | 같은 방법으로 다시. 2번이면 R-seat가 그 자리를 막힘으로 본다 |

```mermaid
flowchart LR
    F0{"직전 실패 단계"}
    F0 -- "없음" --> N["normal"]
    F0 -- "찾기 · 집기" --> RA1["reapproach"] --> NC["next_candidate"]
    F0 -- "식기함 맞추기" --> RA2["reapproach"] --> AA2["alt_approach"]
    F0 -- "식기함 앞 이동" --> AA1["alt_approach"] --> RA3["reapproach"]
    F0 -- "쥔 채" --> RO["replace_only"]
    F0 -- "미룬 빈 물건" --> PR["probe, 한 번만"]
    F0 -- "쥔 채 집기 실패, 결과 모름" --> AB["중단, 리플랜 안 함"]
    F0 -- "정지 확인 실패, 팔 정리 실패" --> LT["중단과 잠금"]
```

주문이 끝나면 `ReportDone`이 세 가지를 남긴다. 먼저 못 끝낸 것마다 **도움 요청 문장**을 `/ts/say`(스피커용 토픽, 스피커 노드는 아직 없음)로 낸다. 같은 이유는 한 문장으로 묶는다. 예: "식기함에 숟가락이 없어 1번 테이블 1번 자리, 1번 테이블 2번 자리에 숟가락을 놓지 못했습니다. 숟가락을 직접 놓아 주세요." 막힌 자리, 시간 때문에 뺀 작업, 잠금(팔 상태·정지 확인)도 각각 무엇을 해 달라는 문장이 있다. 그다음 **점수**(집기 +50, 놓기 +100, 전부 성공 +250, 도움 −100, 놓다가 실패 −40, 임시값)와 **리플랜 횟수**를 `MISSION_DONE` 줄에 쓴다. 끝으로 **결과 한 줄**을 `~/.ros/ts_runs/runs.jsonl`에 남긴다. 성공 여부, 시간, 자리당 시간, 단계별 실패 횟수에 더해 `replans`(시각 포함 결정 목록), 작업별 `strategies`, `dropped`, `supply`(물건별 식기함 상태), `seat_state`(자리별 막힘), `abort_kind`·`arm_state`·`latch`가 들어간다.

## 5. 리플랜이란 (여기서의 뜻)

**결론: 여기서 리플랜은 "작업 수준"이다. 무엇을, 어떤 순서로, 어떤 방법으로 할지를 BT가 다시 정한다. 주행 중 길을 다시 찾는 것(경로 재계획)은 Nav2 안에서 따로 일어나며 우리 BT는 건드리지 않는다.**

- **Nav2 안의 경로 재계획:** Nav2의 주행도 자체 BT로 돈다. 기본 BT(`navigate_to_pose_w_replanning_and_recovery.xml`)는 주행 중 전역 경로를 주기적으로 다시 계산하고, 막히면 복구 동작(지도 장애물 지우기, 제자리 돌기, 기다리기, 뒤로 가기)을 한다 ([Nav2 문서](https://docs.nav2.org/behavior_trees/overview/detailed_behavior_tree_walkthrough.html)). Humble 소스의 기본 XML은 "1 Hz"로 다시 계산한다고 적혀 있다 ([소스](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml)). 다만 LIMO에 설치된 Nav2 버전과 설정 값은 **확인 필요**다.
- **우리 BT의 두 층:**
  - `PlanAttempt` = **이번 시도를 어떻게** 할지 (4절 사다리).
  - `Replan` = **남은 일을 어떤 순서로** 할지 (아래 규칙).
- **안전 규칙은 리플랜보다 위다.** 쥐었거나 쥐었는지 모를 때, 팔 상태를 모를 때, 잠금일 때는 리플랜이 바꾸지 않는다. 미루기·순서 바꾸기는 빈손일 때만 하고, 쥔 채로는 같은 물건이 필요한 자리로만 넘긴다.

| 규칙 | 언제 | 하는 것 |
|---|---|---|
| R-empty | 찾기가 "식기함에 없음"(`item_absent`)을 2번(`empty_after`) 보고 | 그 물건 작업을 모두 맨 뒤로 미루고 사람에게 한 번 채워 달라고 말한다. 미룬 작업 차례에 한 번만 찾아보고(probe), 여전히 없으면 그 물건 작업을 모두 포기 |
| R-seat | 자리 이동·맞추기가 2번(`seat_block_after`) 실패 | 그 자리를 막힘으로 보고 뒤로 미룸. 든 물건은 같은 물건이 필요한 다른 자리에 먼저. 마지막에 한 번 더 가 보고 안 되면 포기 |
| R-order | 항상 | `item_first`(기본) 또는 `seat_first` |
| R-budget | `time_budget_s`를 넘을 것 같거나 배터리가 `battery_drop_v` 아래 | 우선순위 낮은 물건부터 남은 작업을 뺌 (`dropped`, 실패와 따로). 지금 둘 다 `null`(꺼짐) |
| R-requeue | 완료 확인에서 빠졌다고 나옴 | 시도 기록을 이어서 다시 넣음 (`recheck_attempts` 1번, 안 쓴 방법부터) |

**켬/끔 비교 (`test_replan.sh` 2번, 가짜 서버):** 가짜 서버에 "holder_a에 보통으로 도착하면 자세가 안 맞아 집기가 빈손 실패" 고장(`MOCK_BAD_POSE=holder_a:1`)을 넣고 접시·컵 × 2자리(4개)를 시켰다.
- 리플랜 켬: 1번 자리 접시가 2번째 시도에 reapproach(경유점 들렀다 다시 들어오기)로 성공, 4/4.
- 리플랜 끔(`TS_REPLAN=0`): 같은 방법(normal) 3번 뒤 포기. 11/16 서는 자리 변경 뒤 실행 보고로는 2/4다. 접시 2개는 실패하고, 컵 2개는 `holder_b`에서 집어 성공한다 (시험 판정 코드는 "4개 미만"만 확인한다).
- **주의:** 이 차이는 가짜 서버의 가정에서 나온다. 가짜 서버는 "같은 자리에 그대로 다시 오면 계속 나쁘고, 경유점을 들르면 좋아진다"고 정해 두었다. 실물에서 다시 들어오기가 정말 결과를 바꾸는지는 모른다.

**실물에서만 확인할 수 있는 것 (전부 확인 필요):**
- 물러났다가 다시 들어오면(reapproach) 정말 정차 자세가 좋아지는지.
- 인식 서버가 "물건 없음"(`item_absent`)과 "검출기 오류"를 구분할 수 있는지, 후보 순서("남은 것 중 맨 왼쪽부터")를 지키는지.
- 식기함 앞에 물러날 공간이 있는지 (`approach_alt`, `backoff_m` 0.3 m).
- 진짜 서버가 **실제로 멈춘 뒤에만** 끝 상태를 보내는지.
- 정지 확인 5초(`stop_confirm_timeout_s`)가 맞는 값인지.

## 6. 검토 중: 마지막 위치 맞추기에 ArUco 마커 쓰기 (11/16 팀장 제안)

**11/16 실물 준비 (진행 중):** 마커는 LIMO 본체 카메라(Dabai DC1, 정면이 왼쪽 벽)로 읽고 **벽에 붙인다** (손목 카메라 시범 영상에 마커가 안 찍히게). `DICT_4X4_50`, ID 0 = 접시 자리(두 번째 접시는 같은 마커를 보고 벽까지 거리만 다르게), ID 2 = 컵·수저 자리, ID 1·3~5 = 예비. 인쇄본의 검은 네모 한 변은 **실측 78 mm** (80 mm로 만들었지만 인쇄에서 줄어듦) → 거리 계산에는 `marker_size_m: 0.078` 을 쓴다. 붙이는 곳 그림: 팀 Discord #공지 11/16 14:27.

> **결정 아님.** 지금 결정은 ADR-9의 "바닥 노란 테이프"다. 아래는 비교해 보자는 제안이고, 채택하려면 팀장이 ADR을 고쳐야 한다.

**아이디어:** 서는 자리마다 ArUco 마커(카메라가 알아보고 거리·각도를 잴 수 있게 만든, 인쇄한 흑백 네모 코드)를 하나 둔다. Nav2로 도착하면 LIMO 카메라가 마커를 읽고, 마커 기준으로 정해 둔 자세까지 마지막 몇 cm를 움직인다.

**테이프만 쓰는 것보다 나을 수 있는 이유:** 마커는 사진 한 장에서 상대 위치 전부(앞뒤 거리, 옆으로 어긋남, 방향)를 OpenCV 표준 함수로 얻는다. 반면 테이프 따라가기는 선을 찾고 거리를 계산하는 영상 처리를 우리가 직접 짜야 한다. 그리고 Nav2에는 도킹 서버(docking server, 충전기 같은 정해진 자리에 정확히 붙여 세우는 기능)가 있는데, 붙일 자리의 위치를 AprilTag·ArUco 같은 외부 검출기에서 받을 수 있다 ([설정 문서](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/configuring_docking_server/), [튜토리얼](https://docs.nav2.org/tutorials/docs/using_docking.html)). 단 이 문서는 Jazzy 기준이고 LIMO는 Humble이라, Humble에서 쓸 수 있는지는 **확인 필요**다.

**정밀도 근거 (외부, 원문 대조 필요):** 단안 카메라 ArUco 도킹 연구 하나는 최종 위치 오차 약 2 cm, 방향 오차 약 3°를 보고했고, 거리가 멀어지거나 비스듬히 볼수록 정확도가 떨어진다고 적었다 ([PMC12196723](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC12196723/)). 반면 모방학습 정책은 베이스가 약 3.1 cm 어긋나면 성공률이 절반으로 떨어졌다는 보고가 있다 ([arXiv 2505.23692](https://arxiv.org/html/2505.23692v2)). 그래서 2 cm는 경계선이고, **우리 로봇에서 직접 재야** 한다.

**기존 결정과의 관계:**
- ADR-2의 "마커 없이 먼저"는 식탁을 **찾고 번호 매기는** 방법에 대한 것이다. 반면 ADR-9는 이미 서는 자리를 바닥 표시(테이프)로 돕는 것을 허용했다. 그래서 서는 자리의 마커는 같은 종류의 보조물로 볼 수 있다.
- 단 식기에는 마커를 붙이지 않는다 (ADR-6). 마커는 바닥·벽·식기함 가장자리 같은 고정물에만 둔다.

**열린 질문 (전부 확인 필요):**

| 질문 | 후보 |
|---|---|
| LIMO가 식기함과 **나란히** 서면 식기함은 옆에 있어 앞 카메라가 보지 못한다. 어느 카메라로 어디 붙인 마커를 보나 | 서는 줄 끝의 작은 받침에 세워 LIMO 앞을 보게 / 앞쪽 벽 / 바닥 / 손목 카메라로 식기함 가장자리 마커를 옆으로 보기 |
| 마커 크기와 보는 거리 | 측정 필요 |
| 카메라 보정(렌즈 왜곡·초점 거리 값 구하기) | 본체 카메라(로봇 안 `orbbec_camera` 패키지) 기본값을 쓸 수 있는지 |
| 테이프를 남길지 | 사람이 식탁·식기함·LIMO를 놓는 기준으로는 계속 쓸 수 있다 |
| Humble에서 Nav2 도킹 서버를 쓸 수 있나 | 안 되면 OpenCV aruco + `cmd_vel`(속도 명령)로 작은 `AlignToStation` 서버를 직접 만든다 |
| 모방학습 데이터에 미치는 영향 | 손목 카메라에 보이는 마커는 장면의 일부가 된다. 그래서 시범을 찍을 때부터 같은 자리에 있어야 한다 (ADR-9 5번이 테이프에 대해 같은 말을 한다) |

**비교:**

| | 테이프만 | ArUco 마커 | 둘 다 |
|---|---|---|---|
| 구현 난이도 | 선 검출·거리 계산을 직접 짠다 | OpenCV 표준 함수 + 보정 | 마커로 맞추고 테이프는 사람용 |
| 얻는 정보 | 방향, 정지선까지 거리 (옆 어긋남은 테이프 모양에 따라) | 앞뒤·옆·방향 전부 | 마커와 같음 |
| 위험 | 앞 카메라가 바로 앞 바닥을 보는지, 바닥 색에서 노란색이 구분되는지 (ADR-9 확인 필요) | 나란히 설 때 카메라 방향, 거리·각도에 따른 정확도 저하, 시범 재촬영 | 준비물이 늘고 시범 장면에 둘 다 있어야 함 |

**최소 실험 제안:** 같은 서는 자리에서 테이프 방식과 마커 방식으로 각각 10번 세운다. 매번 자로 앞뒤(cm), 옆(cm), 방향(°)을 재서 비교한다. 판단 기준은 정책이 믿을 수 있는 범위 ±2~3 cm (BT README)이고, 방향 기준(몇 도까지)은 확인 필요다.

**BT에서 바뀌는 것:** 트리는 그대로다. BT의 `Align` 노드는 `AlignToStation`에 서는 자리 이름(`station`)만 보낸다. 식기함 앞은 `holder_a`(접시 자리)·`holder_b`(컵·수저 자리), 식탁은 `table1_seat2` 형식이다. 그래서 마커를 쓰면 이 이름마다(식기함 2곳 + 자리마다) 마커 하나씩이 필요하다. BT는 `success`·`distance_error_m`·`angle_error_deg`를 받아 로그에 남긴다. 이 메시지 정의에는 테이프에 대한 필드가 없어서 서버 구현만 바꾸면 된다 (`.action` 파일 주석의 "노란 테이프" 설명은 고쳐야 한다). 다만 마커로 얻는 **옆 어긋남**까지 기록하려면 결과 필드를 하나 더해야 한다 (선택).

## 7. 어디에 무엇이 있나

| 무엇 | 위치 | 브랜치 / PR |
|---|---|---|
| BT 전체 트리 | [`table_setting.xml`](https://github.com/innomvation/robot-programming-team-project/blob/feature/bt-table-setting/table_setting_ws/src/ts_task_manager/scenarios/table_setting/table_setting.xml) | `feature/bt-table-setting` / PR #45 |
| BT 작업 하나 | [`set_one_item.xml`](https://github.com/innomvation/robot-programming-team-project/blob/feature/bt-table-setting/table_setting_ws/src/ts_task_manager/scenarios/table_setting/set_one_item.xml) | PR #45 |
| BT 노드 코드 (정지 보장, 리플랜) | [`bt_nodes.py`](https://github.com/innomvation/robot-programming-team-project/blob/feature/bt-table-setting/table_setting_ws/src/ts_task_manager/scenarios/table_setting/bt_nodes.py) | PR #45 |
| 설정: 시간 제한·물건 목록, `stop_confirm_timeout_s`, `item_spot`, `replan` (order, strategies, backoff_m, empty_after, seat_block_after, recheck_attempts, time_budget_s, home_reserve_s, battery_drop_v, rules) | [`config.yaml`](https://github.com/innomvation/robot-programming-team-project/blob/feature/bt-table-setting/table_setting_ws/src/ts_task_manager/scenarios/table_setting/config.yaml) | PR #45 |
| 지도 위 위치 (가짜 값), `holder_spots` (holder_a·holder_b, approach·approach_alt) | [`places.yaml`](https://github.com/innomvation/robot-programming-team-project/blob/feature/bt-table-setting/table_setting_ws/src/ts_task_manager/config/places.yaml) | PR #45 |
| 서버 약속 (액션·서비스), FindObject `candidate_index`·`item_absent`·`candidates_total` | [`ts_interfaces/`](https://github.com/innomvation/robot-programming-team-project/tree/feature/bt-table-setting/table_setting_ws/src/ts_interfaces) | PR #45 |
| 정지 보장 시험 (9개) | [`scripts/test_safety.sh`](https://github.com/innomvation/robot-programming-team-project/blob/feature/bt-table-setting/table_setting_ws/src/ts_task_manager/scripts/test_safety.sh) | PR #45 |
| 리플랜 시험 (10개, 켬/끔 비교 포함) | [`scripts/test_replan.sh`](https://github.com/innomvation/robot-programming-team-project/blob/feature/bt-table-setting/table_setting_ws/src/ts_task_manager/scripts/test_replan.sh) | PR #45 |
| 가짜 서버 (고장 흉내 설정 포함) | [`scripts/mock_servers.py`](https://github.com/innomvation/robot-programming-team-project/blob/feature/bt-table-setting/table_setting_ws/src/ts_task_manager/scripts/mock_servers.py) | PR #45 |
| BT 설명·실행법 | [`ts_task_manager/README.md`](https://github.com/innomvation/robot-programming-team-project/blob/feature/bt-table-setting/table_setting_ws/src/ts_task_manager/README.md) | PR #45 |
| 이동 패키지 (빈 폴더) | [`ts_navigation/README.md`](https://github.com/innomvation/robot-programming-team-project/blob/docs/readable-github/table_setting_ws/src/ts_navigation/README.md) | `docs/readable-github` / PR #52 |
| 결정 기록 | [`docs/adr/README.md`](../adr/README.md) (ADR-2·6·7·9) | `docs/lead-scenario-schedule` / PR #40 |
| 이 문서 | `docs/design/movement-and-bt.md` | PR #40 |
| 최종 시나리오 (Notion) | https://app.notion.com/p/4153cba65ac08066b5bfedfd6ba7d0cf | - |

**가짜 서버로 흐름 시험하기** (BT 브랜치에서, `~/py_bt_ros` 필요):

```bash
cd table_setting_ws && colcon build --packages-select ts_interfaces
src/ts_task_manager/scripts/test_mock.sh 1 2      # 1번 테이블 2자리, 약 15초
MOCK_FAIL=nav:0.1,find:0.3,pick:0.3,place:0.15 MOCK_SEED=3 TS_ITEMS=plate,cup,spoon src/ts_task_manager/scripts/test_mock.sh 1 2   # 실패 섞기
src/ts_task_manager/scripts/test_safety.sh        # 정지 보장 9개, 약 6분
src/ts_task_manager/scripts/test_replan.sh        # 리플랜 10개 + 마지막에 정지 보장도, 약 16분
```
