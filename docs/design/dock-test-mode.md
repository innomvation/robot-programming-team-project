# 도킹 시험 모드 설계 (11/28, 설계만)

## 결론
- 주문 글 하나로 **고른 면 하나에만 도킹하고 그 자리에 선다.**
  - 예: `도킹 식기함2`, `도킹 식탁1-2`
  - 집기·놓기·식탁 이동·홈 복귀는 하지 않는다.
- 도킹 동작은 지금 BT의 서브트리를 **그대로 다시 쓴다.**
  - 식기함 면은 `dock_holder`, 식탁 자리는 `dock_seat`
  - 둘 다 순서는 같다: 대기 자리 쪽으로 돌기 → 대기 자리까지 Nav2 → 주차 방향으로 돌기 → 나눠 확인 → DockRobot
  - 그래서 시험에서 성공하면 실제 주문에서도 같은 동작이 나온다.
- 일반 주문(`1 1`, `1 1 plate`, `home`)의 동작은 바꾸지 않는다.
- 목표: 식탁 2면(table1_seat1·2) + 식기함 4면(holder_s1~s4), **모두 6곳에서 실물 도킹 성공.**

바탕 판은 지금 LIMO와 같아야 한다. **11/28 20:37 에 도킹 간격을 3 → 8 cm 로 넓혔다** (리드: 왼쪽 바퀴가 가구 다리에 닿음. 실물 확인 전).
- BT: bt_nodes md5 ab72171d = `deploy/bt-1128-dock-iter` 2b8fd60 (0193e39 + `dock.gap_m` 0.08)
- 도킹 감지: ts_dock_detector md5 b3ad5372 = `rpt-demo` `deploy/nav2-1128` a406a67 (d36fde1 + `gap_m` 0.08)
- 간격 값은 두 곳 (BT `dock.gap_m`, 감지기 `gap_m`) 이 늘 같아야 한다. BT `reach.gap_m` (팔이 닿는지 판단) 은 아직 0.03 이다. 팔 시연 전에 따로 맞춘다.

### 11/28 실물에서 이 모드가 먼저 알아야 할 것
- `ts_nav_bridge` 는 `/ts/arm/status` 가 3 s 넘게 안 오면 Nav2 명령을 모두 막는다. `ARM_OFF=1` 이어도 같다.
- holder_s1: 인식 수정 뒤 성공 1 (20:30) · 실패 1 (20:33). 실패는 접근이 옆 0.3 cm/0.0° 로 맞은 뒤 DockRobot 30 s 시간 초과 (감지기 "지나쳐 따라감" 이 상한 10 cm = 목표를 지나친 것으로 추정).

## ① 면 고르기: 부르는 말과 명령
주문 토픽 `/ts/order`(std_msgs/String)에 글을 보낸다. 앱 글 입력, `order.py`, `ros2 topic pub` 모두 쓸 수 있다.

| 글 (어느 것이든) | 서는 곳 |
|---|---|
| `도킹 식기함1`, `dock holder_s1`, `도킹 1` | holder_s1 (① 처음 긴 옆면) |
| `도킹 식기함2`, `dock holder_s2`, `도킹 2` | holder_s2 (② 반대 긴 옆면) |
| `도킹 식기함3`, `dock holder_s3`, `도킹 3` | holder_s3 (③ 위 짧은 옆면, 40 cm) |
| `도킹 식기함4`, `dock holder_s4`, `도킹 4` | holder_s4 (④ 아래 짧은 옆면, 40 cm) |
| `도킹 식탁1-1`, `dock table1_seat1` | table1_seat1 |
| `도킹 식탁1-2`, `dock table1_seat2` | table1_seat2 |
| `도킹 점검 식기함3` | 움직이지 않고 ⑤의 점검만 한다 |
| `도킹 끝`, `dock leave` | 지금 주차한 면에서 빠지기만 한다 (③) |

- 해석은 홈 주문처럼 **글 전체**로 한다(`is_dock_test(text)`). 앞뒤 빈칸과 대소문자는 무시한다.
- 모르는 이름이면 움직이지 않고 "모르는 면: …, 쓸 수 있는 면: …"을 말한다.
- 주문이 하는 중이면 거절한다. 홈 주문과 같은 규칙이다(`MISSION['running']`이면 `rejected`).
- 앱 버튼 6개(면 이름)는 나중에 붙인다. 앱은 글만 보내면 된다.

## ② 거칠 단계와 도킹 뒤 멈춤
`OrderReceived`가 도킹 시험 글을 받으면 홈 주문처럼 `bb`를 새로 채운다.
- `dock_test = {'spot': 'holder_s2', 'kind': 'holder'}`
- `all_done = True`, 물건 목록과 작업은 비운다.
- 면 이름을 지금 코드가 쓰는 자리에 넣는다. 그래야 기존 노드(`station_of`)가 그대로 쓴다.
  - 식기함: `bb['plan'] = {'spot': 'holder_s2'}`
  - 식탁: `bb['task'] = {'seat': 'table1_seat2', 'item': None}`

트리 (`table_setting.xml`의 맨 위만 바꾼다):
```
Sequence 주문 하나
├─ OrderReceived
└─ Fallback (조용히)
   ├─ Sequence 도킹 시험                  ← 새로 넣음
   │  ├─ IsDockTest (조건)
   │  └─ ForceSuccess
   │     └─ ReactiveSequence 매 tick 안전 확인
   │        ├─ NoEStop
   │        ├─ Fallback 가구를 앎 [FurnitureKnown, FindFurniture]
   │        ├─ DockTestPrecheck          ← ⑤ (움직이기 전 점검)
   │        ├─ LeaveStation               ← ③ (판 옆이면 먼저 빠지기)
   │        └─ SubTree dock_holder | dock_seat (kind 로 고름)
   │     + DockTestReport (항상, ④)
   └─ (지금의 나머지 그대로: ForceSuccess 안전 확인 → 팔 정리·홈 → ReportDone)
```
- 도킹 시험 가지에는 **팔 정리, 빠지기 뒤 홈, 집기가 없다.** 도킹이 끝나면 그 자리에 선 채 끝난다.
- 서브트리 선택은 `SubTree` 두 개를 `Fallback[Sequence[IsKind holder, dock_holder], dock_seat]`로 고른다. XML만 바꾸면 된다.
- **자동 정지를 새로 넣지 않는다**(리드 지시). 멈춤은 리드가 앱 정지(`/ts/demo/stop`)로 한다. b25b91d의 정지 처리는 이 가지에도 그대로 걸린다(`NoEStop`).
- 재시도는 Dock 안의 도킹 서버 `max_retries`만 쓴다. 시험이라 BT 쪽 재시도는 넣지 않는다. 실패한 면은 결과(④)를 보고 사람이 다시 보낸다.
- 팔은 `ARM_OFF=1`로 켠다. 이 가지는 팔을 부르지 않는다.

## ③ 다음 면 시험 전에 빠져나오기
- 다음 `도킹 …` 글이 오면 **맨 먼저 LeaveStation**을 한다.
  - 지금 판의 LeaveStation은 `bb['line']`/`bb['parked']`가 있을 때 그 옆면을 따라 **앞으로 곧게** 빠진다.
  - 거리 = 가구 끝까지 + 몸 반 길이 + 여유다.
- 그래서 DockTestReport는 **`bb`를 지우지 않고 `parked`·`line`을 다음 주문으로 넘긴다.** 홈 주문의 `bb.clear()`와 다르다: 도킹 시험 글이면 `parked`·`line`만 남기고 나머지를 비운다.
- `도킹 끝`은 LeaveStation만 하고 멈춘다. 같은 면을 다시 시험하기 전에 쓴다.
- 알려진 문제(이번 범위 밖, 나중에 한 번에 고침): 빠진 직후 Turn이 "Collision Ahead"로 바로 실패하면 BT가 기다리지 않고 재시도한다(20:14). 빠진 뒤 Turn 실패 + GoTo 102도 있다(20:30). 시험 모드에서는 이게 나면 결과에 `stage=turn/goto, code=…`로 남기고 끝낸다.

## ④ 기록과 성공 판정
**먼저 지킬 것**: 몸·바퀴가 가구 (다리 포함) 에 **닿으면 다른 값과 관계없이 실패**다. 닿음은 로그로 알 수 없어 리드가 눈으로 판정한다.
**기록**: 시도마다 한 줄을 `~/ts_demo/logs/dock_test.jsonl`에 쓰고, BT 로그에도 한 줄 요약을 남긴다.

| 칸 | 뜻 |
|---|---|
| `t`, `spot`, `kind` | 시각, 면 |
| `start` | 출발 자세 (map x, y, yaw), 위치 추정 source/lost |
| `precheck` | ⑤ 결과 (통과/좁음 + 숫자) |
| `leave` | 빠진 거리, 멈춘 까닭 |
| `stage` | 대기 자리 도착 거리 (지도 자세), 걸린 시간, Nav2 결과 코드 |
| `iter` | 나눠 확인 토막마다 [앞 거리, 옆 cm, 방향 °, 출처(라이다/지도), 보정함?] |
| `detector` | 마지막 감지: 옆면 점 수, 바깥선 점 수, 옆, 방향, 발행 Hz |
| `dock` | 도킹 서버 결과와 오류 코드, 재시도 횟수, 걸린 시간 |
| `final` | 끝 자세 vs 주차 자리: 앞뒤 cm, 옆 cm, 방향 ° (지도 기준) / 라이다로 잰 판까지 틈 cm, 판과 방향 ° |
| `cm_stops` | 도킹 중 collision_monitor 개입 수 ("Robot to approach") |
| `ok`, `why` | 판정 |

**성공 판정** (모두 만족):
1. 도킹 서버가 SUCCEEDED를 낸다.
2. 판까지 틈이 목표 8 cm 에서 -2 ~ +3 cm (6~11 cm) 다. **가까이서는 라이다 옆면 점이 0~10 개로 줄어 틈을 못 잴 수 있다** (11/28). 못 재면 `gap=null` 로 남기고 리드가 눈이나 자로 본다. 예전에 붙든 값을 잰 값처럼 쓰지 않는다. (범위는 처음 값이며 리드 확인 필요)
3. 판과의 방향 차이가 3° 이하다.
4. 앞뒤 차이가 ±5 cm 이하다(팔이 닿는 범위).
5. 리드가 눈으로 "나란하고, 닿지 않았다"고 확인한다(로그로는 못 잼, 결과 줄에 `lead_ok`를 나중에 붙일 수 있게 둔다).

**목표 표**: 먼저 **6곳을 1번씩** 확인하고, 그다음 면마다 3번까지 늘린다 (11/30 중간평가 전에 모든 면의 상태를 알기 위해). 면마다 3번 중 3번이면 "성공"이다. `dock_test.jsonl`에서 면별 성공 수를 뽑는 짧은 스크립트(`scripts/dock_test_summary.py`)를 같이 둔다.

## ⑤ 접근 공간 미리 알려 주기, 짧은 면 위험
`DockTestPrecheck`는 **움직이기 전에** 그 면의 공간을 보고 "통과" 또는 "좁음: 까닭 + 숫자"를 말한다. `도킹 점검 X`는 이것만 하고 멈춘다.
- 필요한 공간 (지금 설정)
  - 대기 자리: 주차 자리 뒤 `stage_m` 1.0 m
  - 대기 자리에서 제자리 회전 원: 반지름 0.195 m + 여유 0.05 m
  - 대기 자리 → 판 끝 앞까지 직진 통로: 폭 0.22 m + 양옆 여유 0.05 m
- 공간 검사 앞에 **움직일 수 있는 상태인지** 먼저 본다. 하나라도 아니면 까닭을 말하고 **움직이지 않는다** (다시 보내도 같다).
  - `/ts/arm/status` 가 최근 3 s 안에 옴 (안 오면 바퀴가 막힘)
  - 위치 추정이 `lost` 아님
  - 감지기 `gap_m` 과 BT `dock.gap_m` 이 같음
- **빠지기 통로**도 본다: 판 옆에 서 있으면 앞으로 빠질 거리 (11/28 에 0.58~1.02 m) 가 비었는지. 20:22 에 "앞으로 빠지기 막힘 0.00 m" 가 반복됐다.
- 첫 Turn 이 거절되는 까닭 (Spin "Collision Ahead") 은 local costmap 으로 판단하므로, 지금 자리의 **local costmap 에서 회전 원이 겹치는지**도 본다.
- 검사하는 것
  1. 그 공간이 **다른 등록 가구**(map.yaml의 식기함·식탁)와 겹치는지 본다.
  2. 지금 **라이다 스캔**(`/ts/nav2/scan`)의 점이 그 공간 안에 몇 개 있는지 본다. 벽·의자·사람이 여기서 잡힌다. 보이지 않는 곳은 "모름"으로 따로 센다.
  3. Nav2 전역 costmap에서 대기 자리 칸의 비용을 본다(치명 ≥ 99면 좁음). 11/27 1.4 m 대기 자리는 장애물에서 10~15 cm라 막혔다.
- **짧은 면(holder_s3·s4, 40 cm)의 위험**
  - 옆면 선이 짧아 감지 점이 적다(긴 면 60 cm의 약 2/3). 그래서 3b08b5fd의 "±4° 안 5장" 조건을 늦게 채우거나 못 채울 수 있다.
  - 각도 오차가 커진다. 같은 점 오차에서 선이 짧으면 방향이 더 흔들린다.
  - 판 끝까지 거리가 짧아 나눠 확인 토막 수가 줄어든다.
  - 그래서 점검 때 짧은 면이면 "짧은 면: 감지 점 기대 수 N"을 미리 말한다. 시험 결과의 `detector.side_points`로 실제 점 수를 본다.
  - 짧은 면 전용 조건(예: 점 수 하한 낮추기, 장 수 늘리기)은 **결과를 본 뒤 하나씩** 정한다. 미리 바꾸지 않는다.
- 공간 점검은 **알려 주기만** 한다. 좁음이어도 리드가 다시 보내면 간다(`도킹 식기함3` 두 번째는 그대로 진행).

## ⑥ 바꿀 파일과 시험 방법
**바꿀 파일** (rpt-bt-ppa만. Nav2·감지기·앱은 안 바꾼다)
- `scenarios/table_setting/bt_nodes.py`
  - `DOCK_TEST_WORDS`·`is_dock_test()` 해석
  - OrderReceived에 도킹 시험 갈래 추가
  - 새 노드 `IsDockTest`, `IsKind`, `DockTestPrecheck`, `DockTestReport`
- `scenarios/table_setting/table_setting.xml`: 맨 위 Fallback 한 칸
- `scenarios/table_setting/dock_test.xml`: 새 서브트리
- `scripts/order.py`: `--dock holder_s2` 줄임말
- `scripts/dock_test_summary.py`: 새로 추가
- `scripts/test_dock_test.py` + `test_dock_test.sh`: 새로 추가

**시험 (오프라인, mock)**
1. 6곳 각각: 글 해석 → 서는 곳 이름이 맞는지 → GoTo·Turn·Dock가 그 면 이름으로 불리는지 → 팔·홈 이동이 **없는지** → 결과 한 줄이 써지는지
2. 연속: `도킹 식기함1` → `도킹 식기함2`로 보내면 두 번째의 맨 앞에서 LeaveStation이 holder_s1 줄로 불리는지
3. 주문 중 도킹 글 → 거절, 모르는 이름 → 안 움직임
4. **일반 주문 그대로인지**: 기존 `test_mock.sh`, `test_ppa.sh`, `test_stage.sh`, `test_order.sh`, `test_safety.sh` 전부 통과

**실물 순서** (리드가 옆에 있을 때, 한 번에 하나)
1. 팔 프로그램을 켠다 (`limo_boot.sh arm`, 손목 카메라 노드는 끔) → `ARM_OFF=1 bash limo_jazzy.sh bt-up`
2. 앱 칩이 "가구로 맞춤"인지 본다.
3. `도킹 점검 식기함1` → `도킹 식기함1` → 결과 줄을 본다. 3번 한다(사이에 `도킹 끝`).
4. 식기함2 → 식탁1-1 → 식탁1-2 → 식기함3·4(짧은 면) 순서로 한다. 쉬운 긴 면부터다. 처음 한 바퀴는 면마다 1번만 한다.
5. 면마다 3번 결과를 `dock_test_summary.py`로 뽑아 표로 남긴다(`docs/status/`).
6. 실패가 나면 그 면에서 멈추고, 결과 줄의 `stage`·`detector`·`final`로 원인을 하나 정해 고친 뒤 같은 면부터 다시 한다.
