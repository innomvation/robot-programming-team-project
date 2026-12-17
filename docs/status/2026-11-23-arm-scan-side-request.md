# 팔 scan 에 판 쪽 알려 주기 (정후 요청)

작성: 실행기 담당 (11/23). 대상: 팔 담당 정후 (`wrist_vision_node.py` scan, 팔 데몬). 실행기는 이미 아래 필드를 보내고 있고, 팔이 모르면 무시하므로 지금 실행은 깨지지 않는다.

## 왜 (11/23 17:32 실물 로그)

- 주문 "1번 테이블 1명". 식기함 주차 로그에서 판은 LIMO **왼쪽** 에 있었다.
- 접시는 주차 실패로 못 집었고, 컵·숟가락·젓가락은 `scan_*` 가 ok 로 끝났는데 실행기가 "긴 옆면 3, s +0.00 에서 없음" -> `no_object` 로 기록했다.
- 리드: "팔을 반대 방향으로 뻗었어야 하는데 안 뻗었다. 식기함·식탁 위치가 이미 정해져 있는데 왜 팔이 그쪽으로 못 돌아가나."
- 지금 `scan` (arm-approach-std / arm-daemon 의 `wrist_vision_node.py` `scan`) 은 방향 인자가 없다. 항상 `overview_ref.json` 의 한 자세(전체 보기)로만 가서 찍는다. 식기함 오른쪽 주차(11/22 결정, `pick.allow_right`)나 왼쪽 주차에서 판이 있는 쪽으로 팔이 돌지 않는다.

## 필요한 동작

1. `scan` 이 `side` 를 받으면, 그 쪽에 판(식기함)이 있다고 보고 **그 쪽으로 전체 보기 자세를 취한다** (오른쪽이면 joint1 을 거울 방향으로, 가르친 자세를 거울로 바꾼 자세). 사진 속 상자 -> base_link 좌표 변환(`map_u`)과 `reach` 계산도 그 쪽 기준으로.
2. `board_bearing_deg` 가 있으면 전체 보기 자세의 joint1 을 판 가운데 방향에 맞춰 조금 더 돌려도 된다 (없으면 side 의 기본 방향).
3. 모르는 필드는 무시 (이전 실행기와 호환). `side` 가 없으면 지금처럼 동작.
4. `get`(object_id) 도 같은 `side` 를 이미 받는다. scan 과 get 이 같은 쪽을 쓰도록.
5. `place` 는 이미 `side` 를 받는다. 실행기가 `board_bearing_deg` (식탁 가운데 방향)를 같이 보낸다. 선택 사항.

## 필드 형식

실행기가 보내는 요청 (`/ts/arm/vision_req` JSON):

```json
{"cmd": "scan", "objects": ["cup"], "id": "demo_scan_cup_173212",
 "side": "left", "board_bearing_deg": 82.5}
```

- `side`: `"left"` | `"right"`. 판(식탁)이 LIMO 의 어느 쪽에 있는지. `place` 의 `side` 와 같은 뜻.
- `board_bearing_deg`: 숫자 (도). base_link 에서 본 판 가운데의 방향. 앞 0, 왼쪽 +, 오른쪽 -. 판 가운데는 등록 가구 위치 + 지금 주차 자세로 계산. 등록 위치를 모르면 이 필드는 빠지고 `side` 만 간다.
- `get`: `{"cmd":"get","object_id":"paper_cup#3","mode":"carry","side":"left","board_bearing_deg":82.5}` (`pick.allow_right` 일 때 또는 오른쪽 주차일 때).
- `place`: 기존 `side` 에 `board_bearing_deg` 추가.

## 확인 방법

- 판을 LIMO 오른쪽에 두고 `{"cmd":"scan","objects":["cup"],"side":"right"}` -> 팔이 오른쪽으로 돌아 컵이 `seen`/`reach` 에 나오는지.
- 왼쪽 주차 `{"side":"left"}` 는 지금 동작과 같아야 한다 (회귀 없음).
