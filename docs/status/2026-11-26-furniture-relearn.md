# 2026-11-26 가구 자리 다시 찾기 (relearn) — 앱 쪽 약속

결론: 앱은 **서비스 하나 (다시 찾기 시작)** 와 **토픽 하나 (확인)** 를 보내고, **상태 토픽 하나** 만 보면 된다.
지도 파일은 사람이 확인 (accept) 했을 때만 바뀐다. 주문 때는 저장 자리 근처부터 확인하고, 없으면 `stale` 상태로 "가구가 옮겨진 것 같아요, 다시 찾기 해 주세요" 를 알린다.

코드: `table_setting_ws/src/ts_demo/nav2/ts_furniture_finder.py` (노드), `scripts/furniture_prior.py` (규칙, ROS 없음).
BT 쪽: `rpt-bt-ppa` `feature/bt-ppa-redesign` `bt_nodes.py` (FurnitureKnown·FindFurniture).

## 토픽·서비스 (모두 map 틀, 길이 m, 방향 rad + `yaw_deg`)

| 이름 | 형식 | 방향 | 뜻 |
|---|---|---|---|
| `/ts/furniture/relearn` | `std_srvs/Trigger` | 앱 → LIMO | 다시 찾기 시작. **바로 답한다** (success=false 이면 message 에 이유: BT 가 주문 중, 이미 찾는 중). 결과는 아래 토픽으로 |
| `/ts/furniture/status` | `std_msgs/String` JSON, transient_local | LIMO → 앱 | 지금 상태 (아래). 앱은 이것만 보면 된다 |
| `/ts/furniture/proposal` | `std_msgs/String` JSON, transient_local | LIMO → 앱 | 찾은 자리 제안 (지도에 그리기용) |
| `/ts/furniture/confirm` | `std_msgs/String` JSON | 앱 → LIMO | 제안 확인 / 취소 / 손으로 고친 값 |
| `/ts/phase` | `std_msgs/String` | LIMO → | 다시 찾기 동안 `drive` (제자리 회전), 끝나면 `idle` |

### `/ts/furniture/status`
```json
{"state": "proposal", "message": "찾은 가구를 확인해 주세요: holder (1.50, 0.50, 81°, 30 장), ...", "t": 1795682100.4,
 "proposal_id": "a1b2c3d4", "complete": true, "missing": []}
```
`state` 값:
- `relearning` 돌아보며 찾는 중 (바퀴가 돎). `proposal` 제안 나옴 → 사람에게 확인 받기. `error` 못 찾음·위치 모름 (message 를 그대로 보여 줌)
- `saved` 저장함 (`saved` = 저장 시각, `map_path`). `cancelled` 취소 (저장 안 함). `rejected` 확인을 못 받음 (message: 제안 없음, 번호 다름, 10 분 지남, 주문 중 …)
- 주문 때: `checking` 저장 자리 확인 중 → `checked` (`prior: "ok"` 저장 자리 그대로, `prior: "none"` 저장 자리 없이 넓게 찾음)
  또는 **`stale`** (`prior: "stale"`, `stale_items: ["holder", "table1"]`, `message: "가구가 옮겨진 것 같아요, 다시 찾기 해 주세요"`).
  `stale` 이어도 주문은 넓게 찾기로 계속한다 (찾으면 주문 진행). 앱은 이 문장을 띄우고 '다시 찾기' 버튼을 권하면 된다.

### `/ts/furniture/proposal`
```json
{"id": "a1b2c3d4", "t": 1795682100.4, "frame": "map", "complete": true, "missing": [], "robot": [0.0, 0.0, 0.0], "expires_s": 600,
 "items": [
  {"key": "holder", "kind": "holder", "x": 1.4964, "y": 0.4982, "yaw": 1.41512, "yaw_deg": 81.1, "dims": [0.6, 0.4],
   "frames_agreed": 30, "frames_looked": 30, "confidence": 1.0, "number": null},
  {"key": "table1", "kind": "table", "x": 2.9066, "y": -0.5857, "yaw": -0.13917, "yaw_deg": -8.0, "dims": [0.65, 0.61],
   "frames_agreed": 30, "frames_looked": 30, "confidence": 1.0, "number": 1}]}
```
- `x, y` = 가구 가운데, `yaw` = 첫 치수 (`dims[0]`, 긴 변) 방향. `frames_agreed` = 같은 자리 (5 cm, 6°) 로 맞은 라이다 장 수,
  `frames_looked` = 이번에 본 전체 장 수, `confidence` = `frames_agreed / 한 번 볼 때 장 수 (10)` (1 이 최대).
- `complete=false` 이면 `missing` 에 빠진 종류 (`holder`, `table`). 그래도 확인하면 저장은 식기함·식탁이 둘 다 있을 때만 된다.
- 저장된 뒤에는 같은 토픽에 `{"id": ..., "saved": true, "items": []}` 를 낸다 (지도에서 제안 도형 지우기).

### `/ts/furniture/confirm`
```json
{"accept": true, "proposal_id": "a1b2c3d4",
 "corrections": {"table1": {"x": 2.93, "y": -0.58, "yaw_deg": -5.0}}}
```
- `accept: false` = 취소 (지도 파일 그대로). `proposal_id` 는 넣는 것을 권함 (다른 제안을 잘못 확인하지 않게).
- `corrections` 는 고칠 가구만, 고칠 칸만. 값은 **map 틀 절대값** (차이가 아님). 방향은 `yaw_deg` (도) 또는 `yaw` (rad).
- 제안 뒤 600 초가 지나거나, BT 가 주문 중 (`/ts/phase` 가 idle 이 아님) 이면 `rejected`.

## 흐름
1. 주문이 없을 때 (BT idle) 앱이 `/ts/furniture/relearn` 을 부름 → status `relearning`, `/ts/phase=drive`.
2. LIMO 가 제자리에서 120° 씩 세 번 돌며 본다 (Nav2 Spin, 마지막에 처음 방향). 모자라면 11/25 규칙대로 윤곽 옆으로 다가가 본 뒤 처음 자리로 돌아온다 (Nav2).
3. `/ts/phase=idle` 뒤 `/ts/furniture/proposal` + status `proposal`. 앱은 지도에 그려 보여 주고, 필요하면 끌어서 고친 값을 만든다.
4. 앱이 `/ts/furniture/confirm` → status `saved` (지도 파일 `~/.config/ts_demo/map.yaml`, 예전 파일은 `.bak`). 위치 추정 노드·BT 가 바로 새 자리를 씀.
5. 다음 주문부터: BT 가 주문마다 가구 찾기 (`/ts/find_furniture`) 를 한 번 부르고, 노드는 저장 자리 0.5 m·20° 안에서 같은 종류·크기만 본다.
   옆면 하나로도 길이·반사 색 (검은 식기함 / 흰 식탁) 이 맞으면 확인 (실물 녹화로 1 초 안, 회전 없음). 창 밖의 비슷한 것은 안 본다.
   2 번 봐도 없으면 status `stale` → 예전 넓게 찾기. 넓게 찾은 자리는 이번 주문에만 쓰고 지도 파일은 안 고친다.

## 지도 파일 (`~/.config/ts_demo/map.yaml`)
예전 읽는 쪽 (ts_localizer, demo_runner) 과 같게 `x, y, yaw` 는 출발 자리 (`poses.yaml` home) 기준이고, 같은 값의 map 틀 값을 `map_x, map_y, map_yaw` 로 함께 적는다.
머리에 `saved` (시각, +0900), `saved_unix`, `home_in_map`, `by` 가 있다. 고친 가구는 `corrected: true`.

## 시험 (Webots 없이, 11/25 실물 라이다 두 장)
- `scripts/test_furniture_prior.py` 24/24: 맞는 저장 자리 → 옆면 하나로 3 장만에 확정 / 1 m 옮김 (네 쪽) → 안 받음·stale / 검은 하드 케이스 등 엉뚱한 것 43 곳 × 종류 × 방향 2064 번 → 하나도 안 받음 / 종류 바꿈·45° 다름·크기 다름 → 안 받음 / 확인 흐름·저장·다시 읽기
- `scripts/test_finder_relearn_ros.py` 15/15: 노드를 ROS 로 띄우고 녹화를 /scan 으로, Nav2 는 바로 성공하는 대역. 다시 찾기 → 제안 → 확인 → 저장, 주문 찾기 (저장 자리 확인 0.9 s, 회전 0), 1 m 옮김 → stale → 넓게 찾아 성공, 지도 파일 그대로
- 시험 못 한 것 (실물 확인 필요): 실제로 돌았을 때 다른 쪽이 보이는지, Spin 회전 각 정확도, 실물에서 다시 찾기 걸리는 시간

## LIMO 에 올리기 (리드가 있을 때, 주문이 없을 때)
1. 파일 (데스크탑 → LIMO):
   - `rpt-demo` `table_setting_ws/src/ts_demo/nav2/ts_furniture_finder.py` → `~/ts_demo/nav2/`
   - `rpt-demo` `table_setting_ws/src/ts_demo/scripts/furniture_prior.py` → `~/ts_demo/scripts/` (새 파일, 가구 찾기 노드가 `../scripts` 에서 읽음)
   - `rpt-bt-ppa` `table_setting_ws/src/ts_task_manager/scenarios/table_setting/bt_nodes.py` → `~/ts_demo/bt/ts_task_manager/scenarios/table_setting/`
   - `deploy_demo.sh` 는 쓰지 않는다 (다른 세션이 고치는 중인 demo_runner.py 등을 같이 올림). 위 세 파일만 scp.
2. 다시 켜는 순서: ① BT 끄기 (주문 없음 확인) ② 가구 찾기 노드만 다시 켜기 — Nav2 launch 가 `ExecuteProcess` 로 띄운 것이라
   그 프로세스를 끄고 같은 컨테이너에서 `python3 -u ~/ts_demo/nav2/ts_furniture_finder.py` 를 다시 띄우거나, Nav2 launch 전체를 다시 켬
   (어느 컨테이너·명령인지 확인 필요: `limo_jazzy.sh` 의 Nav2 항목) ③ `limo_jazzy.sh bt-up`. 위치 추정 노드 (ts_localizer) 는 바꾸지 않았으므로 그대로 둔다.
3. 확인: `ros2 service list | grep furniture` 에 `/ts/furniture/relearn` · `/ts/find_furniture`, 로그 첫 줄 `저장 자리 씀 (0.5 m, 20°)`.
4. 처음 한 번: LIMO 를 출발 자리에 두고 다시 찾기 → 제안 확인 (accept). 어제 자동 저장된 지도 파일도 저장 자리로 읽히므로, 확인 전에는 그 값이 쓰인다.
