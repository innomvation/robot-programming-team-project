# 12/03 우리 팔 모델 ↔ BT·주행 연결 (집기·IK 놓기) 과 쥔 채 주행 시험

**상태: 실물 시험 T2 (실행기 HTTP) 와 T3 (BT 액션 경유) 통과.** 코드는 LIMO 에 올라가 있고 BT 쪽 플래그 `ik_place_objects` 는 **기본 꺼짐** (예전 손목 노드 place 그대로). 켜는 방법은 3장. 아직 BT 주문으로 끝까지 (식기함 도킹 → 집기 → 식탁 → 놓기) 돌려 보지는 않았다.

## 1. LIMO 에서 확인한 현재 구조 (읽기만, 12/03)
- BT·Nav2·도킹·브리지·실행기는 LIMO 의 `ts_apps` 컨테이너 `~/ts_demo` 와 `physical_ai_server` 컨테이너 `/workspace/ts_act` 에 배포돼 있다. **11/29~11/30 리드 변경은 저장소에 없다** (저장소 마지막 팀원 푸시는 11/28 `deploy/bt-1128-dock-iter`, `deploy/nav2-1128`). LIMO 사본은 그 브랜치와 `bt_nodes.py` +168/−15줄, 브리지 +54/−5줄 다르다.
- 집기 연결은 이미 돼 있다: BT `/ts/pick_object` → 브리지 `pick` → 실행기 HTTP `/pick` (`ts_act_runner.py`, 우리 `act_try`·`cup_refine` 을 CPU 로) (설정 `act_objects: [cup, plate, chopsticks]`).
- 놓기는 우리 IK 와 연결돼 있지 않았다: BT `/ts/place_object` → 브리지 `place` → 손목 노드의 가르친 자세 `place`.
- **도킹 시험 모드 (`도킹 식기함1` 주문) 는 설계 문서 (`docs/design/dock-test-mode.md`) 뿐이고 LIMO 에 구현돼 있지 않다.**
- 찾기 서비스 `/ts/find_furniture` 는 식기함 외에 식탁 `want_tables` (기본 1) 개를 더 요구한다. 식탁이 없으면 성공할 수 없다.
- 실물 BT 기록 (`bt/runs/runs.jsonl` 55건): 완주 3건 (모두 11/26), 11/28 이후 16건 완주 0. 실패 이유 대부분 `식기함 옆에 서기 실패 (모든 방법)`. 11/30 마지막 4건 단계별 실패는 `pick` 6·2·1회, `spin` 4~5회, `dock` 1회 (숫자로 본 추정: 도킹보다 집기 실패가 재시도를 부른 것으로 보이나 단계 로그가 비어 있어 확정 못 함).

## 2. 12/03 실물 시험 (노트북에서, BT 없이)
| 시험 | 결과 |
|---|---|
| LIMO 안 CPU 모델로 접시 집기 (`/pick`, 실행기) | 성공. 예측 4.8 s, 닫는 스텝 61 |
| 쥔 채 정지 상태 점검 | 모델 끝 자세에서 라이다 가림 없음 (접힘/든 상태 20° 구간 비교), 그리퍼 모터 21°C |
| 쥔 채 Nav2 목표 앞 0.5 m | 성공 (허용 오차 0.25 m 안에서 0.32 m 이동, 쥠 유지) |
| 같은 방식 복귀 (출발 자리 목표) | **실패**: 남은 거리 0.4 m 에서 45 s 변화 없음, 시간 초과 취소. 원인 모름 (뒤쪽 목표라 방향을 돌려야 하는데 컨트롤러가 못 돌림, 식탁 가장자리 0.17 m 가 inflation 0.4 m 에 걸림 등 가설) |
| Nav2 `/backup` 0.335 m (0.08 m/s) | 성공. 로봇 뒤쪽은 라이다 사각 (-110°~+110° 만 보임) → 지나온 길이라 가능했음 |
| 위치 인식 | 시험 중 `map_to_odom` 이 몇 cm 움직여 지도 좌표로는 오른쪽 11 cm 어긋난 것처럼 나왔으나 라이다로 잰 식탁 가장자리 거리 (0.17 m) 는 출발과 같았다 → 놓기 기준은 지도 좌표가 아니라 라이다로 잡았다 |
| 우리 IK 놓기 (노트북 `place_table_left.py --deg 100`) | 성공, 데몬 `ok` |
| 임시 BT (식기함 도킹만) 에 주문 `1 1` | **BT 가 미션을 시작하지 않음** (로그 줄·`/ts/status` 없음). 주문이 안 닿았는지 트리가 안 시작했는지 모름. 원래 BT 로 복구함 |

## 3. 새로 만든 것 (이 브랜치, `tools/limo_act_runner/`)
- `ik_place_api.py`: `build(kind, qg, q_now, x, y, z_top, speed, obstacles)` → 팔 데몬 traj. 세 놓기 스크립트 (`tools/limo_trial/place_*.py`) 의 `build` 를 그대로 쓴다. plate 는 목표 (x, y) 를 팔 축 기준 각도·거리로 바꿔 `place_table_left.build`, cup 은 `place_cup.build`, chopsticks 는 `place_stick.build` (쥔 자세 `qg` 필요).
  - **시작 자세 두 가지 모두 오프라인으로 경로가 만들어지고 데몬 검사 (`arm_traj.plan`, LIMO 설정, 속도 1.4) 를 통과**: 쥔 뒤 운반 자세 (`visual_req.CARRY_PATH[-1]`, 손끝 z 0.33 m) 와 모델 끝 자세.
  - 닿지 않는 목표·쥔 자세 없음·모르는 물건은 `ValueError` (팔은 안 움직임).
- `ts_act_runner.py` (LIMO `/workspace/ts_act/ts_act_runner.py` 의 새 판, 패치 `ts_act_runner_ik_place.patch`):
  - 집기 성공 뒤 쥔 자세 (act_try 가 `log.jsonl` 에 적는 `{"k":"grasp","q":[...]}`) 를 기억한다.
  - `POST /place {id, obj, x, y, z_top?, obstacles?}` (base_link, m) → `GET /job?id=` 결과 `{ok, released, why, unreachable?, not_holding?, grip_after, info}`. 쥔 채 busy 가 풀리길 기다렸다 (최대 40 s) 지금 관절에서 시작해 놓고 접는다. 안 닿으면 이유에 `안 닿음` 이 들어간다 (브리지가 `ERR_UNREACHABLE` 로 읽음).
  - 설정 파일 `/workspace/ts_act/ik_place.json` (없으면 예전 동작): `{"keep_pose": true}` = 쥔 뒤 운반 자세로 안 들고 모델 끝 자세 그대로 (환경 변수 `ACT_KEEP_POSE=1` 도 같음), `{"speed": 1.4}`.
- `ts_arm_bt_bridge_ik_place.patch` (LIMO `~/ts_demo/bt/.../ts_arm_bt_bridge.py` 기준, +46줄, 한 줄이 `else` 안으로 들어간 것 외 순수 추가): `place()` 가 `ik_place_objects` 에 든 물건이면 `ik_place_call` (실행기 `/place`, `act_call` 과 같은 취소·멈춤·경보·시간 초과 규칙) 을 부른다. **기본 `ik_place_objects: []` = 예전 손목 노드 place.**
  - 켜기 (코드·설정 파일 수정 없이): BT 를 `TS_ARM_BRIDGE_CFG='{"ik_place_objects": ["plate","cup","chopsticks"]}'` 환경 변수와 함께 켠다 (`run_bt_limo.sh` 가 브리지에 넘김).
- 오늘 맞춘 집기 코드 (`act_try`·`cup_refine`·`stick_refine`: 보정 2번, 올리기 0.2 mm, 내리기 0.4 mm, `arrive: settled`) 를 LIMO 에 올렸다. `act_try` 는 실행기가 넘기는 인자 목록에 없는 `arrive`·`go_anyway`·`down_after_refine` 을 `_opt()` 기본값으로 처리한다 (실행기 파일을 안 고치고 호환). 기본값 = 사용자가 정한 12/02 설정.
- 시험·운영 스크립트 (`tools/limo_act_runner/`):
  - `test_ik_place_t2.sh`: LIMO 안에서 BT 없이 집기 → 놓기를 실행기 HTTP 로 한 번 (T2).
  - `test_bridge_place_t3.sh`: 집기는 실행기로, 놓기는 BT 액션 `/ts/place_object` 를 `base_link` 목표로 보내 브리지 경유 (T3). BT 가 플래그를 켠 채 떠 있어야 한다.
  - `start_bt_ik.sh`: 플래그를 켠 BT 를 켠다 (`ts_apps` 컨테이너 안에서, 원래 `run_bt_limo.sh` 그대로 `TS_ARM_BRIDGE_CFG` 만 추가). 끄고 원래대로: `limo_jazzy.sh bt-down` 뒤 `bt-up`.
  - `restore_drive_1203.sh`: LIMO 의 `act_try`·`cup_refine`·`stick_refine`·`ts_act_runner.py` 를 `*.bak_1203` (12/03 처음 올리기 전) 으로 되돌리고 실행기를 환경 변수 없이 다시 켠다 (브리지 파일은 `ts_apps` 의 `ts_arm_bt_bridge.py.bak_1203`).

> **12/05 주의:** 위 `restore_drive_1203.sh` 는 12/04 이후 쓰면 안 된다. 12/04 15:33 에 팀원이 LIMO 실행기를 고쳤고 (모델 시작 자세 검사 `start_check`, 접시 쥠 카메라 확인), 15:40 에 브리지도 고쳤다. `*.bak_1203` 은 11/30 판이라 되돌리면 이 수정과 12/03 `/place`·12/02 컵 보정 설정이 같이 사라진다. 지금 LIMO 는 이 문서나 저장소 `tools/limo_act_runner/` 보다 새 상태다 (PR #58 도 12/04 실행기 수정은 아직 안 들어 있음). 그래서 스크립트는 `FORCE=1` 이 없으면 멈추게 바꿨다. 아래 "복구 가능" 표는 12/03 당시 기록이다.

### LIMO 에 올라간 곳 (복구 가능)
| 이 폴더 | LIMO |
|---|---|
| `ik_place_api.py`, 오늘 `act_try`·`cup_refine`·`stick_refine` 와 `tools/limo_trial/place_*.py` | `physical_ai_server:/root/ts_vision/scripts/` |
| `ts_act_runner.py` | `physical_ai_server:/workspace/ts_act/ts_act_runner.py` (실행기는 `ts_act_up.sh` 로 켬) |
| 브리지 패치 적용본 | `ts_apps:/home/wego/ts_demo/bt/ts_task_manager/scripts/ts_arm_bt_bridge.py` (BT 를 다시 켜야 적용) |
- 12/03 17:19 현재 LIMO 상태: 실행기는 새 코드 (`keep_pose` 설정 파일 없음), BT 는 기본 (`bt-up`, 플래그 꺼짐). 12/03 오전 실행기에 `ACT_KEEP_POSE=1` 을 켜고 쥔 채 주행을 시험한 뒤 되돌렸다.
- **참고: `limo_jazzy.sh bt-down` 은 매번 "BT 가 INT·TERM 에 안 죽어 KILL" 로 끝났다** (BT 가 종료 신호에 반응하지 않음). 팀원이 확인할 것.


## 4. 검증 상태
T2·T3 은 자동 권한 검사기가 팔 움직임 실행을 막아 **사용자가 직접 실행**했고, 결과는 실행기·브리지 로그로 확인했다.
| 항목 | 상태 |
|---|---|
| IK 놓기 경로 (두 시작 자세 × 세 물건) 오프라인 + 데몬 검사 | 통과 |
| 실행기 `/place` 그리퍼 열린 상태 거절 (팔 안 움직임) | 통과 (실물 LIMO) |
| **T2: 실행기 `/pick` → `/place` (접시, 실물 팔)** | **통과.** 집기 `ok`, 쥔 자세 기록, 운반 자세 (`q ≈ [0.12, -0.95, 0.87, -0.27, -0.12]`) 에서 시작한 IK 놓기 12점 `ok`·`released: true`, 끝 자세 접힘, 경보 없음 |
| **T3: BT 액션 `/ts/place_object` (`base_link` 목표) → 브리지 → 실행기 `/place`** | **통과.** 브리지 로그 `ACT> place plate base_link (-0.065, 0.302)` → `ACT< place ok=True released=True (14.2 s)` → `[place] plate → t3_seat: success=True holding=False` |
| 컵·젓가락 IK 놓기 실물 | **안 돌림** (오프라인 경로·데몬 검사만 통과) |
| BT 주문 (식기함 도킹 → 집기 → 식탁 → 놓기) 끝까지 | **안 돌림.** 임시 BT 에 주문이 안 먹은 원인도 모름 |
| 쥔 채 주행 중 IK 놓기 (도킹한 식탁 앞에서) | 안 돌림 (주행은 2장 시험만) |

## 5. 알려진 한계
- 놓을 자리 주변 다른 식기 위치를 모른다 (`obstacles` 없으면 멀리 있다고 보고 간격 검사 안 함). 호는 가능한 가장 높은 높이부터 잡아 실제로는 거의 걸리지 않지만 접시·컵이 이미 놓인 자리에 놓을 때는 확인이 필요하다.
- 놓는 높이는 쥘 때 높이 기준 (접시는 `z_top`). 식기함과 식탁 높이가 다르면 `z_top`·쥔 높이 보정이 필요하다.
- 접시·젓가락은 쥠을 그리퍼 값으로 판단할 수 없다 (`held None`). 컵 림만 집으면 그리퍼 값이 -0.04 (빈손과 같음).
- 쥔 자세가 없는 컵·젓가락은 못 놓는다 (이 실행기가 집은 것이 아니면). 접시는 상수 기준이라 기록 없이도 된다.
- `yaw` 는 무시한다 (젓가락 방향은 집을 때 손 방향 유지).
- 후진은 라이다가 뒤를 못 봐서 지나온 길일 때만. Nav2 에는 직진 동작 (`drive_on_heading`) 이 없고 `/backup` 과 `/spin` 만 있다.

## 6. 이어서 할 일 (팀원)
1. T2 와 BT 경유 시험 (`TS_ARM_BRIDGE_CFG` 로 플래그 켜고 `/ts/place_object` 또는 주문) — 이 문서 3장·`tools/limo_act_runner/`.
2. 식기함 도킹 시험 모드 구현 (설계: `docs/design/dock-test-mode.md`), 찾기 서비스의 `want_tables` 와 식탁 없는 시험 방법.
3. Nav2 가 뒤쪽 목표 (복귀) 에서 멈추는 문제 (원인 모름), 임시 BT 에 주문이 안 먹은 원인.
4. 11/29~11/30 LIMO 변경을 저장소에 올리기 (이 문서의 비교 기준: LIMO `~/ts_demo` 사본 `bt_nodes.py` md5 699801ae, 브리지 aceedd02, 감지기 5a8bdd96).
