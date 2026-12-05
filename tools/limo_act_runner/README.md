# 우리 팔 모델 ↔ LIMO BT 연결 (12/03)

자세한 설명·시험 결과·한계: `docs/status/2026-12-03-arm-bt-ik-place-and-drive.md`.

| 파일 | 설명 |
|---|---|
| `ik_place_api.py` | IK 놓기 경로 만들기 (`tools/limo_trial/place_*.py` 의 build 를 부름). `physical_ai_server:/root/ts_vision/scripts/` 에 `place_table_left.py`·`place_cup.py`·`place_stick.py` 와 같이 둔다 |
| `ts_act_runner.py` | LIMO ACT 실행기 새 판 (`/place`, 쥔 자세 기록, `/workspace/ts_act/ik_place.json` 설정). 원본 대비 패치: `ts_act_runner_ik_place.patch` |
| `ts_arm_bt_bridge_ik_place.patch` | BT 브리지 (`ts_demo/bt/ts_task_manager/scripts/ts_arm_bt_bridge.py`, LIMO 12/03 판 md5 `aceedd02` 기준) 에 `ik_place_objects` 플래그와 `ik_place_call` 추가. 저장소의 `ts_task_manager` 사본은 11/28판이라 이 패치와 맞지 않는다 |
| `start_bt_ik.sh` | 플래그를 켠 BT 를 켠다 (`ts_apps` 안에서) |
| `test_ik_place_t2.sh`, `test_bridge_place_t3.sh` | 실물 시험 (팔이 움직임). 접시가 식탁 위 팔이 닿는 자리에 있어야 한다 |
| `restore_drive_1203.sh` | **12/04 이후 쓰지 말 것.** LIMO 의 집기·실행기 파일을 12/03 올리기 전 (11/30 판) 으로 되돌려서 12/04 팀원 수정 (시작 자세 검사·접시 쥠 카메라 확인) 이 사라진다. `FORCE=1` 이 없으면 아무것도 안 하고 끝난다 |

플래그: BT 를 `TS_ARM_BRIDGE_CFG='{"ik_place_objects": ["plate","cup","chopsticks"]}'` 와 함께 켜면 그 물건은 우리 IK 놓기. 기본 `[]` = 예전 손목 노드 place.
