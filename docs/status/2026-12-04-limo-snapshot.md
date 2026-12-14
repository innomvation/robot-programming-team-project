# 2026-12-04 — LIMO 에서 돌고 있는 코드를 저장소로 (스냅숏)

**왜:** 리드가 11/29~11/30 LIMO 에서 바로 고친 BT·도킹 코드가 저장소에 없었다 (`docs/status/2026-12-03-arm-bt-ik-place-and-drive.md` 6장 4번). LIMO 가 고장 나거나 초기화되면 사라지므로, 12/04 14:00 LIMO 에 있던 그대로 이 브랜치에 올린다.

- 기준 브랜치: `deploy/nav2-1128` (ts_demo 폴더가 있는 마지막 브랜치) 위에 LIMO 파일을 덮어씀. **지운 파일 없음** (LIMO 에 없는 저장소 파일은 그대로 둠).
- 코드는 고치지 않았다. LIMO 사본 그대로.
- 빼고 올린 것: 녹화(`rec`, 141 MB), 로그(`logs`, 2.3 GB), `captures`, BT 실행 기록(`bt/runs`), 빌드 결과(`bt/ws/build`, `install`), 내장 라이브러리(`bt/pylib`), `*.bak*`, `__pycache__`.

## 어디서 어디로
| LIMO | 저장소 |
|---|---|
| `ts_apps:~/ts_demo/bt/ts_task_manager/` | `table_setting_ws/src/ts_task_manager/` |
| `~/ts_demo/bt/{py_bt_ros, places_limo.yaml, run_bt_limo.sh, run_bt_dock_test.sh}` | `table_setting_ws/src/ts_demo/bt/` |
| `~/ts_demo/{nav2, nav, scripts, config, ts_rec.py}` | `table_setting_ws/src/ts_demo/` 같은 이름 |
| `physical_ai_server:/root/ts_vision/scripts/` | `table_setting_ws/src/ts_webots_sim/scripts/` |
| `physical_ai_server:/root/ts_vision/config/` | `table_setting_ws/src/ts_webots_sim/config/` |
| `physical_ai_server:/workspace/ts_act/{ts_act_runner.py, ts_act_up.sh}` | `tools/limo_act_runner/` |

## 확인용 md5 (앞 8자리, 12/04 LIMO)
| 파일 | md5 |
|---|---|
| `bt_nodes.py` | 699801ae (12/03 문서의 값과 같음 → 12/03 이후 안 바뀜) |
| `ts_arm_bt_bridge.py` | e17375fa (12/03 IK 놓기 패치 적용본) |
| `ts_dock_detector.py` | 5a8bdd96 |
| `ts_localizer.py` | 27765893 |
| `demo_runner.py` | aa727188 |
| `ts_act_runner.py` | 05b88411 (`feature/arm-bt-ik-place` 의 것과 같음) |
| `wrist_vision_node.py` | 16e982da |
| `act_try.py` | 4c2becb2 |

## 팔(모방학습) 쪽 비교
`feature/arm-bt-ik-place` (12/03) 의 `ts_webots_sim/scripts` 와 비교: 같음 70, 다름 4 (`wrist_vision_node.py`, `visual_req.py`, `object_markers.py`, `test_approach_plan.py`), 그 브랜치의 이 폴더에 없음 4 (`place_*.py` 3개·`ik_place_api.py` — 그 브랜치에서는 `tools/` 아래에 있음).
`wrist_vision_node.py` 차이는 12/02 "엎은 컵을 접시로 잡는 문제" LIMO 패치로 보임 (확인 필요).

## BT ↔ 모방학습 연결 (LIMO 실제)
BT `/ts/pick_object` → 브리지 `ts_arm_bt_bridge.py` `pick` → 실행기 HTTP `/pick` (`ts_act_runner.py`, 물건 `cup·plate·chopsticks`).
놓기는 기본으로 손목 노드의 가르친 자세. IK 놓기는 `TS_ARM_BRIDGE_CFG='{"ik_place_objects": [...]}'` 로 켤 때만.

## 합칠 때 주의
- 이 브랜치는 `deploy/bt-1128-dock-iter`·`feature/arm-bt-ik-place` 와 같은 파일을 건드린다. LIMO 가 지금 돌리는 것이 기준이므로 충돌이 나면 **이 브랜치(LIMO) 쪽을 먼저 보고** 결정한다.
