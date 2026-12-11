# 2026-12-11 접시 흐름 BT (도킹 → 스캔 → 집기 → 식탁 → IK 놓기)

## 결론
- 식기함에서 접시를 집기까지는 **새 BT 로 실물에서 성공했다.** (식기함 도킹 → 스캔 → 집기, 12/11 18:18)
- **식탁으로 쥔 채 이동하는 단계에서 막혀** 식탁 도킹과 IK 놓기는 아직 한 번도 못 돌렸다.
- 막힌 원인은 확정하지 못했다. 가장 유력한 추정은 **가구 지도의 식탁 위치가 실제 식탁과 다르다는 것**이다 (아래 "막힌 곳").
- 새 BT 파일은 LIMO 에 **새 파일로만** 올렸고, 기존 파일은 고치지 않았다.

## 이 브랜치에 있는 것
| 파일 | 설명 |
|---|---|
| `table_setting_ws/src/ts_task_manager/scenarios/table_setting/plate_flow.xml` | 전체 흐름 |
| `.../plate_flow_pick.xml` | 위와 같고 식탁 이동·놓기만 뺌 (집기까지만) |
| `.../holder_scan_pick_test.xml` | 이미 식기함 옆에 도킹해 있을 때: 스캔 → 집기만. 바퀴는 안 움직임 |
| `tools/limo_plate_flow/test_bt_plate_flow.sh` | 시험 스크립트 (점검 → 설정 → BT 켜기 → 주문 → 로그 → 정리) |
| `tools/limo_plate_flow/send_order.py` | 주문 글을 `/ts/order` 로 한 번 보냄 |
| `tools/limo_plate_flow/send_home_pose.py` | 위치 추정에 로봇 위치를 한 번 알려 줌 (`/initialpose`) |

XML 은 LIMO 의 `~/ts_demo/bt/ts_task_manager/scenarios/table_setting/` 에 있던 파일을 그대로 가져왔다. 경로는 `sync/limo-1211` 브랜치의 구조에 맞췄다.

## BT 흐름 (`plate_flow.xml`)
```
OrderReceived                       주문 "1 1 접시" 를 받음
ReactiveSequence (매 tick 안전 확인)
  NoEStop, BatteryOk, FurnitureKnown, SortQueue
  ForEachTask
    Fallback
      Sequence 본 흐름
        SubTree at_holder           식기함으로 이동 + 도킹
        FindObject                  스캔 (손목 카메라로 접시 찾기)
        PickObject                  집기 (ACT 모델), 쥔 자세 그대로 끝
        SubTree at_seat             식탁으로 이동 + 도킹
        PlaceObject                 IK 놓기 (실행기 /place)
      Sequence 빈손이면 원상복귀     HoldingIs[no] → SafeArm(접기) → LeaveStation → home 이동
      AlwaysFailure                 쥔 채 실패하면 팔·바퀴를 안 움직이고 멈춤
    결과 기록: 성공이면 done, 아니면 giveup (다시 시도 없음)
```
- `FurnitureKnown` 은 가구 목록에서 자리 좌표를 갱신하려고 넣었다. 가구가 없으면 바퀴를 움직이지 않고 끝난다. 로봇이 혼자 돌아다니며 가구를 찾는 `FindFurniture` 는 일부러 뺐다.
- `ForEachTask` 에 결과 처리 서브트리를 안 주면 성공해도 항상 "작업 포기" 로 찍힌다. 그래서 작은 결과 기록(`TaskSucceeded` → `Decide done`)을 직접 넣었다.

## 정한 것 (12/11)
1. **물체가 없으면 바로 원상복귀한다.** 반대편 옆면에서 다시 찾는 것(`pick_side`)은 나중에 붙인다. 이미 팀 BT 에 있는 기능이다. 다시 넣으려면 `FindObject`, `PickObject` 자리에 `<SubTree ID="pick_side"/>` 를 넣으면 된다. 다만 `ReachHere`, `ShiftAlong`, `PickUnreachable` 이 같이 들어온다.
2. **집은 뒤 모델이 끝난 자세 그대로 움직인다. 운반 자세는 쓰지 않는다.** 주의: `SafeArm` 은 `when` 없이 쥔 채 부르면 `/ts/carry_arm` (운반 자세) 으로 움직인다. 그래서 집은 뒤 놓기 전까지는 `SafeArm` 을 쓰지 않는다.
3. **쥠 판정을 두지 않는다.** 접시는 그리퍼 값으로 쥠을 알 수 없고, 카메라 판정은 뺐다. 그래서 못 쥐어도 BT 는 "집음" 으로 볼 수 있다. 결과는 사람이 눈으로 확인한다.

2번과 3번은 실행기 설정 파일 `/workspace/ts_act/ik_place.json` 에 `{"keep_pose": true}` 를 넣어서 한다. 실행기 코드(12/04 15:33 판)는 `keep_pose` 일 때 운반 자세 이동과 그 뒤 카메라 쥠 판정을 건너뛰고 끝낸다. 이 설정은 집기 전체에 적용되므로 **시험 스크립트는 시험 동안만 파일을 만들고 끝나면 지운다.**

## 쓰는 법
LIMO 에서 (`ts_demo/bt/ts_task_manager/scenarios/table_setting/`):
1. XML 3개를 이 폴더에 복사한다.
2. 설정 파일을 만든다. `config_holder_dock_test.yaml` 을 복사해 `behavior_tree_xml:` 한 줄만 바꾼다.
   - `config_plate_flow.yaml` → `plate_flow.xml`
   - `config_plate_flow_pick.yaml` → `plate_flow_pick.xml`
   - `config_holder_scan_pick_test.yaml` → `holder_scan_pick_test.xml`
3. 실행 스크립트 `~/ts_demo/bt/run_bt_plate_flow.sh` 를 만든다. `run_bt_dock_test.sh` 를 복사해서
   - `export ARM_OFF SKIP_PICK PLACE_MODE` 줄 다음에 `export TS_ARM_BRIDGE_CFG='{"ik_place_objects": ["plate", "cup", "chopsticks"]}'` 를 넣는다. (이 플래그가 없으면 놓기가 우리 IK 놓기가 아니라 예전 손목 노드 방식이다.)
   - 마지막 줄의 `--config=` 뒤를 `scenarios/table_setting/${PICK_CFG:-config_plate_flow.yaml}` 로 바꾼다.

LIMO 에 접속되는 PC 에서 (로봇 곁에서 사람이 실행):
```
MODE=pick      bash tools/limo_plate_flow/test_bt_plate_flow.sh   # 도킹한 채로 스캔 → 집기 (바퀴 안 움직임)
MODE=flowpick  bash tools/limo_plate_flow/test_bt_plate_flow.sh   # 도킹 → 스캔 → 집기
MODE=flow      bash tools/limo_plate_flow/test_bt_plate_flow.sh   # 도킹 → 스캔 → 집기 → 식탁 → 놓기
```
- `PRECHECK_ONLY=1` 은 점검만 한다 (팔·바퀴·설정을 안 바꾼다).
- 다른 BT (팀 전체 시나리오 등) 가 이미 돌고 있으면 시작하지 않는다. 끄고 하려면 `TAKEOVER=1`. 로봇이 움직이는 중이면 이것으로도 시작하지 않는다.
- `flow`, `flowpick` 은 위치 추정이 정상이고 식기함에서 1 m 넘게 떨어져 있을 때만 시작한다.
- `HOME_FIX=1` 은 로봇이 홈에 놓여 있다고 사람이 확인했을 때만, 홈 좌표를 위치 추정에 넣고 시작한다.
- Ctrl-C 로 멈추면 BT 를 끄고 `ik_place.json` 을 지운다. 팔은 그 자세·그리퍼를 유지한 채 멈춘다.

## 12/11 실물 시험 결과 (확인한 사실)
- 18:18 `flow` 시작. 식기함 대기 자리로 가다 두 번 제자리걸음(남은 0.41 m 에서 12초 동안 5 cm 도 못 줄임)으로 멈췄고, 세 번째에 목표 0.10 m 로 도착 처리됐다.
- 식기함 도킹 성공 (`주차 완료: holder_s1`, 라이다 확인 6번 만에).
- 스캔 성공 (접시, 확신도 0.90). 집기 52초, `집음: plate`. 판정은 그리퍼 값뿐이라 **실제로 쥐었는지는 BT 가 모른다.** 그리퍼 값은 −0.055 였다.
- 식탁 이동 실패: 식기함에서 0.46 m 빠지기는 한 번 막혔다가 재시도로 성공했다. 식탁 대기 자리 `(5.32, 3.13)` 로 가던 중 "대기 자리가 뒤 −101°" 로 한 번 방향을 다시 잡았고, 0.58 m 를 남기고 12초 제자리걸음 → `StationFailed` → 작업 포기. 식탁 도킹과 IK 놓기는 시작하지 못했다.
- 18:26 이후 팔을 시작 자세로 되돌리고 집기까지만 하는 `flowpick` 을 준비했다. 위치 추정을 다시 맞추는 데 시간이 걸려 실물에서는 다시 돌리지 못했다.

## 막힌 곳 (사실과 추측을 나눠서)
**식탁 이동 실패**
- 사실: 위치 추정이 라이다로 본 식탁을 지도의 식탁 1 과 맞추려다 "너무 멀다 (`match_far`)" 로 거절했다. 어긋남은 1.8 m, 2.2 m, 4.1 m 로 읽혔다. (한 번 읽은 값들이다.)
- 추측: 가구 지도(`~/.config/ts_demo/map.yaml`)의 식탁 1 위치 `(4.50, 2.38)` 가 실제 식탁과 다르다. 그러면 식탁 대기 자리도 엉뚱한 곳이다. 팔을 뻗은 자세가 라이다에 걸렸을 가능성도 완전히 없애지는 못했다.
- 확인 필요: 실제 식탁 위치와 `map.yaml` 의 식탁 1 비교.

**홈 표시 위치와 지도의 홈 좌표가 어긋남**
- 사실: 로봇을 홈 표시 위치에 놓았는데 라이다상 식기함이 `home_in_map (−0.395, 0.86)` 기준 예상보다 약 0.4 m 가까웠다. 홈 좌표를 넣어도 위치 추정이 `lost` 로 남았다.
- 라이다로 계산한 `(−0.03, 1.20, 8°)` 를 넣자 `lost=false`, 가구 기준 2 cm 보정이 나왔다.
- 확인 필요: 홈 표시 위치와 `home_in_map` 중 어느 쪽이 맞는지.

**그 밖에**
- 위치 추정의 `lost` 가 자주 걸린다. 정지해 있어도 지도상 위치가 조금씩 움직이는 것이 보였다 (5.13 → 5.15 → 5.22).
- 17:40~18:15 에 LIMO 접속이 매우 불안정했다 (ssh 한 번에 40초, ping 손실). 시험 전에 접속 속도를 본다.

## 물건별 상태
| 물건 | 주문 이름 | 상태 |
|---|---|---|
| 접시 | `접시`, `plate` | 오늘 집기까지 성공. 쥠 판정 없음 |
| 컵 | `컵`, `cup` | 12/05 집기·놓기 실물 통과 기록 (오늘 변경 전). 그리퍼 쥠 판정이 남아 있어 빈손이면 열고 접고 실패로 돌려줌 |
| 젓가락 | `젓가락`, `chopsticks` | 실물 시험은 11/30 첫 시험뿐. 쥠 판정 불가 |
| 수저 | `수저`, `숟가락` | 실행기에 올라간 모델은 젓가락·컵·접시뿐이라 숟가락은 실패할 것 (돌려 보지는 않음) |

- 컵·젓가락·접시 모두 IK 놓기 대상으로 플래그를 켰지만, 쥔 자세(keep_pose)에서 IK 놓기를 시작하는 것은 접시로도 아직 확인하지 못했다.
- 여러 물건을 한 주문으로 연속 실행한 적은 없다.

## LIMO 에 바꿔 둔 것 (되돌리는 법)
- **실행기가 `ACT_CAM_HELD=0` 환경으로 떠 있다.** 새 흐름에서는 `keep_pose` 가 같은 효과라 필요 없다. 되돌리려면 실행기 프로세스(`physical_ai_server` 안 `ts_act_runner.py`)를 PID 로 끄고 `docker exec -d physical_ai_server sh /workspace/ts_act/ts_act_up.sh` 로 환경 없이 다시 켠다 (모델 올리느라 약 2분).
- **위치 추정의 벽 맞춤(follow)이 꺼져 있다.** `~/ts_demo/config/demo_runner.yaml` 끝에 `localizer: follow: {enabled: false}` 를 붙였다. 백업은 `~/ts_backup/demo_runner_1211_before_nowall.yaml`. 되돌리려면 백업으로 복원하고 위치 추정을 껐다 켠다. 팀장이 오늘 넣은 기능을 내가 시험 때문에 꺼 둔 것이니 팀 확인이 필요하다.
- 위치 추정에 `/initialpose` 를 여러 번 넣었다 (17시대 홈 좌표 한 번, 18:29 홈 좌표, 18:31 라이다 계산값 `(−0.03, 1.20, 8°)`).
- 시험을 시작할 때마다 LIMO 에서 도는 BT 를 껐다. 내가 켠 것이 아닌 BT 도 껐다 (17시대 한 번, 18:18 에 누가 18:08 에 켠 `run_bt_pick_test.sh`). 팀원이 쓰는 중이었을 수 있다. 지금은 BT 가 하나도 안 돈다.
- `holder_scan_pick_test.xml` 은 내가 만든 파일이라 고쳤다 (백업 `~/ts_backup/holder_scan_pick_test.xml.bak_1211_1802`).
- 새로 만든 LIMO 파일: 위 XML 3개, `config_plate_flow*.yaml`, `config_holder_scan_pick_test.yaml`, `config_holder_pick_test.yaml`, `holder_pick_test.xml`, `run_bt_pick_test.sh`, `run_bt_plate_flow.sh`. `holder_pick_test.xml` 과 `run_bt_pick_test.sh` 는 한 번도 돌려 보지 않았다.

## 다음에 정할 것
1. 식탁 위치: `map.yaml` 의 식탁 1 을 실제에 맞출지. 팀장이 맞춘 가구 지도를 건드리는 일이라 팀 확인이 필요하다.
2. 홈 표시 위치와 `home_in_map` 불일치.
3. 반대편 옆면 찾기(`pick_side`)를 이 흐름에 붙일지.
4. 컵·젓가락도 "집기까지만" 부터 시험할지.
