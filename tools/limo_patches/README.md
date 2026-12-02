# LIMO 에만 올려 둔 패치 (저장소 사본에는 합치지 않은 것)

저장소의 `ts_webots_sim/scripts/object_markers.py` 는 11/19 판이라 LIMO 컨테이너에 올라가 있는 것 (11/24 "scan 옆면 보기" 기능 포함) 보다 오래됐다. 그래서 LIMO 파일을 통째로 저장소에 넣지 않고 (검토하지 않은 변경이 같이 들어옴),
12/02 에 고친 부분만 패치로 남긴다.

| 파일 | 내용 |
|---|---|
| `object_markers_plate_in_cup_20261202.patch` | 접시 검출기가 엎은 컵의 평평한 윗면을 접시 (신뢰도 0.59, 기준 0.5) 로 잡아 같은 사진에서 컵 1·접시 2 가 나오고 컵이 목록에서 빠지던 문제 (12/02 한 시간 사이 스캔 4번 실패). 접시 상자의 80% 이상이 방금 (20 s 안) 찍은 컵 상자 안에 들어 있으면 그 접시 상자를 버린다. |

적용 대상은 **LIMO 의 `physical_ai_server:/root/ts_vision/scripts/object_markers.py` (md5 3e4cfa1b…)** 이다. 적용한 뒤 `wrist_vision_node` 만 다시 켠다 (`wrist_vision.sh stop` → `WV_DEV=/dev/video2 RB_DOMAIN=53 wrist_vision.sh start`). `deploy_wrist_vision.sh` 는 쓰지 말 것: 저장소의 오래된 파일로 LIMO 파일을 덮어쓴다.
환경 변수 `WV_PLATE_IN_CUP` (기본 0.8), `WV_CUP_PX_WINDOW` (기본 20 s) 로 조절한다.
**확인 못 한 것:** 패치를 올린 뒤 스캔이 컵을 찾은 것은 맞지만, 그 스캔에서는 가짜 접시 상자가 아예 안 나와서 이 규칙이 실제로 걸러낸 것인지는 보지 못했다.
