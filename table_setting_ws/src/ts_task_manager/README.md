# ts_task_manager — 자리 세팅 Behavior Tree

주문("1번 테이블 2자리")을 받아 **물건 × 자리** 작업을 하나씩 처리하는 BT(Behavior Tree, 작업 순서를 나무 모양으로 묶는 방법)다. 프레임워크는 py_bt_ros(ADR-5)를 쓴다.
BT는 순서와 실패 처리만 맡는다. 실제 이동·찾기·집기·놓기는 각 담당자가 만드는 **ROS 액션/서비스 서버**가 한다. 그래서 서버 이름과 메시지 형식(아래 "인터페이스")만 맞추면, 각자 따로 만들어도 BT에 바로 붙는다.

지금은 진짜 서버가 없다. 그래서 `scripts/mock_servers.py`(가짜 서버)로 전체 흐름만 확인했다 (11/9).

## 흐름

```
주문 받기 (/ts/order)
└─ 작업(물건 × 자리)마다, 우선순위 순서 (접시 → 컵 → 수저):
   배터리 확인
   [이미 들고 있지 않으면] 식기함 앞으로 이동(Nav2) → 마지막 맞추기 → 찾기 → 집기 (실패하면 팔 천천히 접기)
   자리 앞으로 이동(Nav2) → 마지막 맞추기 → 놓기 (실패하면 팔 천천히 접기)
   실패하면 한 번 더 (max_attempts=2), 그래도 안 되면 기록하고 다음 작업
완료 확인 → 빠진 것만 한 번 더
팔 접기 → 홈 복귀 → 결과 한 줄 (MISSION_DONE …) → 다음 주문 대기
```

- 트리: `scenarios/table_setting/table_setting.xml`(전체), `set_one_item.xml`(작업 하나)
- 노드 코드: `scenarios/table_setting/bt_nodes.py`
- 설정: `scenarios/table_setting/config.yaml`(물건 목록, 시간 제한, 서버 이름), `config/places.yaml`(지도 위 위치)

실패 처리 규칙 (가장 중요한 평가 요소가 "안 멈추고 끝까지"라서):
- 작업 하나가 실패해도 전체를 멈추지 않는다. 다시 시도하고, 그래도 안 되면 건너뛴다.
- 컵을 든 채 실패하면(예: 자리로 가다 Nav2 실패) 다시 할 때 식기함으로 돌아가지 않고 바로 자리로 간다.
- 든 채로 포기해야 하면 남은 작업을 멈추고 홈으로 간다. 이때는 사람이 확인해야 한다.
- 집기·놓기가 실패하면 팔을 편 채 두지 않고 천천히 접는다. 편 채로 두면 어깨 ID12가 과부하로 꺼진다.
- 서버가 5초 안에 안 뜨거나 시간 제한을 넘기면 그 단계는 실패로 처리한다. 시간 제한을 넘기면 액션도 cancel 한다.
- 배터리가 `battery_min_v` 아래면 남은 작업을 멈추고 홈으로 간다.

## 인터페이스 (담당자가 맞출 것)

메시지 정의는 `ts_interfaces/`에 있고, 파일 안 주석이 약속 내용이다.

| 이름 | 종류 | 담당 | 하는 일 |
|---|---|---|---|
| `/navigate_to_pose` | 액션 `nav2_msgs/NavigateToPose` | 권혁신 | Nav2 목표점 이동 |
| `/ts/align_to_station` | 액션 `ts_interfaces/AlignToStation` | 권혁신 | 도착 뒤 받침·식탁과의 거리·각도 맞추기 |
| `/ts/find_object` | 액션 `ts_interfaces/FindObject` | 김정후 | 목표 식기 찾기 (YOLO + 깊이) |
| `/ts/pick_object` | 액션 `ts_interfaces/PickObject` | 김정후 (정책: 송우주 컵·접시, 유하민 수저) | 집어 들고 이동 자세로 끝내기 |
| `/ts/place_object` | 액션 `ts_interfaces/PlaceObject` | 김정후 | 자리에 놓고 팔 접기. 실패해도 그리퍼는 벌린다 |
| `/ts/fold_arm` | 서비스 `std_srvs/Trigger` | 김정후 | 팔을 천천히 이동 자세로 접기 (실패 복구용) |
| `/ts/check_setting` | 서비스 `ts_interfaces/CheckSetting` | 김정후 | 자리에 빠진 물건 알려 주기 |
| `/ts/order` | 토픽 `std_msgs/String` | 권혁신 | 주문 ("1 2" = 1번 테이블 2자리) |
| `/ts/status` | 토픽 `std_msgs/String` | 권혁신 | 진행 상황 한 줄 (발표 화면용) |

모든 액션 서버가 지켜야 할 것: **cancel이 오면 그 자리에서 멈추고 현재 자세를 유지한다.** BT는 시간 제한을 넘기거나 상위 단계가 실패하면 cancel 한다.

## 실행

```bash
# 1. 인터페이스 빌드 (처음 한 번, 그리고 .action/.srv 를 고쳤을 때)
cd table_setting_ws && colcon build --packages-select ts_interfaces

# 2. 가짜 서버로 전체 흐름 시험 (주문 1번 테이블 2자리, 약 15초)
src/ts_task_manager/scripts/test_mock.sh 1 2
#    실패 섞기:  MOCK_FAIL=nav:0.1,find:0.3,pick:0.3,place:0.15 MOCK_SEED=3 TS_ITEMS=plate,cup,spoon src/ts_task_manager/scripts/test_mock.sh 1 2
#    빠진 물건:  MOCK_LOSE=cup@table1_seat2 …

# 3. 따로 띄우기 (진짜 서버를 하나씩 붙일 때)
python3 src/ts_task_manager/scripts/mock_servers.py      # MOCK_ONLY=find,pick 처럼 아직 없는 것만 가짜로
src/ts_task_manager/scripts/run_bt.sh                     # ~/py_bt_ros 필요 (PY_BT_ROS 로 다른 위치 지정)
python3 src/ts_task_manager/scripts/order.py 1 2          # 주문
ros2 topic echo /ts/status                                # 진행 상황
```

11/9 가짜 서버 시험 결과:
- 성공 경로: 1번 테이블 2자리, 컵 → 2개 성공, 11초 (MOCK_TIME 0.15).
- 실패 섞기 (물건 3종 × 2자리, 단계별 실패 10~35%, 컵 하나 빠짐): 작업 7개 중 6개 성공, 1개 포기. BT는 멈추지 않고 홈까지 갔다.
- 맞추기·완료 확인 서버가 없을 때: 5초 뒤 실패·건너뜀 처리하고 끝까지 갔다.
- 집기 시간 초과: cancel 하고 다시 시도했다.

## 아직 정해야 할 것 (확인 필요)

- **집기·놓기 정책 나누기:** ACT는 작업 문장을 입력으로 받지 않는다. 그래서 정책 하나로 "집기"와 "놓기"를 따로 부를 수 없다. 정책 2개(집기: 접은 자세 → 집어 들기 → 이동 자세 / 놓기: 이동 자세 → 놓기 → 접기)로 나누고 시범도 따로 찍는 안을 추천한다 (PPO 세션 11/9 답변).
- **"컵 든 이동 자세"를 먼저 정해야 한다.** 집기 시범의 끝과 놓기 시범의 시작이 이 자세다. 팔을 몸 쪽으로 접어 흔들림과 ID12 부하를 줄인다.
- **집기 성공 판정:** 지금 ACT 실행기는 시간이 다 되면 끝날 뿐 성공을 판단하지 않는다. 시범 관찰로 제안된 기준은 "그리퍼 명령은 닫힘인데 실제 각도가 0.30~0.50에서 0.5초 이상 멈춤 = 쥠, 0.8 이상 = 빈손"이다.
- **데스크탑 ↔ LIMO ROS 연결:** BT는 데스크탑(Jazzy)에서 돈다. 반면 팔 토픽은 LIMO 컨테이너 안(zenoh)에 있고, LIMO 본체는 Humble에 `ROS_LOCALHOST_ONLY=1`이다. 그래서 BT가 LIMO 쪽 서버를 부를 수 있는지 아직 확인하지 않았다. 집기 서버를 LIMO 컨테이너에 두고 정책 계산만 데스크탑에 묻는 안이 현실적이다.
- **마지막 맞추기가 필요한 이유:** 모방학습 정책은 시범과 같은 위치(±2~3 cm, 같은 방향)에서만 믿을 수 있다. 반면 Nav2 정밀도는 5~10 cm다. 맞추기 방법(라이다로 받침까지 거리·각도)은 권혁신이 정한다. 서버가 생기기 전에는 `use_align: false`로 둔다.
- **위치 숫자:** `config/places.yaml`은 가짜 값이다. 실물 식당 지도를 만든 뒤, LIMO를 각 위치에 세워 두고 `/amcl_pose`를 읽어 채운다.
- **배터리 토픽:** LIMO가 전압을 어떤 토픽으로 내보내는지 확인해야 한다. LIMO는 9.4 V에서 경고음을 내고 꺼진다.
- **BT 노드 이름:** 김정후 3-1 BT 구조 조사와 맞춘다. 지금 이름은 가칭이다.
- 맵 갱신(시나리오 1단계)과 사람 지나가면 멈춤(3-1단계)은 BT가 아니라 Nav2 쪽에서 처리한다.
