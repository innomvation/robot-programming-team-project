# LIMO OMX 팔의 Cyclo Intelligence 녹화·ACT 학습 준비

**상태(2026-11-12): 실행 절차 정리, 팔로워 상태 변환 노드 작성, LIMO SSH 접속 완료. 팔 실제 구동·Cyclo 설치·시범 녹화·ACT 학습은 미확인.**

11/12 LIMO(`wego@172.20.10.2`)에 SSH로 접속해 **팔 기동 전 상태**를 확인했다. `open_manipulator`, `physical_ai_server`, `physical_ai_manager` 컨테이너는 실행 중이지만 ROS 토픽은 `/parameter_events`, `/rosout`뿐이다. Cyclo UI의 7080 포트는 닫혀 있다. USB 리더·팔로워와 카메라 장치는 보인다. 저장 공간은 **27 GB**여서 공식 요구 사항인 35 GB에 못 미친다. 기존 `open_manipulator`의 팀 수정 파일 5개는 건드리지 않았다. 비공개 저장소를 LIMO에서 직접 clone할 인증이 없어 PR #51의 스크립트와 이 절차를 `/home/wego/omx_cyclo_prep/`에 복사했다. **아직 텔레오퍼레이션·녹화가 가능하다는 의미는 아니다.**

카메라 장치 식별 결과 `/dev/video2`가 USB 2.0 카메라(MJPG 640×480, 30 fps)다. 시험 프레임에는 LIMO 본체가 크게 보였으므로 **최종 식기함과 시범 시작 자세에서 물체가 화면에 들어오는지** 확인한 뒤 녹화한다. `/dev/video0`은 Dabai DC1이다. 카메라 각도·배치가 달라지면 기존 시범과 섞지 않는다.

근거: 사용자가 제공한 Notion 내보내기 「OMX 사용법」(2026-11-12), [ROBOTIS OMX Cyclo 설정](https://docs.robotis.com/docs/systems/omx/imitation_learning/setup/), [녹화](https://docs.robotis.com/docs/systems/omx/imitation_learning/data_recording/), [Data Tools](https://docs.robotis.com/docs/systems/omx/imitation_learning/data_tools/), [학습](https://docs.robotis.com/docs/systems/omx/imitation_learning/model_training/). Notion 문서에서 ✅는 작성자의 PC에서 확인한 내용, 📄는 공식 문서만 참고한 내용이다. **LIMO에서 Cyclo로 녹화·학습이 됐다는 뜻은 아니다.**

## 1. 사용할 경로와 사전 확인

- **LIMO 호스트:** Ubuntu 22.04 / ROS 2 Humble. **OMX 팔 컨테이너:** `open_manipulator` / Jazzy. 리더·팔로워의 시리얼 포트와 11/2 모터 수정 사항은 [기존 실물 절차](limo_omx_teleop.md)를 유지한다. `wego_ws`는 수정하지 않는다.
- 11/12 확인된 리더 USB는 `E2342846503059384C2E3120FF09263F`(`/dev/ttyACM1`), 팔로워 USB는 `8E173F32503059384C2E3120FF0A1723`(`/dev/ttyACM0`)이고, 기존 launch 파일의 포트와 일치한다. 이 장치 번호는 재연결 때 바뀔 수 있으므로 `/dev/serial/by-id/`를 기준으로 확인한다.
- **Cyclo Intelligence:** 새 녹화·검수·변환 UI를 별도 컨테이너로 실행한다. 팀 저장소의 `record_demo.sh`는 이미 확인한 MCAP 녹화 경로이며 **Cyclo Record 버튼과 동시에 실행하지 않는다.** 서로 다른 폴더·토픽·변환 방식을 섞지 않는다.
- 설치 전에 LIMO에서 `docker compose version`, `df -h ~`(**여유 35 GB 이상**), `ss -ltn 'sport = :7080'`, `ls -l /dev/serial/by-id/`, `ls /dev/video*`를 확인한다. GPU는 녹화·변환에는 필요하지 않지만 Cyclo의 **실물 추론**에는 NVIDIA GPU와 컨테이너 런타임이 필요하다. 학습은 별도 CUDA 데스크탑에서 한다.
- 이 절차의 상태 변환 코드는 **PR #51**에 있다. LIMO의 저장소에서 파일이 보이는지 확인하고, 아직 `dev`에 병합되지 않았다면 PR을 받아야 한다. 실물 설정을 위해 기존 `open_manipulator` 파일을 덮어쓰지 않는다.
- 리더 USB, 팔로워 USB와 **팔로워 12 V 전원**을 확인하고 초기 자세를 맞춘다. 팔로워가 바로 움직일 수 있으므로 작업 공간을 비운 뒤 텔레오퍼레이션을 켠다.

## 2. LIMO 연결·Cyclo 실행

기존 `~/open_manipulator`가 있으면 다시 클론하거나 팀의 포트·모터 패치를 덮어쓰지 않는다. 아래 명령은 호스트에서 실행한다. Cyclo의 설치 스크립트는 `--local`로 홈에만 설치하도록 지정한다. **디스크와 Docker Compose가 확인되기 전에는 설치하지 않는다.**

```bash
# 기존 OMX 컨테이너·설정 확인
docker ps --filter name=open_manipulator
git -C ~/open_manipulator status --short --branch

# Cyclo가 아직 없을 때만. URL의 < >는 쓰지 않는다.
curl -fsSL https://raw.githubusercontent.com/ROBOTIS-GIT/cyclo_intelligence/main/install.sh -o /tmp/cyclo_install.sh
bash /tmp/cyclo_install.sh --local

# 기존 설치라면 git status를 확인한 뒤 갱신
# git -C ~/cyclo_intelligence pull --ff-only
# git -C ~/cyclo_intelligence submodule update --init --recursive

# Zenoh 라우터는 하나만 시작한다. 이미 7447 포트가 열려 있으면 중복 실행하지 않는다.
ss -ltn 'sport = :7447'
# 포트가 비어 있고 기존 라우터가 없을 때만 아래 한 줄을 실행한다.
# docker exec -d open_manipulator bash -lc 'source /opt/ros/jazzy/setup.bash; ros2 run rmw_zenoh_cpp rmw_zenohd > /tmp/zenohd.log 2>&1'

cd ~/cyclo_intelligence
./docker/container.sh start
```

Cyclo 설정에서 Zenoh 연결이 이미 되어 있으면 중복으로 추가하지 않는다. 같은 LIMO에서 실행할 때 `transport/shared_memory/enabled=true`를 사용하고, 다른 PC에서 실행할 때는 공식 문서의 `mode="client";connect/endpoints=["tcp/로봇IP:7447"]` 설정을 따른다.

Notion 내보내기에는 컨테이너 시작 뒤 UI가 자동으로 올라온다고 기록되어 있지만, 현재 [ROBOTIS 설정 문서](https://docs.robotis.com/docs/systems/omx/imitation_learning/setup/)는 컨테이너 안에서 `cyclo_intelligence` 실행을 안내한다. **7080 포트가 실제로 열려 있는지 먼저 확인하고**, 열려 있지 않을 때만 컨테이너에 들어가 `cyclo_intelligence`를 실행한다.

## 3. 카메라·팔로워 관절·리더 행동 토픽

1. 기존 [OMX 텔레오퍼레이션 절차](limo_omx_teleop.md)로 `omx_ai.launch.py`를 켠다. 손목 카메라가 실제로 연결된 `/dev/videoN`을 확인한 뒤 `camera_usb_cam.launch.py name:=camera1 video_device:=/dev/videoN`으로 **손목 카메라**를 켠다. 카메라 장치 번호를 `video0`으로 단정하지 않는다.
2. Cyclo의 OMX 기본 설정은 `/camera1/image_raw/compressed`, `/joint_states`, `/leader/joint_trajectory`를 사용한다. LIMO의 `/joint_states`에는 팔 각도를 0으로 내는 다른 발행자가 섞였다는 팀 기록이 있다. 따라서 **Cyclo 기본 상태 토픽을 그대로 학습에 쓰지 않는다.** [팔로워 상태 변환 노드](../../table_setting_ws/src/ts_imitation/scripts/controller_state_to_joint_states.py)는 `/arm_controller/controller_state`의 실제 `feedback.positions`에서 필수 6관절만 골라 `/ts_imitation/arm_joint_states`로 내보낸다. 이 노드는 팔을 움직이지 않는다.

```bash
# PR #51이 포함된 팀 저장소를 LIMO에 받은 뒤, 저장소 루트에서 실행
docker cp table_setting_ws/src/ts_imitation/scripts/controller_state_to_joint_states.py open_manipulator:/tmp/
docker exec -d open_manipulator bash -lc 'source /opt/ros/jazzy/setup.bash; python3 /tmp/controller_state_to_joint_states.py > /tmp/arm_state_bridge.log 2>&1'

# Cyclo 시작 전에 실제 발행과 값 확인 (팔을 살짝 움직여 0 고정이 아닌지 확인)
docker exec open_manipulator bash -lc 'source /opt/ros/jazzy/setup.bash; ros2 topic info /ts_imitation/arm_joint_states'
docker exec open_manipulator bash -lc 'source /opt/ros/jazzy/setup.bash; ros2 topic echo /ts_imitation/arm_joint_states --once'
```

3. LIMO 호스트의 `~/cyclo_intelligence/shared/shared/robot_configs/omx_f_config.yaml`을 백업하고, **`observation.state.arm.topic`만** `/ts_imitation/arm_joint_states`로 바꾼다. `action.arm.topic`의 `/leader/joint_trajectory`는 유지한다. Cyclo가 사용하는 카메라 토픽은 실제 손목 영상과 같아야 한다. 기본 `/camera1/image_raw/compressed`가 보이면 그대로 둔다. 기존 `wrist_cam_pub.py`만 쓴다면 카메라 설정을 `/wrist_cam/image/compressed`로 바꾸고 화면을 확인한다. 카메라 노드 두 개가 동일 장치를 동시에 열지 않는다.
4. 텔레오퍼레이션·카메라·상태 변환 노드가 켜진 **뒤** Cyclo `http://LIMO_IP:7080`에서 `Home → omx_f → Set Robot Type → Record`를 연다. `Topic Monitor`의 카메라·팔로워 상태·리더 명령·`/tf`가 살아 있는지 확인한다. 먼저 페이지를 열어 0 Hz로 남았다면 새로고침한다. 한 토픽이라도 빠지면 녹화하지 않는다.

## 4. 컵·접시 집기 시범

최종 식기함은 검정색 **60 × 40 cm**, 상판 높이 **16 cm**다. LIMO는 60 cm 변과 평행하게 **5 cm** 띄운 테이프 자리에서 대략 세우고, 벽의 ArUco 마커를 **LIMO 본체 카메라**로 읽어 최종 서는 자리를 맞춘다. 물건은 팔 기준 같은 쪽에 둔다. 시범과 시연 배치 사진을 남기고 손목 카메라 각도를 유지한다. 마커·배치가 확정되기 전에는 대량 녹화하지 않는다.

**11/16 오후 정정 공지가 우선이다.** 앞선 "식기함 판 윗면에 50 mm 마커를 붙여 손목 카메라로 읽는다"는 안내는 취소됐다. 팀이 배포한 ArUco `DICT_4X4_50` PDF의 **80 mm** 마커 두 장만 사용한다. **ID 0 = 접시 자리**, **ID 2 = 컵·수저 자리**이고 ID 1은 예비다. LIMO가 각 자리에서 벽을 볼 때 본체 카메라 바로 앞 벽에 렌즈 높이로 평평하게 붙여 화면 가운데에 전체가 보이게 한다. 100% 배율로 인쇄해 검은 네모 한 변 **80 mm**를 재고 흰 테두리를 남긴다. 두 번째 접시는 같은 ID 0을 보되 벽과의 목표 거리만 다르게 맞춘다. 이 거리의 실제 값은 현장 측정 전이므로 임의로 쓰지 않는다. 벽 마커는 손목 카메라 시범 화면에 들어오지 않는 배치다. 한 번 붙인 뒤 옮기지 않고 사진 1장을 남긴다. **마커를 붙인 뒤 찍은 시범과 시연 모두 같은 배치를 유지한다.**

- **컵과 접시는 별도 데이터셋**으로 녹화한다. 예: `cup_pick`, `plate_pick`; 지시문 예: `pick up the paper cup`, `pick up one paper plate`. `pick and place`라고 쓰지 않는다. `Number of SubTasks=0`.
- 한 에피소드: `접은 시작 자세(그리퍼 개방) → 접근 → 리더 그리퍼 끝까지 닫기 → 들기 → 11/13 시범 끝 자세의 중간값 → 1~2초 정지 → Save Episode`. 컵을 포함한 네 물건 모두 같은 닫기 기준을 쓴다. 내려놓거나 빈손으로 접지 않는다. 실패·끊김은 `Discard Episode`하고 원인을 별도 메모한다.
- 물건별 **20개**에서 중간 점검 후, 목표 **50개 성공 시범**이다. 11/16 벽 마커 결정에 따라 LIMO를 일부러 ±2~3 cm 옮겨 찍던 이전 지침은 적용하지 않는다. 매번 같은 마커와 같은 목표 거리로 서고, 컵·접시 위치는 정해진 자리 안에서 ±1~2 cm만 바꾼다. 두 번째 접시의 다른 벽 거리도 측정해 별도로 기록한다. 에피소드별 번호·위치·성공 여부·특이사항과 배치 사진을 남긴다.
- **11/11 끝 자세 각도는 11/16 팀 결정으로 폐기됐다.** PR #45 `arm_provisional.yaml`의 공통 이동 자세는 11/13 시범 84개 끝 자세의 중간값이다. 관절 j1~j5 명령값은 `[0.001, -1.572, 0.686, 1.348, 0.180]` rad, 실제 도달값 중간값은 `[0.001, -1.582, 0.699, 1.450, 0.190]` rad이다. **실물에서 이 자세로 물건을 들고 이동할 수 있는지는 아직 확인하지 않았다.** 집기 정책은 쥐고 드는 데까지 맡고, 그 뒤 통일된 이동 자세로 가는 것은 집기 서버의 정해진 동작이 맡는다(PR #40 ADR-9 13·14번, PR #45). **실물 팔의 한계·간섭·물체 유지 여부를 먼저 확인**한다.

Cyclo 원본은 호스트 `~/cyclo_intelligence/docker/workspace/rosbag2/<데이터셋>/<에피소드>/`에 남는다. 에피소드마다 `*.mcap`, `metadata.yaml`, `episode_info.json`, `videos/`, `camera_info/`가 있는지 확인하고, 원본 전체를 보관한다. 녹화가 영상만 남으면 학습하지 않는다.

## 5. 데이터 검수·변환·학습

1. `Data Tools → Review Episodes`에서 영상과 관절 움직임, 물건을 쥔 끝 자세를 확인한다. 실패·시간이 짧게 끊긴 에피소드는 번호를 기록한 뒤 `Delete Episodes`에서 제외한다. 데이터셋을 여러 번 나눠 찍었다면 같은 물건끼리만 `Merge Rosbag Datasets`한다.
2. `Convert Dataset`에서 **실제 카메라 Hz 이하**의 FPS를 선택한다(30 Hz면 30 또는 15). 학습 PC의 LeRobot 버전에 맞춰 v3.0 또는 v2.1을 선택한다. 최신 LeRobot 학습 환경은 v3.0을 우선 검토한다. 변환 결과는 호스트 `~/cyclo_intelligence/docker/workspace/lerobot/`에 생성된다.
3. 데이터셋과 원본을 CUDA GPU 데스크탑으로 옮긴다. 외부 Hugging Face 업로드는 팀이 공개·비공개 범위와 계정을 정한 뒤 진행한다. 데스크탑에서 데이터셋의 `meta/`, `data/`, `videos/`가 모두 있는지 확인한다. 컵·접시를 별도 ACT 모델로 학습하고 미학습 위치 실물 시험으로 평가한다. **오프라인 손실이나 관절 오차를 실물 집기 성공률로 쓰지 않는다.**

공식 학습 명령 예시는 [ROBOTIS 학습 문서](https://docs.robotis.com/docs/systems/omx/imitation_learning/model_training/)에 있다. 실제 `dataset.repo_id`, `dataset.root`, LeRobot 버전, GPU 및 출력 경로는 데스크탑에서 확인한 뒤 넣는다. 현재 LIMO와 GPU 데스크탑에 접속하지 못해 설치·학습을 실행했다고 기록하지 않는다.

## 완료 판정

- [ ] LIMO SSH 접속, Docker Compose·35 GB·7080 포트·전원·USB 확인
- [ ] 리더 조작 시 팔로워가 따라오고 ID 12 오류가 없음
- [ ] 손목 영상, 6관절 실제 값, 리더 명령이 Cyclo Topic Monitor에 표시됨
- [ ] 컵·접시 각 1개 시험 에피소드의 MCAP·메타데이터·영상 검수 통과
- [ ] 성공 시범 20개 중간 점검 후 물건별 데이터셋 변환 완료
- [ ] CUDA 데스크탑에서 ACT 시험 학습 완료 및 체크포인트 확인
- [ ] 학습에 쓰지 않은 위치에서 실물 반복 성공률 측정
