# table_setting_ws

기말 프로젝트(자리 세팅 로봇)의 ROS 2 워크스페이스(ROS 패키지를 모아 함께 빌드하는 폴더)다. **로봇 안의 `wego_ws`는 수정하지 않고,** 우리 코드는 여기서 만든다.
설계 기준은 [`../docs/design/overview.md`](../docs/design/overview.md).

지금 `dev`에서 ROS 패키지 설정(`package.xml`)까지 갖춘 것은 `ts_bringup` 하나다. 나머지는 스크립트나 README만 있거나, 아직 빈 폴더다. 패키지별 담당·상태는 [저장소 README의 패키지 표](../README.md#패키지-table_setting_wssrc)가 기준이다.

```
table_setting_ws/
├── datasets/             # YOLO 학습용 식기 사진·라벨 (지금은 비어 있음)
├── docs/
│   ├── test_logs/        # 테스트 결과 (지금은 비어 있음)
│   └── media/            # 시연 영상·사진 (지금은 비어 있음)
├── maps/                 # 시뮬 시연 식당 지도 (SLAM 원본, Nav2용)
├── patches/              # 교수님 webots_ros2_limo 등 외부 저장소에 적용하는 패치
└── src/
    ├── ts_bringup/       # Sprint 01 통합 launch (Webots 월드 / Gazebo 팔)
    ├── ts_webots_sim/    # Webots LIMO + OMX-F 통합 시뮬, 실물 모드 스크립트
    ├── ts_imitation/     # ACT 모방학습: 녹화·변환·학습·실물 실행기
    ├── ts_perception/    # YOLO 인식 (지금은 의자·식탁 노드 1개)
    ├── ts_manipulation/  # 실물 OMX 팔 점검·복구 도구 (omx_tools). 집기·놓기 서버는 아직 없음
    ├── ts_navigation/    # Nav2 이동·위치 맞추기 (계획, 아직 빈 폴더)
    ├── ts_task_manager/  # 자리 세팅 Behavior Tree (dev에는 빈 폴더, PR #45에서 작업 중)
    └── ts_interfaces/    # 팀 공용 액션·서비스 정의 (dev에는 빈 폴더, PR #45에서 작업 중)
```

팔 제어: 처음 뼈대에서는 `ts_manipulation`에 MoveIt(로봇팔 경로 계획 도구)을 쓸 계획이었다. 반면 지금 설계에서 집기는 모방학습(ACT) 정책을 집기 액션 서버로 묶고, 팔 계산은 자체 IK(`ts_webots_sim/scripts/omx_ik.py`)를 쓴다. MoveIt은 필요하면 쓴다 (확인 필요, [설계 개요](../docs/design/overview.md) "기술 스택").

## 빌드

워크스페이스 전체를 한 번에 빌드하는 방법은 정리된 문서가 없다 (확인 필요). 지금 문서에 있는 것은 패키지별 명령뿐이다.

- `ts_bringup`: [`src/ts_bringup/README.md`](src/ts_bringup/README.md) "빌드와 source 순서" (`colcon build --packages-select ts_bringup --symlink-install`)
- `ts_interfaces`: PR #45 브랜치의 [BT README](https://github.com/innomvation/robot-programming-team-project/blob/feature/bt-table-setting/table_setting_ws/src/ts_task_manager/README.md)에 `colcon build --packages-select ts_interfaces`가 있다 (아직 `dev`에 없음)
- `ts_webots_sim`, `ts_imitation`, `ts_perception`: colcon 패키지가 아니라 스크립트를 직접 실행한다. 방법은 각 README를 본다
