# table_setting_ws

기말 프로젝트(자리 세팅 로봇)의 ROS 2 워크스페이스. **로봇 안의 `wego_ws`는 수정하지 않고,** 우리 코드는 여기서 만든다.
설계 기준은 [`../docs/design/overview.md`](../docs/design/overview.md).

```
table_setting_ws/
├── datasets/             # YOLO 학습용 식기 사진·라벨
├── docs/
│   ├── test_logs/        # 테스트 결과 (시도·성공·실패 원인)
│   └── media/            # 시연 영상·사진
└── src/
    ├── ts_bringup/       # launch 파일 (전체 실행)
    ├── ts_perception/    # 식탁·자리 계산(+보험 마커) + YOLO(식기) 인식
    ├── ts_navigation/    # 자리별 베이스 위치 계산, Nav2 연동, 식기함 앞 ArUco 자리 맞추기(scripts/aruco_align.py)
    ├── ts_manipulation/  # MoveIt 파지·배치
    ├── ts_task_manager/  # Behavior Tree
    └── ts_interfaces/    # 커스텀 msg / srv / action
```

지금은 빈 뼈대(`.gitkeep`)다. 패키지는 담당자가 `dev`에서 브랜치를 만들어 채운다.
