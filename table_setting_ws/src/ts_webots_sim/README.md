# ts_webots_sim — Webots LIMO + OMX-F (시험 단계, WIP)

Webots LIMO(Jazzy 포팅본) 위에 OMX-F 팔을 단 시뮬. 2026-10-29 가능성 시험 결과를 옮겨 둔 것이다.

## 확인된 것 (데스크탑, Jazzy, 화면 없이 실행)
- `urdf2webots 2025.0.0`으로 OMX-F URDF → PROTO 변환 (`protos/OmxF_raw_urdf2webots.proto`가 원본 출력)
- LIMO PROTO 사본(`protos/LimoOmx.proto`)의 본체 위 장착 칸에 팔(`protos/OmxFArm.proto`)을 붙여 로드 성공
- `webots_ros2_control` 컨트롤러 4개 active: joint_state_broadcaster, diffdrive, arm_controller, gripper_controller
- 팔 관절 [0.6, -0.4, 0.4, 0.3, 0] 도달, 그리퍼 0.5 → 0 동작

## 바꾼 값
- 변환 결과의 모터 `maxTorque 1000` → 팔 5 Nm, 그리퍼 0.3 Nm (물리 폭주 방지)
- 월드 `basicTimeStep` 10 → 4
- robot_state_publisher 추가 + `set_robot_state_publisher: True` (controller_manager가 robot_description을 기다리며 멈추던 문제)

## 남은 문제 (TODO)
- [ ] **바퀴 헛돔:** `/diffdrive_controller/cmd_vel` 0.2 m/s × 3초 → 바퀴 약 53 rad 회전, `/odom` x 0.018 m
- [ ] **메시 경로가 이 PC의 절대경로** (`/home/hyeokshin-kwon/...`) → 상대경로 또는 패키지 경로로 바꿔야 팀원이 쓸 수 있음
- [ ] 팔 장착 위치·높이 실측 (지금 0.06 m 추정)
- [ ] 그리퍼 컨트롤러를 OMX 공식과 같은 GripperActionController로 (지금 ForwardCommandController), mimic 처리
- [ ] MoveIt 연결 (컨트롤러 이름이 OMX 공식과 같아 재사용 가능성 높음)
- [ ] 젓가락 집기용 그리퍼 힘·마찰, 메시 경량화

아직 colcon 패키지가 아니다 (`package.xml` 없음). 정리되면 패키지로 만든다.
