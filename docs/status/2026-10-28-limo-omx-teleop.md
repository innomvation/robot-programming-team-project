# 2026-10-28 — LIMO 접속 + OMX 텔레오퍼레이션 (권혁신)

> 같은 날 다른 작업(ts_sim, OMX 시뮬 설치)은 `docs/status/2026-10-28.md`(feature/omx-sim-setup) 참고. 충돌을 피하려고 파일을 나눴다.

## 한 일
- **LIMO 버전 확인 (읽기만)**: Jetson Orin Nano 8GB, JetPack 36.4.7, Ubuntu 22.04.5, **ROS 2 Humble**. `wego_ws` 주요 패키지: wego 1.0.4, limo_base 0.0.1, ydlidar_ros2_driver 1.0.1, orbbec_camera 1.5.8, navigation2 1.1.19, robot_localization 3.6.0
- **원격 접속**: 노트북·데스크탑·LIMO 를 Tailscale(팀장 계정)로 연결, 셋 다 일반 SSH + 키 접속 (Tailscale SSH 는 끔). LIMO 는 인터넷이 있을 때만 Tailscale 로 보임
- **OMX 텔레오퍼레이션 성공**: LIMO 에 리더·팔로워 USB 연결 → Docker 컨테이너 → `omx_ai.launch.py`. 몸통·손목·그리퍼 정확히 따라감
- **그리퍼 끝까지 안 닫히는 문제 해결**: 리더 gripper offset `-0.15`
- **과부하(0x20) 원인 파악·해결**: 리더 자세가 팔로워 한계를 넘는 상태로 오래 두면 어깨·팔꿈치 과부하. 원격 재부팅 스크립트로 해제
- 자세한 내용: `docs/setup/limo_omx_teleop.md`

## 막힌 것 / 확인 필요
- 리더를 내려놓으면 팔로워가 한계 자세(부하 최대)가 됨 → 쉴 때 꺼야 함. 자동으로 범위 안으로 자르는 방법은 확인 필요
- LIMO 에 바꾼 것(포트 설정, offset, Docker 컨테이너, Tailscale)은 반납·점검 전에 정리 필요
- 젯슨에 조별 워크스페이스 만들어도 되는지 → 11/5 교수님 미팅

## 다음
- 텔레오퍼레이션으로 수저통·젓가락 잡기 연습 → 모방학습(ACT) 녹화 준비 (Sprint 02 후보)
