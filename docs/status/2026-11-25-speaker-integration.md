# 11/25 스피커 실제 Jazzy→Humble 연결 점검

- 실제 LIMO의 `ts_apps`(Jazzy)와 최신 `ts_voice_live`(Humble) 사이 `/ts/say` 전달을 시험했다. 처음에는 발행 측 구독자 수가 보여도 최신 노드에 문장이 오지 않았다.
- 기존 Jazzy 음성 프로세스는 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`였다. 이 로봇의 기존 `/home/wego/limo_jazzy/docker/fastdds_localhost_udp.xml`을 새 음성 노드와 시험 발행기 양쪽에 지정하고 발견 범위 환경변수를 제거했다. 다른 기존 프로세스와 컨테이너는 변경하지 않았다.
- 내가 시작했던 `wego` 소유 `ts_voice_live`만 SIGINT로 종료 후 다시 실행했다. 기존 root 음성 노드는 그대로 두었다.
- 실제 Jazzy 컨테이너에서 `/ts/say`로 보낸 `2번 테이블 세팅을 시작합니다.`에 대해 최신 Humble 노드에 재생 완료 로그가 남았다. 이것은 배포판 간 토픽 연결 확인이며 실제 주문 전체 흐름 시험은 아니다.
- 현재 현장에는 PR #45 BT 대신 `/home/wego/ts_demo/scripts/demo_runner.py`가 있고 실행 중인 전체 주문 실행기는 없었다. 진행 기록은 `/ts/demo/status` JSON이므로 기존 `/ts/status` 문자열 어댑터와 형식이 다르다. 현장 진행 안내는 이 형식에 대한 추가 어댑터/검증이 필요하다.
- 실제 주문 시험은 컵·식탁 준비 및 다른 팀원 로봇 사용 여부를 사용자에게 확인 요청했다. 아직 실제 주문·팔·주행 명령은 보내지 않았다.

따라서 4번은 **배포판 간 기본 음성 토픽 전달 확인**, 실제 실행기의 진행 상태 연결과 실제 주문 전체 흐름은 아직 미완료다. 이 점검 중 Fast DDS 발견 경고(`sequence size exceeds remaining buffer`)도 발생했으므로 구독자 수만으로 성공으로 판단하지 않고 실제 수신 로그를 확인했다.
