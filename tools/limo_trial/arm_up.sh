#!/bin/bash
# 팔 켜기 절차 (사람 허락 뒤에만, 직접 실행하지 말고 단계별로 확인하며). 11/26 에 쓴 명령을 모아 둔 것.
# 1) 팔 쪽 켜기 (드라이버·데몬·rosbridge 9092·손목 노드). 이미 켜진 것은 건너뜀. 팔은 켜지기만 하고 움직이지 않음:
#      tailscale ssh wego@100.74.196.60 'bash ~/ts_sim/scripts/limo_boot.sh arm'
# 2) 데몬이 잠겨 있으면 이유 확인 (BT /space_bt_bridge, /ts/pick_object..., physical_ai_server 의 /leader/joint_trajectory):
#      tailscale ssh wego@100.74.196.60 'docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py --json status'
# 3) 잠금 해제 방법 (팀 허락 필요):
#    a) BT 를 끈다: ts_apps 컨테이너의 main.py 를 kill -INT (pid 는 /tmp/ts_bt.pid), 이어서 mock_servers.py 를 kill -INT. 잠금 표시가 풀리는 데 약 1분.
#       physical_ai_server 서비스: docker exec physical_ai_server /package/admin/s6/command/s6-svc -d /run/service/physical_ai_server
#    b) BT 를 건드리지 말라고 하면 (팀 허락): 데몬의 BT 잠금 검사만 비우고 다시 켠다 (재부팅하면 원래대로):
#       docker exec open_manipulator bash -c "export ARMD_LOCK_NAME_PREFIXES= ARMD_LOCK_NODES= ARMD_LOCK_PROCS=; bash /root/ts_sim/scripts/arm_daemon.sh stop; sleep 1; bash /root/ts_sim/scripts/arm_daemon.sh start"
#       (팔 명령 토픽의 다른 퍼블리셔 검사는 그대로 남는다)
# 4) 그리퍼 열고 접힌 자세로 올리기: reset.sh (재부팅 직후 팔은 받침 자세 [0,-2,1.7,1.4,0] 라서 reset.sh 의 첫 단계가 먼저 올림)
# 5) 워밍업 스캔 (첫 스캔은 모델 로딩으로 느림): approach_item.py --kind cup --rule leftmost --dry-select
# 끌 때: bash ~/ts_sim/scripts/arm_safe_stop.sh --kill   (팔을 받쳐 둔 채. 내려놓기 자세로 천천히 내린 뒤 끔)
echo "이 파일은 명령 모음입니다. 위 주석의 명령을 단계별로 실행하세요."
