#!/bin/bash
# 12/03 되돌리기: LIMO physical_ai_server 컨테이너의 act_try·cup_refine·stick_refine·ts_act_runner 를 *.bak_1203 (오늘 올리기 전) 으로 되돌리고,
# ACT 실행기를 환경 변수 없이 (= 예전 동작: 쥔 뒤 운반 자세로 들어 올림) 다시 켠다. 팀원의 브리지·BT·설정은 건드린 적 없음.
# 로컬 백업 사본: ~/limo_run/backup_drive_1203/ (act_try.py.limo_1128 등)
set -e
LIMO=wego@100.74.196.60
tailscale ssh $LIMO 'docker exec physical_ai_server bash -c "
cd /root/ts_vision/scripts && for f in act_try cup_refine stick_refine; do cp -p \$f.py.bak_1203 \$f.py && echo 복원 \$f.py; done
cp -p /workspace/ts_act/ts_act_runner.py.bak_1203 /workspace/ts_act/ts_act_runner.py && echo 복원 ts_act_runner.py
kill \$(cat /workspace/ts_act/runner.pid) 2>/dev/null; sleep 3"
docker exec -d physical_ai_server sh /workspace/ts_act/ts_act_up.sh; echo "실행기 다시 켬 (환경 변수 없음)"'
sleep 25
tailscale ssh $LIMO 'docker exec physical_ai_server curl -s -m 5 http://127.0.0.1:8765/health; echo'
