#!/bin/bash
# 12/03 되돌리기: LIMO physical_ai_server 컨테이너의 act_try·cup_refine·stick_refine·ts_act_runner 를 *.bak_1203 (오늘 올리기 전) 으로 되돌리고,
# ACT 실행기를 환경 변수 없이 (= 예전 동작: 쥔 뒤 운반 자세로 들어 올림) 다시 켠다. 팀원의 브리지·BT·설정은 건드린 적 없음.
# 로컬 백업 사본: ~/limo_run/backup_drive_1203/ (act_try.py.limo_1128 등)
#
# !! 12/04 이후 쓰지 말 것 !!
# *.bak_1203 은 11/30 판이다. 지금 LIMO 실행기는 12/04 팀원 수정 (모델 시작 자세 검사 start_check, 접시 쥠 카메라 확인) 이 들어 있어서,
# 이 스크립트를 돌리면 그 수정과 12/03 /place·쥔 자세 기록, 12/02 컵 보정 설정이 모두 사라진다. 시연판 스냅샷과도 달라진다.
# 정말 되돌려야 하면 팀과 상의한 뒤 FORCE=1 을 붙여서 돌린다.
if [ "${FORCE:-0}" != "1" ]; then
    echo "중단: 이 스크립트는 LIMO 실행기를 11/30 판으로 되돌려 12/04 팀원 수정이 사라진다. 쓰려면 FORCE=1 bash $0 (팀과 상의 뒤)" >&2
    exit 1
fi
set -e
LIMO=wego@100.74.196.60
tailscale ssh $LIMO 'docker exec physical_ai_server bash -c "
cd /root/ts_vision/scripts && for f in act_try cup_refine stick_refine; do cp -p \$f.py.bak_1203 \$f.py && echo 복원 \$f.py; done
cp -p /workspace/ts_act/ts_act_runner.py.bak_1203 /workspace/ts_act/ts_act_runner.py && echo 복원 ts_act_runner.py
kill \$(cat /workspace/ts_act/runner.pid) 2>/dev/null; sleep 3"
docker exec -d physical_ai_server sh /workspace/ts_act/ts_act_up.sh; echo "실행기 다시 켬 (환경 변수 없음)"'
sleep 25
tailscale ssh $LIMO 'docker exec physical_ai_server curl -s -m 5 http://127.0.0.1:8765/health; echo'
