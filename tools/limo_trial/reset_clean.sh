#!/bin/bash
# 시험 사이 원위치 (11/27): 그리퍼 열기 → 접힌 자세 → 데몬만 다시 켜서 '쥔 상태 (maybe_holding)' 표시를 지운다.
# 이유: 쥔 채 끝난 시험 뒤에는 G 0.60 으로 열어도 표시가 안 풀려서, 다음 스캔이 팔을 전체 보기 자세로 올린 뒤 데몬이 "쥔 채라 접지 않고 유지" 로 접기를 거부해
#      팔이 뻗은 채 남았다 (11/27). 데몬을 다시 켜면 표시가 초기화된다. 드라이버·BT·다른 서비스는 건드리지 않고, BT 잠금 검사만 비운 설정을 유지한다.
set -u
D=$HOME/limo_run
$D/reset.sh 2>&1 | tail -4
tailscale ssh wego@100.74.196.60 'docker exec open_manipulator bash -c "export ARMD_LOCK_NAME_PREFIXES= ARMD_LOCK_NODES= ARMD_LOCK_PROCS=; bash /root/ts_sim/scripts/arm_daemon.sh stop 2>&1 | tail -1; sleep 1; bash /root/ts_sim/scripts/arm_daemon.sh start 2>&1 | tail -1"; sleep 6; docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py --json status 2>&1 | python3 -c "
import sys,json
L=[l for l in sys.stdin.read().splitlines() if l.startswith(\"{\")]
if not L: print(\"!! 데몬 응답 없음\"); sys.exit(1)
d=json.loads(L[-1]);a=d[\"alarm\"]
ok = (not d.get(\"locked\")) and a[\"state\"]==\"ok\" and abs(d[\"q\"][1]+0.78)<0.25 and d[\"g\"]>0.55
print(\"데몬 재시작 후 q\",[round(v,2) for v in d[\"q\"]],\"g\",round(d[\"g\"],3),\"locked\",d.get(\"locked\"),\"alarm\",a[\"state\"],\"temp\",a.get(\"temp_max_c\"),\"=>\",\"준비 OK\" if ok else \"!! 준비 안 됨\")
sys.exit(0 if ok else 1)"'
