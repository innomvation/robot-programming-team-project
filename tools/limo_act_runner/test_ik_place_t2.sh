#!/bin/bash
# T2 (12/03): LIMO 안에서 BT 없이 "접시 집기 → 운반 자세 → IK 놓기" 를 실행기 HTTP 로 한 번 돌려 본다. 팔이 움직인다. 접시가 식탁 위 팔이 닿는 자리에 있어야 한다.
# 놓는 자리: 팔 축 기준 100°, 0.3064 m = 손끝 x -0.0645 y 0.3018 (오늘 노트북 스크립트로 놓은 자리와 같음).
# 되돌리기: ~/limo_run/restore_drive_1203.sh 는 *.bak_1203 (오늘 처음 올리기 전) 로 되돌린다.
LIMO=wego@100.74.196.60
poll() { for i in $(seq 1 100); do J=$(timeout 30 tailscale ssh $LIMO "docker exec physical_ai_server curl -s -m 5 'http://127.0.0.1:8765/job?id=$1'" 2>/dev/null | grep -v setlocale); case "$J" in *'"state": "done"'*) break;; esac; sleep 3; done; echo "$J" | cut -c1-520; }
post() { timeout 60 tailscale ssh $LIMO "docker exec physical_ai_server curl -s -m 5 -X POST -H 'Content-Type: application/json' -d '$1' http://127.0.0.1:8765/$2" 2>&1 | grep -v setlocale; }
echo "== T2-1 집기 (접시)"; post '{"id":"t2pick","obj":"plate"}' pick; poll t2pick
echo "== T2-2 IK 놓기 (100°, 0.3064 m)"; post '{"id":"t2place","obj":"plate","x":-0.0645,"y":0.3018,"z_top":0.162}' place; poll t2place
echo "== 팔 상태"; timeout 60 tailscale ssh $LIMO 'docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py --json status 2>/dev/null | python3 -c "
import sys,json
L=[l for l in sys.stdin.read().splitlines() if l.startswith(\"{\")]
d=json.loads(L[-1]);a=d[\"alarm\"];print(\"q\",[round(v,2) for v in d[\"q\"]],\"g\",round(d[\"g\"],3),\"busy\",d[\"busy\"],\"경보\",a[\"state\"])"' 2>&1 | grep -v setlocale
echo "== 실행기 로그 끝"; timeout 60 tailscale ssh $LIMO 'docker exec physical_ai_server grep "\[runner\]" /workspace/ts_act/runner.log | tail -8' 2>&1 | grep -v setlocale | cut -c1-210
