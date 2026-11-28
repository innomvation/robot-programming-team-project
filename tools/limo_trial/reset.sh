#!/bin/bash
# 시험 뒤 원 자세 복귀: 그리퍼 열기 → 접힌 자세 (두 단계). 사람이 물체를 받친 뒤에 쓴다. (11/26 사용자 규칙: 복귀하면 그리퍼는 열어 둔다)
set -u
tailscale ssh wego@100.74.196.60 'A="docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py"
$A run "G 0.60 2.0" 2>&1 | grep -E "OK|FAIL|거부" | head -1
$A run "A 8.0 [0.0,-1.4,1.5,1.2,0.0]" 2>&1 | grep -E "OK|FAIL|거부" | head -1
$A run "A 6.0 [0.0,-0.7823,0.9971,0.9618,0.0015]" 2>&1 | grep -E "OK|FAIL|거부" | head -1
sleep 1; $A --json status 2>/dev/null | python3 -c "
import sys,json
L=[l for l in sys.stdin.read().splitlines() if l.startswith(\"{\")]
d=json.loads(L[-1]);print(\"복귀 후 q\",[round(v,2) for v in d[\"q\"]],\"g\",round(d[\"g\"],3),\"alarm\",d[\"alarm\"][\"state\"],\"temp\",d[\"alarm\"].get(\"temp_max_c\"))"'
