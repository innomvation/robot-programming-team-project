#!/bin/bash
# 새 BT 접시 흐름 시험 (12/11). 팔이 움직이고 (flow 모드는 바퀴도) → 사람이 로봇 곁에서 터미널로 직접 실행한다:
#   MODE=flowpick bash tools/limo_plate_flow/test_bt_plate_flow.sh   (LIMO 에 접속 가능한 PC, tailscale ssh)
#   MODE=pick (기본)  이미 식기함 옆에 도킹해 있을 때: 스캔 → 물체 탐지 → 집기, 쥔 자세 그대로 끝. 바퀴 안 움직임.
#   MODE=flowpick     flow 와 같은 출발 조건, 도킹 → 스캔 → 집기까지만 (쥔 자세로 끝)
#   MODE=flow         식기함에서 1 m 넘게 떨어져 있을 때: 도킹 → 스캔 → 집기 → 쥔 자세 그대로 식탁 이동·도킹 → IK 놓기. 바퀴도 움직임.
#                     물체가 없으면 팔 접고 홈으로 원상복귀. 위치 추정이 '잃음' 이면 시작하지 않는다.
#   쥠 판정 없음·운반 자세 없음: 시험 동안만 LIMO 실행기 설정 /workspace/ts_act/ik_place.json = {"keep_pose": true} (끝나면 지움).
#   PRECHECK_ONLY=1   점검만 (아무것도 안 움직이고 안 바꿈)
#   HOME_FIX=1        로봇이 실제로 홈에 놓여 있을 때: 시작 전에 홈 좌표를 위치 추정에 넣는다 (사람이 확인한 뒤에만)
#   TAKEOVER=1        LIMO 에서 이미 다른 BT (팀 전체 시나리오 등) 가 돌고 있어도 끄고 시작 → 끝나면 그 BT (bt-up) 를 다시 켠다. 로봇이 움직이는 중이면 이것으로도 안 됨.
# 멈추기: Ctrl-C (BT 끄고 설정을 되돌린다. 팔은 그 자세·그리퍼를 유지한 채 멈춘다).
LIMO=${LIMO:-wego@100.74.196.60}   # 다른 주소면 LIMO=사용자@주소 로 바꿔 부른다
HERE=$(cd "$(dirname "$0")" && pwd)
ROSE="-e ROS_DOMAIN_ID=53 -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 -e FASTRTPS_DEFAULT_PROFILES_FILE=/etc/limo_jazzy/fastdds_localhost_udp.xml"
PY=${PY:-python3}
MODE=${MODE:-pick}
IKJ=/workspace/ts_act/ik_place.json
say() { echo "[$(date +%H:%M:%S)] $*"; }
# LIMO 명령. stdin 은 변수로 받아 두었다가 접속 오류 (502·dial failure) 때만 다시 보낸다 (접속 전 실패라 명령이 두 번 실행되지 않는다)
rs() {
    local IN OUT t; IN=$(cat)
    for t in 1 2 3 4; do
        OUT=$(printf '%s\n' "$IN" | timeout "${T:-100}" tailscale ssh $LIMO "$@" 2>&1)
        if grep -q -E "502 Bad Gateway|dial failure|Connection closed by UNKNOWN" <<< "$OUT"; then echo "  (LIMO 접속 오류 → 재시도 $t/4)" >&2; sleep 6; continue; fi
        break
    done
    printf '%s\n' "$OUT" | grep -a -v -E "setlocale|TS_STATIC_PEERS|lost!!!"
}
BT_STARTED=0; IK_SET=0; TOOK=0

bt_down() { rs 'cd ~/limo_jazzy/docker; bash limo_jazzy.sh bt-down < /dev/null 2>&1 | tail -2'; }

cleanup() {
    trap - INT TERM
    echo
    [ "$BT_STARTED" = 1 ] && { say "정리: 시험 BT 끄기"; bt_down; }
    if [ "$IK_SET" = 1 ]; then say "정리: 실행기 설정 ik_place.json 지움 (운반 자세·쥠 판정 원래대로)"; rs "docker exec physical_ai_server rm -f $IKJ" < /dev/null; fi
    if [ "$TOOK" = 1 ]; then say "정리: 원래 돌던 BT (팀 전체 시나리오) 다시 켬"; rs 'cd ~/limo_jazzy/docker; bash limo_jazzy.sh bt-up < /dev/null 2>&1 | tail -3'; fi
    say "팔 상태:"
    rs 'docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py --json status' < /dev/null | tail -1 | $PY -c "
import sys, json
try:
    d = json.loads(sys.stdin.read())
    print('  q =', [round(v, 2) for v in d['q']], '| g =', d.get('g'), '| 경보 =', d['alarm']['state'], '| 잠금 =', d.get('locked'))
except Exception as e:
    print('  (읽지 못함)', e)"
    echo "   * 접시를 든 채면 직접 받치거나 place_back.py 로 내려놓을 것. 팔이 뻗은 채 오래 두면 어깨 과부하 → 접기."
    exit "${1:-0}"
}
trap 'echo; say "중단 요청 (Ctrl-C)"; cleanup 130' INT TERM

echo "================ BT 접시 흐름 시험 (MODE=$MODE) ================"
say "사전 점검 (읽기만)"
rs 'who | cut -c1-80 | sed "s/^/  LIMO 로그인: /"' < /dev/null
ST=$(rs 'docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py --json status' < /dev/null | tail -1)
$PY -c "
import sys, json
FOLD = [0.0, -0.7823, 0.9971, 0.9618, 0.0015]
try:
    d = json.loads(sys.argv[1])
except Exception as e:
    print('  !! 팔 상태를 못 읽음:', e); sys.exit(2)
dq = max(abs(a - b) for a, b in zip(d['q'], FOLD))
print('  팔 q =', [round(v, 2) for v in d['q']], '| 접힌 자세와 최대 차이 %.3f rad' % dq, '| 경보', d['alarm']['state'], '| 잠금', d.get('locked'), '| busy', d.get('busy'))
bad = []
if dq > 0.08: bad.append('팔이 접힌 자세가 아님')
if d['alarm']['state'] != 'ok': bad.append('팔 경보 ' + str(d['alarm']['state']))
if d.get('locked'): bad.append('팔 데몬 잠김')
if d.get('busy'): bad.append('팔 데몬이 다른 일을 하는 중')
if bad:
    print('  !! 시작하지 않음:', ', '.join(bad)); sys.exit(3)
" "$ST" || exit $?

# 이미 돌고 있는 BT 와 로봇이 움직이는 중인지
CUR=$(rs 'docker exec ts_apps ps -eo pid,args < /dev/null | grep -a "[m]ain.py --config" | head -1 | grep -o "config[A-Za-z_]*\.yaml"; echo "PHASE=$(docker exec ts_apps grep -a "단계 /ts/phase" /tmp/ts_bt.log < /dev/null | tail -1 | grep -o "phase: [a-z]*" | cut -d" " -f2)"' < /dev/null)
CFGNOW=$(echo "$CUR" | grep -a "yaml" | head -1); PHASE=$(echo "$CUR" | grep -a PHASE= | cut -d= -f2)
say "LIMO 의 BT: ${CFGNOW:-(없음)} / 단계: ${PHASE:-?}"
if [ -n "$CFGNOW" ]; then
    case "$CFGNOW" in
        config_plate_flow.yaml|config_holder_scan_pick_test.yaml|config_holder_dock_test.yaml|config_holder_pick_test.yaml) : ;;   # 내가 만든 시험용
        *) if [ "$TAKEOVER" != 1 ]; then say "!! 다른 BT ($CFGNOW) 가 돌고 있음 (팀원이 쓰는 중일 수 있음) → 시작하지 않음. 끄고 하려면 TAKEOVER=1"; exit 6; fi; TOOK=1 ;;
    esac
    if [ -n "$PHASE" ] && [ "$PHASE" != idle ]; then say "!! 로봇이 지금 '$PHASE' 중 → 시작하지 않음"; exit 6; fi
fi

if [ "$HOME_FIX" = 1 ] && [ "$PRECHECK_ONLY" != 1 ]; then   # 사용자가 로봇이 홈에 있다고 확인했을 때만 (홈 = 가구 지도 home_in_map)
    say "위치 추정에 홈 좌표를 넣음 (x -0.3952, y 0.8595, yaw 0.1728 rad)"
    rs "docker exec -i $ROSE ts_apps bash -c 'source /opt/ros/jazzy/setup.bash; cat > /tmp/hp.py; python3 /tmp/hp.py -0.3952 0.8595 0.1728; rm -f /tmp/hp.py'" < "$HERE/send_home_pose.py"
    sleep 5
fi
for k in 1 2 3; do
INFO=$(rs "docker exec -i $ROSE ts_apps bash -c 'source /opt/ros/jazzy/setup.bash; timeout 15 ros2 run tf2_ros tf2_echo map base_link 2>&1 | grep -m1 Translation; timeout 6 ros2 topic echo --once --full-length /ts/localizer/furniture_list 2>&1 | head -1; timeout 6 ros2 topic echo --once --full-length /ts/localizer/state 2>&1 | head -1 | grep -oE \"\\\"lost\\\": [a-z]+\"'" < /dev/null)
    echo "$INFO" | grep -q "Translation" && echo "$INFO" | grep -q "data: '\[" && break; say "(위치 읽기 재시도 $k/3)"
done
read -r LOSTV DIST <<< "$($PY -c "
import sys, re, json, math
t = sys.argv[1]
m = re.search(r'Translation: \[([-0-9.]+), ([-0-9.]+)', t)
f = re.search(r\"data: '(\[.*\])'\", t)
lost = 'true' in (re.findall(r'\"lost\": ([a-z]+)', t) or ['?'])[-1]
if not m or not f:
    print('? -1'); sys.exit(0)
h = [e for e in json.loads(f.group(1)) if e.get('kind') == 'holder'][0]['center']
print('lost' if lost else 'ok', '%.2f' % math.hypot(h[0] - float(m.group(1)), h[1] - float(m.group(2))))
" "$INFO")"
say "위치 추정: ${LOSTV} / 로봇 ↔ 식기함 중심 거리(지도 기준) ${DIST} m"
H=$(rs 'docker exec physical_ai_server curl -s -m 5 http://127.0.0.1:8765/health' < /dev/null | tail -1); say "실행기: $H"
echo "$H" | grep -q '"ok": true' || { say "!! 실행기 응답 없음 → 시작하지 않음"; exit 5; }
IKNOW=$(rs "docker exec physical_ai_server sh -c 'cat $IKJ 2>/dev/null'" < /dev/null | tail -1)
[ -n "$IKNOW" ] && { say "!! ik_place.json 이 이미 있음: $IKNOW → 덮어쓰지 않고 중단 (누가 쓰는 설정인지 확인 필요)"; exit 5; }

case "$MODE" in
    pick) CFG=config_holder_scan_pick_test.yaml
        # 도킹해 있을 때 지도 기준 거리는 0.5~0.75 m (위치 추정이 잃음이어도). 멀면 팔이 허공에서 스캔하게 되므로 시작하지 않는다
        $PY -c "import sys; d = float(sys.argv[1]); sys.exit(0 if 0 <= d <= 0.9 else 1)" "$DIST" || { say "!! 식기함 옆에 도킹해 있지 않음 (거리 ${DIST} m, 도킹 시 0.5~0.75 m). pick 모드는 도킹한 채로만 → 먼저 도킹하거나 MODE=flow"; exit 4; }
        say "모드 pick: 도킹한 채로 스캔 → 탐지 → 집기, 바퀴 안 움직임" ;;
    flow|flowpick) CFG=config_plate_flow.yaml; [ "$MODE" = flowpick ] && CFG=config_plate_flow_pick.yaml
        [ "$LOSTV" != ok ] && { say "!! flow 는 바퀴가 움직이는데 위치 추정이 '$LOSTV' → 시작하지 않음"; exit 4; }
        $PY -c "import sys; sys.exit(0 if float(sys.argv[1]) >= 1.0 else 1)" "$DIST" || { say "!! 식기함에서 ${DIST} m: 1 m 넘게 떼어 놓고 다시 (붙어 있으면 Nav2 가 못 빠져나감)"; exit 4; }
        [ "$MODE" = flowpick ] && say "모드 flowpick: 도킹 → 스캔 → 집기, 쥔 자세 그대로 끝 (식탁 이동·놓기 없음). 물체가 없으면 원상복귀" || say "모드 flow: 도킹 → 스캔 → 집기 → (쥔 자세 그대로) 식탁 도킹 → IK 놓기. 물체가 없으면 원상복귀" ;;
    *) say "MODE 는 pick, flowpick 또는 flow"; exit 2 ;;
esac
[ "$PRECHECK_ONLY" = "1" ] && { say "점검만 하고 끝 (PRECHECK_ONLY=1)"; exit 0; }

echo
if [ "$MODE" != pick ]; then say "!! 곧 팔과 바퀴가 움직입니다. 식기함 위 접시 자리, 식탁 위 놓을 자리, 로봇 주변 경로를 확인하세요."
else say "!! 곧 팔이 움직입니다. 식기함 위 접시 자리와 로봇 앞을 확인하세요."; fi
say "5 초 안에 Ctrl-C 로 취소 가능"
for i in 5 4 3 2 1; do printf "%s.. " $i; sleep 1; done; echo

say "1/4 실행기 설정: keep_pose (쥔 자세 그대로, 쥠 판정 없음)"
IK_SET=1
printf '{"keep_pose": true}\n' | rs "docker exec -i physical_ai_server sh -c 'cat > $IKJ'"
H=$(rs 'docker exec physical_ai_server curl -s -m 5 http://127.0.0.1:8765/health' < /dev/null | tail -1)
echo "$H" | grep -q '"keep_pose": true' && say "확인: $H" || { say "!! keep_pose 가 안 보임: $H → 중단"; cleanup 5; }

say "2/4 기존 BT 끄고 시험 BT 켜기 ($CFG, 팔 켬, IK 놓기 플래그 켬)"
bt_down
BT_STARTED=1
rs "PICK_CFG=$CFG bash -s" <<'EOF'
cd ~/limo_jazzy/docker
eval "$(sed -n 1,193p limo_jazzy.sh)" >/dev/null 2>&1 < /dev/null
in_apps "$BT_REAP" < /dev/null | tail -2
in_apps "$LOGROT; rot /tmp/ts_bt.log /tmp/ts_arm_bridge.log; MOCK=0 ARM_OFF=0 SKIP_PICK=0 PICK_CFG=$PICK_CFG setsid nohup env --default-signal=INT bash $TS_DEMO_DIR/bt/run_bt_plate_flow.sh > /tmp/ts_bt.log 2>&1 < /dev/null & echo \$! > /tmp/ts_bt.pid
  for i in \$(seq 60); do grep -qE '단계 /ts/phase|Traceback|Error' /tmp/ts_bt.log && break; sleep 1; done; grep -m1 '=== BT 팔 모드' /tmp/ts_bt.log; tail -n 3 /tmp/ts_bt.log | cut -c1-200" < /dev/null
EOF

say "3/4 주문 보내기: 1 1 접시"
rs "docker exec -i $ROSE ts_apps bash -c 'source /opt/ros/jazzy/setup.bash; cat > /tmp/send_order_tmp.py; python3 /tmp/send_order_tmp.py \"1 1 접시\"; rm -f /tmp/send_order_tmp.py'" < "$HERE/send_order.py"

LIMIT=360; [ "$MODE" = flowpick ] && LIMIT=600; [ "$MODE" = flow ] && LIMIT=900
say "4/4 진행 (BT 로그). 끝나면 자동으로 정리합니다 (최대 $((LIMIT/60))분)"
N0=0; T0=$(date +%s)
while [ $(( $(date +%s) - T0 )) -lt $LIMIT ]; do
    OUT=$(rs "docker exec ts_apps bash -c 'tail -n +$((N0+1)) /tmp/ts_bt.log; echo ===N=\$(wc -l < /tmp/ts_bt.log)' < /dev/null")
    N1=$(echo "$OUT" | grep -a -oE '===N=[0-9]+' | tail -1 | sed 's/===N=//')
    echo "$OUT" | grep -a -v '===N=' | sed -E 's/^\[INFO\] \[[0-9.]+\] \[space_bt_bridge\]: //; s/^\[WARN\] \[[0-9.]+\] \[space_bt_bridge\]: /[경고] /; s/^\[ERROR\] \[[0-9.]+\] \[space_bt_bridge\]: /[오류] /' | cut -c1-230 | grep -a -v '^$'
    [ -n "$N1" ] && N0=$N1
    echo "$OUT" | grep -a -q 'Traceback' && { say "!! BT 오류"; break; }
    echo "$OUT" | grep -a -q 'MISSION_DONE' && { say "BT 가 주문을 끝냄"; break; }
    sleep 4
done
[ $(( $(date +%s) - T0 )) -ge $LIMIT ] && say "!! 시간 제한 ($((LIMIT/60))분) 도달 → 정리합니다"
say "브리지·실행기 기록:"
rs "docker exec ts_apps bash -c 'grep -a -E \"ACT[<>]|\\[pick\\]|\\[place\\]|need_move\" /tmp/ts_arm_bridge.log | tail -n 8 | cut -c1-230' < /dev/null"
rs "docker exec physical_ai_server bash -c 'grep -a -E \"keep_pose|쥠|place\" /workspace/ts_act/runner.log | tail -n 5 | cut -c1-200' < /dev/null"
cleanup 0
