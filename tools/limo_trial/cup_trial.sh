#!/bin/bash
# 접근 → (보정) → ACT 모델 한 번 시험하고 결과를 ~/limo_run/results.jsonl 에 한 줄 남긴다 (11/26 준비). LIMO 연결 뒤에 쓴다.
# usage: cup_trial.sh LABEL MODEL_DIR [HORIZON=360] [DZ=0] [REFINE=1] [KIND=cup] [RULE=leftmost] [ONLY_TARGET_OFF=1]
#   LABEL      기록에 남는 이름 (예: over360, full420)
#   MODEL_DIR  <폴더>/models  (아래에 <kind>/pretrained_model)
#   KIND       cup | plate   (--obj 와 접근 kind 가 같이 바뀐다. plate 는 보통 REFINE=0)
#   ONLY_TARGET_OFF=1 이면 접근의 '다른 식기가 화면에 들어오면 멈춤' 점검을 이번 실행에만 끈다 (사용자가 허락했을 때만)
# 하는 일: 연결 확인 → 팔 상태 (잠금·경보) 확인, 이상이면 멈춤 → 그리퍼 열기 → act_try 대기 → 스캔 (컵이 안 보이면 최대 3번) → 끝까지 기다림 → 요약 기록
# 안 하는 일: 팔 켜기, BT 끄기, 데몬 잠금 해제 (사람 허락이 필요한 일은 arm_up.sh 에 명령만 적어 둠)
# DRY=1 이면 아무것도 보내지 않고 계획만 찍는다.
set -u
LABEL=${1:?LABEL}; MODEL=${2:?MODEL_DIR}; HZ=${3:-360}; DZ=${4:-0}; REFINE=${5:-1}; KIND=${6:-cup}; RULE=${7:-leftmost}; OFF=${ONLY_TARGET_OFF:-1}
LIMO=wego@100.74.196.60; PY=$HOME/act_infer_venv/bin/python; SC=$HOME/robot-programming-team-project/table_setting_ws/src/ts_webots_sim/scripts
OUTD=$HOME/limo_run; mkdir -p "$OUTD"; STAMP=$(date +%H%M%S); LOG=$OUTD/trial_${LABEL}_$STAMP.log
SP_MODEL=${SPEED:-1.4}; SP_MOVE=${SPEED:-1.4}      # SPEED 를 주면 모델 실행·접근·스캔 이동 속도 배율을 모두 그 값으로 (기본: 12/01 사용자 지시로 1.4 (1.5 에서 낮춤), 처음 0.7 / 0.6)
ARGS="--obj $KIND --model-dir $MODEL --wait-approach --wait-timeout 900 --cycles 1 --horizon $HZ --speed $SP_MODEL --dz $DZ"; [ "$REFINE" = 1 ] && ARGS="$ARGS --refine"
# 11/30 사용자 지시: 젓가락은 보정 이동 2번 뒤 허용치 밖이어도 모델을 시작한다 (GO_ANYWAY=0 으로 끔). 컵·접시는 기본 끔
# 12/02 사용자 지시: 컵도 같은 방식 (보정 이동 최대 2번 → 허용치 밖이어도 그대로 → 손끝 0.5 cm 수직으로 내림 → 바로 모델). DOWN_AFTER=0 으로 내리기 끔
GA=${GO_ANYWAY:-$( ([ "$KIND" = chopsticks ] || [ "$KIND" = cup ]) && echo 1 || echo 0)}; [ "$REFINE" = 1 ] && [ "$GA" = 1 ] && ARGS="$ARGS --go-anyway"
DA=${DOWN_AFTER:-$([ "$KIND" = cup ] && echo 0.0004 || echo 0)}; [ "$REFINE" = 1 ] && [ "$DA" != 0 ] && ARGS="$ARGS --down-after-refine $DA"
[ "${REFINE_ONLY:-0}" = 1 ] && ARGS="$ARGS --refine --refine-only"   # 11/27: 보정까지만 (모델 안 올림, 쥐지 않음). 젓가락 보정 시험용: KIND=chopsticks REFINE_ONLY=1 H0=0.07
# 11/30 사용자 지시: 젓가락 접근 높이는 접시와 같은 쥘 자리 위 7 cm (H0 환경 변수를 주면 그 값이 먼저)
[ -z "${H0:-}" ] && [ "$KIND" = chopsticks ] && H0=0.07
APP="{\"kind\":\"$KIND\",\"rule\":\"$RULE\",\"speed\":$SP_MOVE,\"hold_s\":8"; [ "$OFF" = 1 ] && APP="$APP,\"only_target\":false"; [ -n "${H0:-}" ] && APP="$APP,\"h0\":$H0"; APP="$APP}"
REQ="{\"cmd\":\"scan\",\"hold_s\":8,\"speed\":$SP_MOVE,\"approach\":$APP}"
echo "시험 $LABEL | act_try $ARGS | 접근 $APP" | tee "$LOG"
[ "${DRY:-0}" = 1 ] && { echo "(DRY) 여기까지. 아무것도 보내지 않음"; exit 0; }
ssh_() { timeout "${T:-60}" tailscale ssh $LIMO "$@"; }
status() { ssh_ 'docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py --json status 2>/dev/null | python3 -c "
import sys,json
L=[l for l in sys.stdin.read().splitlines() if l.startswith(\"{\")]
d=json.loads(L[-1]);a=d[\"alarm\"];print(json.dumps({\"q\":[round(v,2) for v in d[\"q\"]],\"g\":round(d[\"g\"],3),\"busy\":d[\"busy\"],\"locked\":d.get(\"locked\"),\"alarm\":a[\"state\"],\"temp\":a.get(\"temp_max_c\"),\"lock\":[r[:60] for r in (d.get(\"lock_reasons\") or [])]}))" 2>/dev/null'; }
S=$(status); echo "팔 상태: $S" | tee -a "$LOG"
[ -z "$S" ] && { echo "!! 팔 데몬이 응답하지 않음 (켜져 있나? arm_up.sh)" | tee -a "$LOG"; exit 2; }
echo "$S" | python3 -c "
import sys,json
d=json.loads(sys.stdin.read())
bad=[]
if d['alarm']!='ok': bad.append('경보 '+str(d['alarm']))
if d['locked']: bad.append('데몬 잠김 '+str(d['lock']))
if d['busy']: bad.append('팔이 바쁨')
if abs(d['q'][1]+0.78)>0.25: bad.append('접힌 자세가 아님 q='+str(d['q']))
print('!! '+' / '.join(bad) if bad else 'OK'); sys.exit(1 if bad else 0)" | tee -a "$LOG" || exit 3
# 그리퍼 열기 (쥠 점검: 0.2~0.55 구간이면 접근이 거부됨)
G=$(echo "$S" | python3 -c "import sys,json;print(json.loads(sys.stdin.read())['g'])")
python3 -c "import sys;sys.exit(0 if float('$G')>0.55 else 1)" || { ssh_ 'docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py run "G 0.60 2.0" 2>&1 | grep -E "OK|FAIL|거부" | head -1' | tee -a "$LOG"; }
L=/tmp/act_trial_$STAMP.log; ( cd "$SC" && ACT_WS=ws://100.74.196.60:9092 setsid nohup $PY -u act_try.py $ARGS > $L 2>&1 < /dev/null & )
for i in $(seq 1 40); do sleep 2; grep -q "접근 도착 대기 중" $L 2>/dev/null && break; done
grep -q "접근 도착 대기 중" $L || { echo "!! act_try 가 대기 상태가 안 됨" | tee -a "$LOG"; tail -3 $L | tee -a "$LOG"; exit 4; }
PID=$(ps -eo pid,args | grep "[p]ython -u act_try.py" | grep -v "bash -c" | awk '{print $1}' | head -1)
ROSENV='source /opt/ros/jazzy/setup.bash; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=53 FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; unset ROS_LOCALHOST_ONLY'
B64=$(python3 -c 'import sys,json,base64;print(base64.b64encode(json.dumps([sys.argv[1]]).encode()).decode())' "$REQ"); OK=0
# 12/02 사용자 지시: 스캔은 한 번만 하고, 못 찾으면 다시 돌리지 말고 보고한다 (SCAN_TRIES 를 주면 그 횟수까지만 재시도)
for A in $(seq 1 ${SCAN_TRIES:-1}); do
  T=190 ssh_ "docker exec -e VC_TIMEOUT=140 physical_ai_server bash -c '$ROSENV; python3 /root/ts_vision/scripts/vision_cli.py --b64 $B64'" 2>&1 | grep '^{' | tail -1 > /tmp/scan_$STAMP.json
  R=$(python3 - <<EOF
import json
t=open('/tmp/scan_$STAMP.json').read().strip(); d=json.loads(t) if t else {}; a=d.get('approach') or {}
print('%s|%s|%s' % (a.get('ok'), (d.get('select') or {}).get('target'), (a.get('why') or d.get('why') or '')[:120]))
EOF
); echo "  스캔 $A: $R" | tee -a "$LOG"
  case "$R" in True*) OK=1; break;; esac
  case "$R" in *"안 보임"*) sleep 12;; *) break;; esac
done
if [ $OK = 1 ]; then for i in $(seq 1 100); do sleep 3; grep -q -E "^끝 \(|보정 실패|Traceback|보정 중단" $L && break; done; else [ -n "$PID" ] && kill $PID 2>/dev/null; echo "접근이 안 돼서 종료" | tee -a "$LOG"; fi
sleep 6; grep -v -i "warn\|deprecat\|Loading weights" $L | tail -16 | cut -c1-250 | tee -a "$LOG"
E=$(status); echo "끝 팔 상태: $E" | tee -a "$LOG"
E_JSON="$E" python3 - <<EOF
import json,re,time
import os
log=open('$L',errors='ignore').read(); raw=os.environ.get('E_JSON','').strip()
try: e=json.loads(raw) if raw else {}
except ValueError: e={}
g=e.get('g'); grasp=(g is not None and g>0.30) if '$KIND'=='cup' else (g is not None and g<0.2)
close=re.search(r'스텝 (\d+) ',log); ref=re.findall(r'보정 \d+: .*차이 \(([+-]?\d+)',log)
rec={'t':time.strftime('%F %T'),'label':'$LABEL','kind':'$KIND','model':'$MODEL','horizon':$HZ,'dz':$DZ,'refine':$REFINE,'approach_ok':$OK,'close_step':int(close.group(1)) if close else None,'refine_err_x':ref,'end_g':g,'held':bool(grasp) if ($OK and close) else None,'log':'$LOG'}
open('$HOME/limo_run/results.jsonl','a').write(json.dumps(rec,ensure_ascii=False)+'\n'); print('기록:',json.dumps(rec,ensure_ascii=False))
EOF
echo "※ 쥔 채면 팔이 접히지 않고 유지됨 → 물체를 받친 뒤 reset.sh 로 열고 접기"
