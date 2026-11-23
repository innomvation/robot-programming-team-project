#!/bin/bash
# 데스크탑에서 LIMO 없이 앱 시험: 앱 전용 rosbridge(9093) + 가짜 LIMO 를 이 컴퓨터 안에서만 띄운다.
#   bash run_desktop_test.sh          # 띄워 두기 (Ctrl+C 로 끝). 휴대폰 앱에 이 컴퓨터 IP·9093 을 넣어 시험
#   bash run_desktop_test.sh test     # 띄운 뒤 Kotlin 연결 시험(RosBridgeLiveTest)까지 돌리고 끝
# 휴대폰에서 붙으려면 LOCALHOST 제한이 ROS 쪽에만 걸린다는 점을 이용한다: rosbridge 웹소켓은 모든 주소에서 받지만,
# ROS 메시지는 이 컴퓨터 밖(진짜 LIMO)으로 나가지 않는다.
D=$(cd "$(dirname "$0")" && pwd)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-88} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_BUILTIN_TRANSPORTS=UDPv4   # LIMO Jazzy 컨테이너와 같은 설정 (도메인만 다름)
source /opt/ros/jazzy/setup.bash
[ -f $HOME/limo_jazzy_ws/deps_env.sh ] && source $HOME/limo_jazzy_ws/deps_env.sh   # 데스크탑에 풀어 둔 rosbridge_server
PORT=${PORT:-9093}
# 앱 전용 rosbridge 설정은 LIMO 배포와 같은 파일 하나만 쓴다 (Jazzy 포팅 브랜치 limo_jazzy/apps/, dev 에 합쳐지면 저장소 안에 있음)
ROOT=$(cd "$D/../../.." && pwd)
LAUNCH=${APP_BRIDGE_LAUNCH:-$ROOT/limo_jazzy/apps/rosbridge_app.launch.py}
[ -f "$LAUNCH" ] || { echo "앱 rosbridge 설정 $LAUNCH 없음 -> APP_BRIDGE_LAUNCH=<feature/limo-jazzy-port 의 limo_jazzy/apps/rosbridge_app.launch.py> 로 지정"; exit 2; }
# 물체 골라 배달 토픽은 LIMO 실행기 받는 쪽이 생길 때 메인이 9093 yaml 에 넣는다. 그 전에는 시험용 복사본에만 더함
if [ -f "$(dirname "$LAUNCH")/rosbridge_app.yaml" ] && ! { grep -q "/ts/fetch" "$(dirname "$LAUNCH")/rosbridge_app.yaml" && grep -q "/ts/nav/goal" "$(dirname "$LAUNCH")/rosbridge_app.yaml"; }; then
  T=$(mktemp -d /tmp/limo_remote_cfg.XXXX); cp "$LAUNCH" "$(dirname "$LAUNCH")/rosbridge_app.yaml" $T/
  python3 - $T/rosbridge_app.yaml <<'PY'
import sys, yaml
f = sys.argv[1]; d = yaml.safe_load(open(f)); p = d['/**']['ros__parameters']
add = lambda k, ts: p.__setitem__(k, p[k].rstrip(']') + ''.join(", '%s'" % t for t in ts if t not in p[k]) + ']')
add('topics_pub_glob', ['/ts/fetch', '/ts/nav/goal'])
add('topics_sub_glob', ['/ts/fetch/status', '/ts/arm/objects', '/ts/arm/scan_photo', '/ts/nav/goal/status'])
yaml.safe_dump(d, open(f, 'w'), allow_unicode=True)
PY
  LAUNCH=$T/$(basename "$LAUNCH"); echo "시험용 허용 목록에 /ts/fetch·/ts/nav/goal 등 더함: $T (LIMO 에는 메인이 넣음)"
fi
setsid ros2 launch "$LAUNCH" port:=$PORT > /tmp/limo_remote_bridge.log 2>&1 & BP=$!   # 새 프로세스 묶음: 끝낼 때 안의 rosbridge 까지 한 번에
python3 $D/fake_limo.py > /tmp/limo_remote_fake.log 2>&1 & FP=$!
cleanup() {   # rosbridge 는 끝나는 데 몇 초 걸린다: 다 꺼질 때까지 기다리고, 10 초가 지나면 강제로 끈다
  kill -TERM -- -$BP $FP 2>/dev/null
  for i in $(seq 20); do kill -0 -- -$BP 2>/dev/null || break; sleep 0.5; done
  kill -KILL -- -$BP 2>/dev/null; wait 2>/dev/null
}
trap cleanup EXIT
for i in $(seq 30); do grep -q "Rosbridge WebSocket server started" /tmp/limo_remote_bridge.log && break; sleep 0.5; done
echo "rosbridge :$PORT 준비, 가짜 LIMO 실행 중 (ROS_DOMAIN_ID=$ROS_DOMAIN_ID)"
if [ "$1" = test ]; then
  # 연결 시험 + 신뢰성 시험 (끊김·조용한 끊김·다시 붙기·비상 정지 3번 도착과 걸린 시간)
  cd $D/.. && LIMO_WS=127.0.0.1:$PORT FAKE_LOG=/tmp/limo_remote_fake.log ./gradlew -q testDebugUnitTest \
      --tests '*RosBridgeLiveTest*' --tests '*RosBridgeReliabilityTest*' --tests '*RosBridgeReconnectNowTest*' --tests '*GoalLiveTest*' --tests '*FetchLiveTest*' --rerun-tasks
  r=$?
  for f in app/build/test-results/testDebugUnitTest/TEST-*Live*.xml app/build/test-results/testDebugUnitTest/TEST-*Reliability*.xml app/build/test-results/testDebugUnitTest/TEST-*ReconnectNow*.xml; do
    echo "$(basename $f): $(grep -o -m1 -E 'tests="[0-9]+" skipped="[0-9]+" failures="[0-9]+" errors="[0-9]+"' $f)"
    grep -oE '(끊김 알아채기|다시 붙기|바로 다시 붙기|조용한 끊김 알아채기|비상 정지 → stopped 상태 받기): [0-9]+ ms[^<]*|목표 닿음: map [^<]*|배달 [^<]*|실행기 목표 [^<]*' $f
  done
  exit $r
fi
wait
