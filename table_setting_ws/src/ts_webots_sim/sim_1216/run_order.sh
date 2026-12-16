#!/usr/bin/env bash
# [시뮬 전용] 한 판: 시뮬을 켜고 (bring.sh up, 화면 + Webots 녹화 + 화면 녹화) 주문 하나를 보내고 끝날 때까지 기다린 뒤 끈다.
#   run_order.sh 이름 ["1 1"]   결과: ~/limo_sim_1216/results/<이름>/ (bt·팔 다리·흉내 팔·Nav2 로그, 참값, 영상 2개)
G=$(cd "$(dirname "$0")" && pwd); D=${SIM_DIR:-$HOME/limo_sim_1216}; N=$1; ORDER=${2:-1 1}; R=$D/results/$N; mkdir -p $R
pgrep -u $USER -x "webots-bi""n" >/dev/null && { echo "Webots 가 이미 떠 있음 → 안 켬"; exit 1; }
: > $D/results/bring.out
systemd-run --user --scope --unit=ts-sim1216 --collect bash -c "GUI=1 SIM_MOVIE=$R/webots.mp4 bash $G/bring.sh up > $D/results/bring.out 2>&1; sleep infinity" > $D/results/scope.log 2>&1 &
for i in $(seq 100); do grep -q -E "준비 끝|clock 없음|이미 떠|노드가 있음|활성 안 됨" $D/results/bring.out 2>/dev/null && break; sleep 3; done
grep -q "준비 끝" $D/results/bring.out || { echo "시뮬이 안 뜸"; tail -5 $D/results/bring.out; bash $G/bring.sh down; systemctl --user stop ts-sim1216.scope; exit 1; }
# 화면 녹화 (Webots 창 자리, 원본 그대로)
systemd-run --user --unit=ts-sim1216-rec --collect ffmpeg -nostdin -loglevel error -f x11grab -framerate 15 -video_size ${REC_SIZE:-1534x864} -i :1+${REC_OFF:-108,82} -c:v libx264 -preset veryfast -crf 23 -pix_fmt yuv420p $R/screen.mp4
source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 -u - $R/truth.jsonl <<'PY' > /dev/null 2>&1 &
import json, sys, time, rclpy
from std_msgs.msg import String
rclpy.init(); n = rclpy.create_node('ts_truth_rec'); f = open(sys.argv[1], 'w')
n.create_subscription(String, '/ts/sim/truth', lambda m: (f.write(json.dumps({'t': time.time(), **json.loads(m.data)}) + '\n'), f.flush()), 20)
try: rclpy.spin(n)
except BaseException: pass
PY
T=$!
sleep 4; L0=$(wc -l < $D/results/proc/bt.log)
ros2 topic pub --once -w 1 /ts/order std_msgs/msg/String "{data: '$ORDER'}" > /dev/null 2>&1; echo "주문 보냄: $ORDER ($(date +%T))"
# 끝: 시작 뒤 단계가 idle 이고 BT 로그가 60 s 동안 안 늘면 (주문 끝), 아니면 30 분
started=0; quiet=0; last=0
for i in $(seq 900); do
  sleep 2; NEW=$(tail -n +$L0 $D/results/proc/bt.log); n=$(echo "$NEW" | wc -l)
  echo "$NEW" | grep -q "/ts/phase: [^i]" && started=1
  if [ $started = 1 ] && echo "$NEW" | grep "/ts/phase:" | tail -1 | grep -q "idle" && [ $n = $last ]; then quiet=$((quiet+2)); else quiet=0; fi
  last=$n; [ $quiet -ge 60 ] && break
  echo "$NEW" | grep -q Traceback && break
done
echo "끝 ($(date +%T))"; sleep 5
touch /tmp/ts_sim1216_movie_stop; systemctl --user stop ts-sim1216-rec.service
for i in $(seq 120); do [ -s $R/webots.mp4 ] && break; sleep 2; done; sleep 10   # Webots 가 녹화를 다 쓸 때까지
kill -INT $T; wait $T 2>/dev/null
for l in bt arm_bridge sim_arm nav2 nav_bridge localizer supervisor scan_degrade; do cp $D/results/proc/$l.log $R/$l.log; done; cp $D/results/proc/loc_err.jsonl $R/ 2>/dev/null
cp -r $D/results/runs $R/ 2>/dev/null
[ "${KEEP:-0}" = 1 ] || { bash $G/bring.sh down > /dev/null; systemctl --user stop ts-sim1216.scope; }
echo "결과 $R"; ls -la $R/*.mp4
