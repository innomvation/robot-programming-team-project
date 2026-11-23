#!/usr/bin/env bash
# run_webots_demo.sh 가 띄운 것을 PID 로 끈다 (~/webots_demo.pids). 실행기·위치 추정 노드는 에피소드 관리자가 띄운 것이라 그 PID 파일로.
INST=${TS_SIM_INST:-0}   # run_webots_demo.sh 와 같은 번호 (0 = 화면에 보이는 것)
if [ "$INST" = 0 ]; then SUF=""; else SUF="_i$INST"; fi
PIDS=$HOME/webots_demo$SUF.pids; STATE=${STATE:-$HOME/.ts_webots_demo$SUF}; LOG=${TS_SIM_LOG:-$HOME/webots_demo$SUF.log}
echo "$(date '+%m-%d %H:%M:%S') [stop] 멈춤" >> "$LOG"
kill_grp(){ kill -"$1" -- -"$2" 2>/dev/null || kill -"$1" "$2" 2>/dev/null; }
for f in "$STATE/runner.pid" "$STATE/localizer.pid" "$STATE/driver.pid"; do [ -f "$f" ] && kill_grp INT "$(cat "$f")"; done
if [ -f "$PIDS" ]; then
  tac "$PIDS" | while read -r name pid; do kill_grp INT "$pid"; done
  sleep 4
  tac "$PIDS" | while read -r name pid; do kill -0 "$pid" 2>/dev/null && kill_grp TERM "$pid"; done
  sleep 2
  tac "$PIDS" | while read -r name pid; do kill -0 "$pid" 2>/dev/null && { kill_grp KILL "$pid"; echo "강제 종료 $name ($pid)"; }; done
  rm -f "$PIDS"
fi
for f in "$STATE/runner.pid" "$STATE/localizer.pid" "$STATE/driver.pid"; do [ -f "$f" ] && { kill_grp KILL "$(cat "$f")"; rm -f "$f"; }; done
# pid 파일이 모르는 예전 실행기·위치 추정 노드 (관리자를 다시 켜는 사이 남은 것: 11/22 옛 map->odom 을 계속 냄) 도 끔 - 이 시뮬 설정 경로를 쓰는 것만
for d in /proc/[0-9]*; do
  c=$(tr '\0' ' ' < "$d/cmdline" 2>/dev/null) || continue
  case "${c%% *}" in *python3*) ;; *) continue;; esac          # 파이썬 프로세스만 (셸 명령 글자에 같은 이름이 있어도 안 끔)
  case "$c" in *"$STATE/"*) case "$c" in *ts_localizer.py*|*demo_runner.py*|*webots_demo_episodes.py*) kill -KILL "${d#/proc/}" 2>/dev/null && echo "남은 것 끔: ${c:0:80}";; esac;; esac
done
# Webots 본체는 ros2 launch 의 자식이라 위에서 같이 꺼진다. 남았으면 (같은 세션 묶음)
# Webots 창 자리 (사용자 전역 설정) 를 시작 전 백업 값으로 되돌림
WC=$HOME/.config/Cyberbotics/Webots-R2025a.conf
if [ "$INST" = 0 ] && [ -f "$WC.bak_before_ts_webots_demo" ] && [ -f "$WC" ]; then
  python3 - "$WC" "$WC.bak_before_ts_webots_demo" <<'PY'
import re, sys
cur, bak = open(sys.argv[1]).read(), open(sys.argv[2]).read()
m = re.search(r'\[MainWindow\][^\[]*', bak)
if m:
    open(sys.argv[1], 'w').write(re.sub(r'\[MainWindow\][^\[]*', m.group(0), cur))
PY
fi
echo "멈춤 끝"
