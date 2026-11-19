#!/bin/bash
# LIMO 가 켜질 때 팔 쪽을 스스로 켠다 (사람이나 Claude 가 접속해서 켜 주지 않아도 되게, 11/18 리드 요청).
# 켜는 순서: zenoh 라우터 → 팔 드라이버(follower_ai) → 팔 데몬 → 팔용 rosbridge 9092 → 손목 카메라 노드(YOLO)
#   → (팔이 실패해도) 센서·앱 컨테이너 `~/limo_jazzy/docker/limo_jazzy.sh boot` (Jazzy 이전, 메인 세션 docs/setup/limo_jazzy_port.md 9-6. 실행기는 자동으로 안 켬).
# 발견 범위: 팔 쪽 ROS 노드는 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST (이 컴퓨터 안의 노드만 찾음) → 같은 와이파이의 다른 ROS(도메인 0)가
#   /ts/arm/* 를 못 본다. 같은 컴퓨터 안의 센서·앱 컨테이너와는 계속 통한다 (메인 세션 데스크탑 시험). 바깥 길은 rosbridge 9092 (TCP) 만.
#   바꾸려면 TS_DISCOVERY=SUBNET bash limo_boot.sh
# 이미 켜져 있는 것은 건너뛴다 → 손으로 다시 돌려도 된다:  bash ~/ts_sim/scripts/limo_boot.sh
# 팔 쪽만 (센서·앱 컨테이너 limo_jazzy.sh boot 는 건너뜀, 메인이 Nav2 등을 쓰는 중일 때):  bash ~/ts_sim/scripts/limo_boot.sh arm
# 팔 쪽 다시 켜기 (설정 바꾼 뒤):  bash ~/ts_sim/scripts/limo_boot.sh restart-arm
#   → arm_safe_stop.sh --kill (팔을 내려놓기 자세로 천천히 보낸 뒤 끔, 그냥 끄면 힘이 빠져 팔이 떨어짐) → 팔 쪽만 다시 켬.
#   팔 드라이버를 끄는 길은 이것 하나로 한다 (11/19 메인 요청).
# 등록 (LIMO 에서 한 번):  bash ~/ts_sim/scripts/limo_boot.sh install   → crontab 에 @reboot 한 줄 (지우기: uninstall)
# 자동 실행을 잠깐 막기:  touch ~/ts_noauto   (다시 켜기: 그 파일을 지움)
# 하지 않는 것: 본체 센서·주행·음성 (원래 켜던 방식대로), apt/dpkg, wego_ws 수정. 팔은 켜지기만 하고 움직이지 않는다 (드라이버가 지금 자세를 잡고 있을 뿐).
# 로그: ~/ts_boot.log
LOG=$HOME/ts_boot.log
ME=$HOME/ts_sim/scripts/limo_boot.sh
LINE="@reboot sleep 40; /bin/bash $ME >> $LOG 2>&1"
say() { echo "$(date '+%F %T') $*"; }
# 팀 전용 도메인 53 (11/19 메인·팀장 결정): 같은 와이파이의 다른 팀 LIMO(도메인 0)와 /cmd_vel 등이 섞이지 않게.
#   센서·앱 컨테이너는 ~/limo_jazzy/limo_jazzy.env 의 TS_ROS_DOMAIN_ID 를 쓴다 → 같은 값이어야 서로 보인다.
TSDOM=${TS_ROS_DOMAIN_ID:-53}
DISC="-e ROS_AUTOMATIC_DISCOVERY_RANGE=${TS_DISCOVERY:-LOCALHOST} -e ROS_DOMAIN_ID=$TSDOM"

case "${1:-up}" in
  install)
    ( crontab -l 2>/dev/null | grep -v -F "$ME"; echo "$LINE" ) | crontab - && echo "등록함: $LINE"; exit 0 ;;
  uninstall)
    crontab -l 2>/dev/null | grep -v -F "$ME" | crontab - && echo "등록 지움"; exit 0 ;;
esac

if [ "${1:-up}" = restart-arm ]; then
  say "===== 팔 쪽 다시 켜기: 먼저 안전하게 끔"
  bash "$(dirname "$ME")/arm_safe_stop.sh" --kill || { say "안전하게 끄지 못함 → 다시 켜지 않음 (위 이유, 리드가 팔을 받친 뒤 arm_safe_stop.sh --kill --force)"; exit 1; }
  set -- arm
fi
if [ -f "$HOME/ts_noauto" ]; then say "~/ts_noauto 가 있어 아무것도 켜지 않음"; exit 0; fi
arm_up() {
say "===== 팔 쪽 켜기 시작"
for _ in $(seq 60); do
  docker exec open_manipulator true 2>/dev/null && docker exec physical_ai_server true 2>/dev/null && break
  sleep 2
done
docker exec open_manipulator true 2>/dev/null || { say "open_manipulator 컨테이너가 안 켜짐 → 팔은 그만둠"; return 1; }

# 재부팅 뒤에는 컨테이너 /tmp 의 PID 파일이 옛 번호를 가리킨다 (다른 프로세스가 그 번호를 쓰면 '이미 켜져 있음' 으로 착각) → 프로세스가 없으면 비운다
# [a] 꼴: bash -c 자기 명령줄에 이름이 들어 있어 pgrep 이 자기를 찾는 것을 막음 (11/19 검토 #5)
docker exec open_manipulator bash -c 'pgrep -f "[a]rm_daemon.py" >/dev/null || : > /tmp/arm_daemon.pid'
docker exec physical_ai_server bash -c 'pgrep -f "[r]osbridge_websocket_9092" >/dev/null || : > /tmp/rb9092.pid; pgrep -f "[w]rist_vision_node.py" >/dev/null || : > /tmp/wrist_vision.pid'

if docker exec open_manipulator pgrep -f rmw_zenohd >/dev/null; then say "zenoh 라우터: 이미 켜져 있음"; else
  docker exec -d open_manipulator bash -c 'source /opt/ros/jazzy/setup.bash && ros2 run rmw_zenoh_cpp rmw_zenohd > /tmp/zenohd.log 2>&1'
  say "zenoh 라우터 켬"; sleep 3
fi

if docker exec open_manipulator pgrep -f ros2_control_node >/dev/null; then say "팔 드라이버: 이미 켜져 있음"; else
  docker exec -d $DISC open_manipulator bash -c 'source /opt/ros/jazzy/setup.bash && source /root/ros2_ws/install/setup.bash && ros2 launch open_manipulator_bringup omx_f_follower_ai.launch.py > /tmp/follower.log 2>&1'
  for _ in $(seq 30); do docker exec open_manipulator pgrep -f ros2_control_node >/dev/null && break; sleep 2; done
  if docker exec open_manipulator pgrep -f ros2_control_node >/dev/null; then say "팔 드라이버 켬"; sleep 8; else
    say "팔 드라이버가 안 켜짐 (팔 전원·USB 확인, 컨테이너 /tmp/follower.log) → 데몬은 켜지 않음"; return 2
  fi
fi

# 데몬은 드라이버 프로세스의 RMW·도메인·발견 범위를 복사한다 (arm_daemon.sh)
say "팔 데몬: $(docker exec open_manipulator bash /root/ts_sim/scripts/arm_daemon.sh start 2>&1 | grep -E '켜짐|켜져|켜지지' | head -1)"

envs=$(docker exec open_manipulator bash -c 'tr "\0" "\n" < /proc/$(pgrep -f ros2_control_node | head -1)/environ | grep -E "^(RMW_IMPLEMENTATION|ROS_DOMAIN_ID)="' 2>/dev/null)
rmw=$(echo "$envs" | sed -n 's/^RMW_IMPLEMENTATION=//p'); dom=$(echo "$envs" | sed -n 's/^ROS_DOMAIN_ID=//p')
# 9092 는 LIMO 의 Tailscale 주소에만 묶는다 (학교 와이파이에서 못 붙게, 11/19 메인 요청). 주소를 못 구하면 rb9092.sh 가 127.0.0.1 로
tsip=$(ip -4 -o addr show tailscale0 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | head -1)
say "rosbridge 9092: $(docker exec $DISC -e RB_RMW=${rmw:-rmw_fastrtps_cpp} -e RB_DOMAIN=${dom:-$TSDOM} -e RB_ADDR=$tsip physical_ai_server bash /root/rb9092.sh start 2>&1 | head -1 | cut -c1-90)"

# 손목 카메라: /dev/v4l/by-id 고정 이름으로 찾고 (번호는 꽂는 순서·Orbbec 에 따라 바뀜, 11/18 video2 → video0), 없으면 장치 이름으로. 컨테이너에는 실제 장치 경로를 넘긴다
dev=""; for f in /dev/v4l/by-id/*USB_2.0_Camera*-video-index0 /dev/v4l/by-id/*USB_2.0_Camera*index0; do [ -e "$f" ] && { dev=$(readlink -f "$f"); break; }; done; [ -n "$dev" ] || dev=$(for v in /sys/class/video4linux/video*; do grep -q "USB 2.0 Camera" "$v/name" 2>/dev/null && [ "$(cat "$v/index")" = 0 ] && echo /dev/$(basename "$v"); done | head -1)
if [ -z "$dev" ]; then say "손목 카메라를 못 찾음 (USB 확인) → 노드는 /dev/video0 으로 켜 둠"; dev=/dev/video0; fi
say "손목 카메라 노드 ($dev): $(docker exec $DISC -e RB_DOMAIN=${dom:-$TSDOM} -e WV_DEV=$dev physical_ai_server bash /root/ts_vision/scripts/wrist_vision.sh start 2>&1 | head -1)"
say "===== 팔 쪽 끝"
}

arm_up || say "팔 쪽 일부가 안 켜짐 (위 줄) → 센서·앱 컨테이너는 그래도 켠다"
if [ "${1:-up}" = arm ]; then say "===== 끝 (arm: 센서·앱 컨테이너는 건너뜀)"; exit 0; fi
J=$HOME/limo_jazzy/docker/limo_jazzy.sh
if [ -f "$J" ]; then say "센서·앱 컨테이너: limo_jazzy.sh boot"; bash "$J" boot; say "limo_jazzy.sh boot 끝 (종료 코드 $?)"
else say "$J 없음 → 센서·앱 컨테이너는 켜지 않음 (Jazzy 이전 전)"; fi
say "===== 끝"
