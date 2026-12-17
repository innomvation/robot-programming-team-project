#!/bin/bash
# 데스크탑에서 한 번에: 손목 카메라 노드(YOLO + 화면 맞추기 + pick)를 LIMO 의 physical_ai_server 컨테이너에 올리고 켠다.
# 컨테이너를 새로 만들어 안의 것이 사라졌을 때도 이것 하나로 되살린다 (팔 데몬 쪽은 deploy_arm_daemon.sh). 설명: docs/setup/arm_daemon.md 9-11.
# usage (데스크탑 저장소 어디서나):
#   scripts/deploy_wrist_vision.sh          올리기 + 모델 확인(없으면 백업에서 되살림) + 노드 다시 켜기 + 확인
#   scripts/deploy_wrist_vision.sh check    확인만
#   scripts/deploy_wrist_vision.sh stop     노드 끄기 (손목 카메라를 다른 프로그램이 써야 할 때)
# 하는 일:
#   - 이 패키지의 scripts·config 를 LIMO ~/ts_vision_src → 컨테이너 /root/ts_vision 에 덮어 쓴다
#   - LIMO 에서 기록한 기준 파일(config/visual_teach)은 덮어쓰지 않는다: 먼저 LIMO ~/ts_vision_teach 로 꺼내 두고, 올린 뒤 다시 넣는다
#     (그래서 컨테이너가 새로 만들어져도 기준이 LIMO 본체 디스크에 남아 있다)
#   - YOLO 모델·ultralytics(/tmp/wy_yolo) 가 컨테이너에 없으면 LIMO ~/ts_models/wy_yolo_backup_1118 에서 복사
#   - 손목 카메라 번호를 이름으로 찾아 (11/18: video2 → video0 으로 바뀜) 노드를 다시 켠다
# 안 하는 일: 팔이 움직이는 중이면 노드를 다시 켜지 않는다 (pick 이 중간에 끊긴다). apt/dpkg/pip 안 씀. 파일을 지우지 않는다 (덮어쓰기만).
set -euo pipefail
LIMO=${LIMO:-wego@100.74.196.60}
SSH=${SSH:-tailscale ssh}
PKG=$(cd "$(dirname "$0")/.." && pwd)
MODE=${1:-up}
C=physical_ai_server
r() { $SSH "$LIMO" "$@"; }

check() {
  echo "== 확인"
  r "docker exec $C bash -c 'bash /root/ts_vision/scripts/wrist_vision.sh status; ls /root/ts_vision/config/visual_teach | tr \"\n\" \" \"; echo; ls /tmp/wy_yolo/models/*.pt | wc -l | sed \"s/\$/ 개 모델/\"; grep -v -E \"half|WARNING\" /tmp/wrist_vision.log | tail -2 | cut -c1-160'" || true
  r "docker exec $C bash -c 'source /opt/ros/jazzy/setup.bash; export FASTDDS_BUILTIN_TRANSPORTS=UDPv4; timeout 6 ros2 topic echo --once /ts/arm/vision --field data' | head -c 240; echo" \
    || echo "/ts/arm/vision 을 못 받음 (노드가 막 켜져 모델을 올리는 중이면 10 s 뒤 다시: $0 check)"
}

case "$MODE" in
  check) check; exit 0 ;;
  stop) r "docker exec $C bash /root/ts_vision/scripts/wrist_vision.sh stop"; exit 0 ;;
  up) ;;
  *) sed -n 2,7p "$0"; exit 2 ;;
esac

echo "== LIMO 연결 ($LIMO)"
r "docker exec $C true && echo ok" || { echo "LIMO 또는 $C 컨테이너에 닿지 않음"; exit 1; }
if r 'docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py status 2>/dev/null | grep -q "^busy: True"'; then
  echo "팔이 움직이는 중 → 그만둠 (끝난 뒤 다시 실행)"; exit 3
fi

echo "== 올리기 전 백업 (LIMO ~/ts_backup)"
stamp=$(date +%Y%m%d_%H%M%S)
r "mkdir -p ~/ts_backup; docker exec $C test -d /root/ts_vision && docker exec $C tar -C /root -czf - ts_vision > ~/ts_backup/${stamp}_vision_$C.tgz; [ -d ~/ts_vision_teach ] && tar -C ~ -czf ~/ts_backup/${stamp}_vision_teach.tgz ts_vision_teach; ls ~/ts_backup | grep ${stamp} | tr '\n' ' '; echo"
echo "== 코드 올리기 → LIMO ~/ts_vision_src → $C:/root/ts_vision"
tar -C "$PKG" --exclude=__pycache__ -czf - scripts config | r 'mkdir -p ~/ts_vision_src ~/ts_vision_teach && tar -C ~/ts_vision_src -xzf - && echo "LIMO ~/ts_vision_src 갱신"'
# LIMO 에서 기록한 기준을 먼저 꺼내 둔다 (있으면). 그다음 코드를 덮어 쓰고, 꺼내 둔 기준을 다시 넣는다 → 저장소의 옛 기준이 새 기준을 덮지 않는다
r "docker exec $C test -d /root/ts_vision/config/visual_teach && docker cp $C:/root/ts_vision/config/visual_teach/. ~/ts_vision_teach/ && echo \"기준 파일을 LIMO ~/ts_vision_teach 로 꺼내 둠: \$(ls ~/ts_vision_teach | tr '\n' ' ')\" || echo '컨테이너에 기준 파일이 없음 (처음이거나 새로 만든 컨테이너) → LIMO ~/ts_vision_teach 의 것을 씀'"
r "docker exec $C mkdir -p /root/ts_vision && docker cp ~/ts_vision_src/. $C:/root/ts_vision/ && docker cp ~/ts_vision_teach/. $C:/root/ts_vision/config/visual_teach/ && echo '컨테이너 /root/ts_vision 갱신 (기준은 LIMO 에서 기록한 것 유지)'"

echo "== YOLO 모델·라이브러리"
if r "docker exec $C bash -c 'ls /tmp/wy_yolo/models/*.pt >/dev/null 2>&1 && test -d /tmp/wy_yolo/pylib/ultralytics'"; then
  echo "컨테이너에 있음"
else
  r "test -d ~/ts_models/wy_yolo_backup_1118 && docker exec $C mkdir -p /tmp/wy_yolo && docker cp ~/ts_models/wy_yolo_backup_1118/. $C:/tmp/wy_yolo/ && echo '백업(~/ts_models/wy_yolo_backup_1118)에서 되살림'" \
    || { echo "모델 백업이 LIMO 에 없음 → 데스크탑에서 다시 올려야 함"; exit 4; }
fi
r "docker exec $C bash -c 'cd /root/ts_vision/scripts && /opt/venv/bin/python -c \"import visual_req as v; v.grasp(\\\"t\\\", \\\"plate_1\\\", 0.03, 0.0, \\\"put\\\"); print(\\\"요청 만들기 OK (컨테이너 python)\\\")\"'"

echo "== 노드 다시 켜기"
r 'dev=""; for f in /dev/v4l/by-id/*USB_2.0_Camera*-video-index0 /dev/v4l/by-id/*USB_2.0_Camera*index0; do [ -e "$f" ] && { dev=$(readlink -f "$f"); break; }; done; [ -n "$dev" ] || dev=$(for v in /sys/class/video4linux/video*; do grep -q "USB 2.0 Camera" "$v/name" 2>/dev/null && [ "$(cat "$v/index")" = 0 ] && echo /dev/$(basename "$v"); done | head -1); echo "손목 카메라: ${dev:-(못 찾음, /dev/video0 으로)}"; docker exec physical_ai_server bash /root/ts_vision/scripts/wrist_vision.sh stop; docker exec -e WV_DEV=${dev:-/dev/video0} physical_ai_server bash /root/ts_vision/scripts/wrist_vision.sh start'
sleep 10
check
