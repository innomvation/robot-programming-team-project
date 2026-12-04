#!/bin/bash
# 시연판 스냅샷: 지금 LIMO 에서 돌아가는 우리 코드·설정을 날짜 붙인 폴더에 그대로 얼려 둔다 (LIMO 호스트에서 실행).
#
#   bash snapshot.sh --dry            # 복사할 것 목록·크기만 보여 줌 (아무것도 안 씀)
#   bash snapshot.sh                  # ~/ts_release/demo_MMDD 만들기
#   bash snapshot.sh demo_1210        # 이름 직접
#
# 담는 것 (실행에 필요한 코드·설정만, 로그·녹화·모델 가중치는 뺌):
#   ts_demo/        호스트 ~/ts_demo (BT·Nav2·위치 추정·벽 지도·스크립트, bt/ws 빌드 포함)
#   config_ts_demo/ 호스트 ~/.config/ts_demo (가구 자리 map.yaml, 출발 자리 poses.yaml. localizer_state 는 뺌)
#   ts_vision/      physical_ai_server:/root/ts_vision/{scripts,config} (손목 카메라 노드)
#   ts_sim/         open_manipulator:/root/ts_sim/{scripts,config} (팔 데몬)
#   host_ts_sim/    호스트 ~/ts_sim (limo_boot.sh 등)
#   ts_act/         호스트 ~/physical_ai_tools/docker/workspace/ts_act 의 ts_act_runner.py, ts_act_up.sh
#   limo_jazzy/     limo_jazzy.sh, limo_jazzy.env
#   MANIFEST.md5    위 모든 파일의 md5 (demo_up.sh check 가 지금 파일과 비교)
#   INFO.txt        만든 시각, ts_demo/VERSION, 손목 카메라 장치, ACT 모델 폴더
#   demo.env        시연판을 켤 때 고정할 값 (demo_up.sh 가 읽음)
# 이미 있는 이름이면 덮어쓰지 않고 멈춘다. 만든 뒤에는 읽기 전용(chmod a-w)으로 바꾼다.
set -u
REL=${TS_RELEASE_DIR:-$HOME/ts_release}
DRY=0; NAME=""
for a in "$@"; do case "$a" in --dry) DRY=1 ;; -h|--help) sed -n 2,23p "$0"; exit 0 ;; *) NAME=$a ;; esac; done
NAME=${NAME:-demo_$(date +%m%d)}
OUT=$REL/$NAME
ACT_HOST=$HOME/physical_ai_tools/docker/workspace/ts_act
# 빼는 것: 로그·녹화·사진·백업·캐시 (2 GB 넘음)
EXCL=(--exclude=logs --exclude=rec --exclude=captures --exclude=bags --exclude=runs
      --exclude='*.bak*' --exclude='*.bad*' --exclude=__pycache__ --exclude='*.pyc' --exclude='*.log')
say() { echo "$(date '+%T') $*"; }

[ -e "$OUT" ] && { say "이미 있음: $OUT (덮어쓰지 않음, 다른 이름을 주세요)"; exit 2; }
for c in physical_ai_server open_manipulator; do
  docker exec $c true 2>/dev/null || { say "$c 컨테이너가 안 켜져 있음 → 멈춤"; exit 2; }
done

# 목록: [대상폴더]=원본 (호스트), 컨테이너 것은 따로
list_host() {   # $1 원본 폴더
  tar -C "$1" "${EXCL[@]}" -cf - . 2>/dev/null | tar -tvf - | awk '$1 !~ /^d/ {s+=$3; n++} END {printf "%d 개, %.1f MB\n", n, s/1048576}'
}
list_ct() {     # $1 컨테이너 $2 폴더
  docker exec "$1" bash -c "cd '$2' && tar ${EXCL[*]} -chf - scripts config" 2>/dev/null | tar -tvf - | awk '$1 !~ /^d/ {s+=$3; n++} END {printf "%d 개, %.1f MB\n", n, s/1048576}'
}

if [ "$DRY" = 1 ]; then
  say "[--dry] 만들 폴더: $OUT (디스크 남은 곳: $(df -h "$HOME" | awk 'NR==2 {print $4}'))"
  echo "  ts_demo/         ~/ts_demo                 : $(list_host "$HOME/ts_demo")"
  echo "  config_ts_demo/  ~/.config/ts_demo         : $(ls "$HOME/.config/ts_demo" | grep -vE 'localizer_state|\.bak|\.bad' | tr '\n' ' ')"
  echo "  ts_vision/       physical_ai_server:/root/ts_vision : $(list_ct physical_ai_server /root/ts_vision)"
  echo "  ts_sim/          open_manipulator:/root/ts_sim      : $(list_ct open_manipulator /root/ts_sim)"
  echo "  host_ts_sim/     ~/ts_sim                  : $(list_host "$HOME/ts_sim")"
  echo "  ts_act/          $ACT_HOST : $(ls "$ACT_HOST"/ts_act_runner.py "$ACT_HOST"/ts_act_up.sh 2>&1 | xargs -n1 basename | tr '\n' ' ')"
  echo "  limo_jazzy/      ~/limo_jazzy/docker/limo_jazzy.sh, ~/limo_jazzy/limo_jazzy.env"
  echo "  ts_demo/VERSION: $(cat "$HOME/ts_demo/VERSION" 2>/dev/null)"
  echo "  손목 카메라: $(readlink -f /dev/v4l/by-id/*USB_2.0_Camera*-video-index0 2>/dev/null | head -1)"
  exit 0
fi

set -e
mkdir -p "$OUT"/{ts_demo,config_ts_demo,ts_vision,ts_sim,host_ts_sim,ts_act,limo_jazzy}
say "ts_demo 복사"
tar -C "$HOME/ts_demo" "${EXCL[@]}" -cf - . | tar -C "$OUT/ts_demo" -xf -
say "~/.config/ts_demo 복사 (위치 상태 파일 뺌)"
for f in "$HOME"/.config/ts_demo/*; do
  b=$(basename "$f"); case "$b" in localizer_state*|*.bak*|*.bad*) continue ;; esac
  cp -a "$f" "$OUT/config_ts_demo/"
done
say "손목 카메라 노드 (physical_ai_server) 복사"
docker exec physical_ai_server bash -c "cd /root/ts_vision && tar ${EXCL[*]} -chf - scripts config" | tar -C "$OUT/ts_vision" -xf -
say "팔 데몬 (open_manipulator) 복사"
docker exec open_manipulator bash -c "cd /root/ts_sim && tar ${EXCL[*]} -chf - scripts config" | tar -C "$OUT/ts_sim" -xf -
say "호스트 ~/ts_sim, ACT 실행기, limo_jazzy 복사"
tar -C "$HOME/ts_sim" "${EXCL[@]}" -cf - . | tar -C "$OUT/host_ts_sim" -xf -
cp -a "$ACT_HOST/ts_act_runner.py" "$ACT_HOST/ts_act_up.sh" "$OUT/ts_act/"
cp -a "$HOME/limo_jazzy/docker/limo_jazzy.sh" "$HOME/limo_jazzy/limo_jazzy.env" "$OUT/limo_jazzy/"

CAM=$(readlink -f /dev/v4l/by-id/*USB_2.0_Camera*-video-index0 2>/dev/null | head -1)
{
  echo "만든 시각: $(date '+%F %T')"
  echo "ts_demo/VERSION: $(cat "$HOME/ts_demo/VERSION" 2>/dev/null)"
  echo "손목 카메라: $CAM ($(ls /dev/v4l/by-id/*USB_2.0_Camera*-video-index0 2>/dev/null | head -1))"
  echo "ACT 모델 폴더 (가중치는 복사 안 함, 이 경로가 그대로 있어야 함):"
  grep -oE "/act_[a-z_0-9]+/models" "$ACT_HOST/ts_act_runner.py" | sort -u | sed 's/^/  ts_act_models/'
} > "$OUT/INFO.txt"

# 시연 때 고정할 값. 바꾸려면 이 파일을 고친 새 스냅샷을 만든다 (실험 값이 섞이지 않게)
cat > "$OUT/demo.env" <<EOF
# demo_up.sh 가 읽는 시연판 고정 값 ($(date +%F))
TS_ROS_DOMAIN_ID=53
TS_DISCOVERY=LOCALHOST
WV_DEV_BYID=/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._USB_2.0_Camera_SN0001-video-index0
# BT: 진짜 팔, 집기·놓기 함, 흉내 서버 없음
MOCK=0
ARM_OFF=0
SKIP_PICK=0
TS_ITEMS=
PLACE_MODE=
NAV2_DOCKING=
# 벽 지도 위치 찾기 (ts_demo/nav2/ts_wall_reloc.py) 켜기
WALL_RELOC=1
EOF

say "MANIFEST.md5 만들기"
( cd "$OUT" && find . -type f ! -name MANIFEST.md5 -print0 | sort -z | xargs -0 md5sum ) > "$OUT/MANIFEST.md5"
chmod -R a-w "$OUT"
say "끝: $OUT ($(du -sh "$OUT" | cut -f1), 파일 $(wc -l < "$OUT/MANIFEST.md5") 개, 읽기 전용)"
say "확인: bash $(dirname "$0")/demo_up.sh check $NAME"
