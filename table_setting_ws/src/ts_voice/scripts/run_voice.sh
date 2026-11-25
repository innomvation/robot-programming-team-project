#!/usr/bin/env bash
# 스피커 노드만 실행한다. 기존 노드/드라이버를 끄거나 설치 명령을 실행하지 않는다.
set -eo pipefail
VOICE_PACKAGE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
VOICE_WORKSPACE="$(cd -- "$VOICE_PACKAGE_DIR/../.." && pwd)"
VOICE_FILES="${TS_VOICE_DIR:-$HOME/.local/share/ts_voice}"
VOICE_MODE="${1:-limo}"
if [[ "$VOICE_MODE" != limo && "$VOICE_MODE" != pc ]]; then
  echo '사용법: bash scripts/run_voice.sh [limo|pc]' >&2; exit 2
fi
for voice_command in aplay flock python3; do
  command -v "$voice_command" >/dev/null || { echo "필요한 명령이 없습니다: $voice_command" >&2; exit 1; }
done
mkdir -p "$HOME/.cache/ts_voice"
exec 9>"$HOME/.cache/ts_voice/run.lock"
flock -n 9 || { echo '이 실행기로 시작한 음성 노드가 이미 있습니다.' >&2; exit 1; }
if pgrep -f '[t]s_voice.say_node|[/]say_node([ ]|$)|ros2 run ts_voice [s]ay_node' >/dev/null; then
  echo '이미 say_node가 실행 중입니다. 기존 노드를 그대로 둡니다.' >&2; exit 1
fi
python3 - "$VOICE_FILES" "$VOICE_PACKAGE_DIR" <<'PY'
import sys
from pathlib import Path
sys.path.insert(0, sys.argv[2])
from ts_voice.manifest import load_manifest
phrases, _, warnings = load_manifest(Path(sys.argv[1]).expanduser())
for warning in warnings:
    print(f'경고: {warning}', file=sys.stderr)
print(f'재생 가능한 음성 파일: {len(phrases)}개. 없는 문장은 노드 로그에 남깁니다.')
PY
source /opt/ros/humble/setup.bash
[[ -f "$VOICE_WORKSPACE/install/setup.bash" ]] || { echo '먼저 table_setting_ws에서 colcon build --packages-select ts_voice를 실행하세요.' >&2; exit 1; }
source "$VOICE_WORKSPACE/install/setup.bash"
# 11/24 LIMO 현장: 직접 ALSA 출력은 무음, 사용자 세션 Pulse 출력은 청취 확인.
# NoMachine으로 로그인한 wego 사용자로 실행한다. sudo로 실행하지 않는다.
VOICE_ARGS=(-p "voice_dir:=$VOICE_FILES" -p "alsa_card_name:=''" -p alsa_device:=pulse)
if [[ "$VOICE_MODE" == limo ]]; then
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-53}"
  export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
  VOICE_DDS_PROFILE=/home/wego/limo_jazzy/docker/fastdds_localhost_udp.xml
  if [[ -f "$VOICE_DDS_PROFILE" ]]; then
    export FASTRTPS_DEFAULT_PROFILES_FILE="$VOICE_DDS_PROFILE"
    unset ROS_AUTOMATIC_DISCOVERY_RANGE ROS_LOCALHOST_ONLY
  fi
fi
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} — BT와 같은 값인지 확인하세요."
echo '음성 노드를 실행합니다. /ts/say 문장을 수신합니다.'
exec ros2 run ts_voice say_node --ros-args "${VOICE_ARGS[@]}"
