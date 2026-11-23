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
if pgrep -f '[/ ]say_node([ ]|$)' >/dev/null; then
  echo '이미 say_node가 실행 중입니다. 기존 노드를 그대로 둡니다.' >&2; exit 1
fi
python3 - "$VOICE_FILES" <<'PY'
import json, sys
from pathlib import Path
root = Path(sys.argv[1]).expanduser()
manifest = json.loads((root / 'manifest.json').read_text())
if manifest.get('schema') != 1:
    raise SystemExit('음성 목록 schema가 올바르지 않습니다')
for name in [manifest['fallback'], *manifest['phrases'].values()]:
    if not (root / name).is_file():
        raise SystemExit(f'음성 파일 누락: {name}')
print(f'음성 파일 확인: {len(manifest["phrases"])}개')
PY
source /opt/ros/humble/setup.bash
[[ -f "$VOICE_WORKSPACE/install/setup.bash" ]] || { echo '먼저 table_setting_ws에서 colcon build --packages-select ts_voice를 실행하세요.' >&2; exit 1; }
source "$VOICE_WORKSPACE/install/setup.bash"
VOICE_ARGS=(-p "voice_dir:=$VOICE_FILES")
if [[ "$VOICE_MODE" == pc ]]; then
  VOICE_ARGS+=(-p "alsa_card_name:=''" -p alsa_device:=pulse)
else
  python3 - <<'PY'
from pathlib import Path
text = Path('/proc/asound/cards').read_text().lower()
if not any(name in text for name in ('generalplus', 'usb pnp audio device')):
    raise SystemExit('지원 USB 출력이 없습니다. 스피커 연결과 /proc/asound/cards를 확인하세요.')
PY
fi
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} — BT와 같은 값인지 확인하세요."
echo '음성 노드를 실행합니다. /ts/say 문장을 수신합니다.'
exec ros2 run ts_voice say_node --ros-args "${VOICE_ARGS[@]}"
