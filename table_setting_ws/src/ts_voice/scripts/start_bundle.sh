#!/usr/bin/env bash
# 압축 해제 폴더의 코드/WAV를 사용. 설치나 기존 작업 공간 변경 없이 실행한다.
set -eo pipefail
VOICE_BUNDLE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ "$(id -u)" == 0 ]]; then
  echo 'sudo 없이 NoMachine으로 로그인한 wego 사용자로 실행하세요.' >&2; exit 1
fi
if pgrep -u "$(id -u)" -f '[t]s_voice.say_node|[/]say_node([ ]|$)|ros2 run ts_voice [s]ay_node' >/dev/null; then
  echo '현재 사용자의 음성 노드가 이미 실행 중입니다. 오늘 직접 켠 ts_voice_pulse_test 창이라면 Ctrl+C로 종료한 뒤 다시 실행하세요. 다른 사람이 켠 노드는 담당자와 조율하세요.' >&2
  exit 1
fi
source /opt/ros/humble/setup.bash
export PYTHONPATH="$VOICE_BUNDLE/ts_voice${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-53}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
VOICE_DDS_PROFILE=/home/wego/limo_jazzy/docker/fastdds_localhost_udp.xml
if [[ -f "$VOICE_DDS_PROFILE" ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="$VOICE_DDS_PROFILE"
  unset ROS_AUTOMATIC_DISCOVERY_RANGE ROS_LOCALHOST_ONLY
fi
exec /usr/bin/python3 -c 'from ts_voice.say_node import main; main()' --ros-args \
  -r __node:=ts_voice_live \
  -p "voice_dir:=$VOICE_BUNDLE/ts_voice_wav" -p "alsa_card_name:=''" -p alsa_device:=pulse
