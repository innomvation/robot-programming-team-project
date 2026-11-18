#!/bin/bash
# LIMO 호스트(Humble) 기준값을 **읽기만** 해서 한 폴더에 모은다 -> 데스크탑으로 가져와 Jazzy 설정과 비교.
# 하지 않는 것: apt/dpkg 설치, wego_ws 수정, 프로세스 끄기, 토픽 publish. (git 은 --no-optional-locks 로 인덱스도 안 건드림)
#
# 사용 (LIMO 호스트, wego teleop_launch 가 켜져 있을 때 하면 토픽·파라미터까지 모음):
#   bash ~/limo_jazzy/tools/capture_host_reference.sh            # -> ~/limo_jazzy/host_ref_<날짜시각>/
# 데스크탑으로: scp -r wego@<LIMO>:limo_jazzy/host_ref_* ~/limo_jazzy_ws/host_ref/
set -u
OUT=${1:-$HOME/limo_jazzy/host_ref_$(date +%Y%m%d_%H%M)}
WS=${WEGO_WS:-$HOME/wego_ws}
mkdir -p "$OUT"/files
cd "$OUT" || exit 1
log() { echo "== $*" ; }
run() { echo "\$ $*"; timeout "${T:-15}" bash -c "$*" 2>&1; echo; }

{
log 시스템
run "uname -a; cat /etc/nv_tegra_release 2>/dev/null; lsb_release -ds"
run "docker ps -a --format '{{.Names}}\t{{.Image}}\t{{.Status}}'"
run "docker images --format '{{.Repository}}:{{.Tag}}\t{{.Size}}'"
run "df -h / | tail -1; free -h | head -2"
log 팔 컨테이너 설정 '(네트워크·IPC·장치·마운트)'
run "docker inspect open_manipulator --format 'net={{.HostConfig.NetworkMode}} ipc={{.HostConfig.IpcMode}} pid={{.HostConfig.PidMode}} priv={{.HostConfig.Privileged}} restart={{.HostConfig.RestartPolicy.Name}}'"
run "docker inspect open_manipulator --format '{{json .HostConfig.Devices}} {{json .HostConfig.Binds}} {{json .HostConfig.DeviceCgroupRules}}'"
run "docker exec open_manipulator bash -c 'tr \"\\0\" \"\\n\" < /proc/\$(pgrep -f ros2_control_node | head -1)/environ | grep -E \"RMW|DOMAIN|ZENOH|FASTDDS|FASTRTPS|LOCALHOST\"'"
log 장치
run "ls -l /dev/ttyTHS* /dev/ttyUSB* /dev/ttyACM* /dev/ydlidar* /dev/limo* /dev/ttylimo* 2>/dev/null"
run "ls -l /dev/serial/by-id/ /dev/serial/by-path/ 2>/dev/null"
run "lsusb; lsusb -t"
run "ls -l /etc/udev/rules.d/ /lib/udev/rules.d/ | grep -i -E 'ydlidar|obsensor|orbbec|limo|serial|usb'"
for f in /etc/udev/rules.d/*; do grep -l -i -E 'ydlidar|2bc5|orbbec|limo|10c4|1a86' "$f" >/dev/null 2>&1 && cp "$f" files/ ; done
log 호스트 ROS 프로세스 '(명령줄 그대로)'
run "ps -eo pid,etime,args | grep -E 'ros2|_node|launch|rosbridge|limo|ydlidar|camera|ekf' | grep -v grep"
for p in $(pgrep -f 'teleop_launch.py'); do run "tr '\\0' '\\n' < /proc/$p/environ | grep -E 'ROS|RMW|FASTRTPS|CYCLONE'"; done
log 호스트에 남은 우리 프로그램 '(Jazzy 컨테이너로 옮길 것: 실행기·safe_move·음성)'
run "ps -eo pid,etime,args | grep -E 'demo_runner|safe_move|say_node|ts_voice|lidar_align|align_station' | grep -v grep"
run "ls -la ~/ts_demo ~/ts_sense ~/table_setting_ws/src ~/.local/share/ts_voice ~/.config/ts_demo ~/.config/ts_lidar 2>&1 | head -80"
log 자동 시작 '(호스트 teleop·센서가 부팅 때 저절로 켜지는지: 대시보드 센서활성화 등)'
run "crontab -l"
run "systemctl --user list-unit-files --state=enabled --no-pager; systemctl list-unit-files --state=enabled --no-pager | grep -i -E 'ros|wego|limo|teleop|dashboard|docker'"
run "ls -la ~/.config/autostart /etc/xdg/autostart 2>/dev/null | grep -v -E '^total'"
run "grep -l -i -E 'ros2|teleop|wego' ~/.config/autostart/* /etc/systemd/system/*.service ~/.config/systemd/user/*.service 2>/dev/null"
run "grep -n -E 'ros|ROS_|wego|limo' ~/.bashrc ~/.profile 2>/dev/null"
log 소리 장치 '(ts_voice 컨테이너: /dev/snd, audio 그룹, /proc/asound 카드 이름)'
run "cat /proc/asound/cards; aplay -l; ls -l /dev/snd; getent group audio; id"
run "pgrep -a -f 'pulseaudio|pipewire|wireplumber'"
log 카메라·직렬 고정 이름 '(번호 대신 by-id 로 넘김)'
run "ls -l /dev/v4l/by-id/ /dev/v4l/by-path/ 2>/dev/null; ls -l /dev/video* 2>/dev/null"
run "docker inspect physical_ai_server --format 'net={{.HostConfig.NetworkMode}} ipc={{.HostConfig.IpcMode}} priv={{.HostConfig.Privileged}} restart={{.HostConfig.RestartPolicy.Name}} {{json .HostConfig.Devices}} {{json .HostConfig.Binds}}'"
run "docker inspect open_manipulator physical_ai_server --format '{{.Name}} {{json .Config.Env}}'"
run "ss -ltnp 2>/dev/null | grep -E ':909[0-9]'"
log wego_ws 소스 버전
run "ls $WS/src"
for d in "$WS"/src/*/; do
  [ -d "$d/.git" ] || continue
  n=$(basename "$d")
  echo "-- $n"; git --no-optional-locks -C "$d" log -1 --format='%H %cs %s' 2>&1; git --no-optional-locks -C "$d" remote -v 2>&1 | head -1
  git --no-optional-locks -C "$d" branch --show-current 2>&1
  git --no-optional-locks -C "$d" status --short 2>&1 | head -20
  git --no-optional-locks -C "$d" diff > "files/git_diff_$n.patch" 2>&1
done
for x in $(find "$WS/src" -name package.xml); do echo "$(grep -o '<name>[^<]*' "$x" | head -1 | cut -c7-) $(grep -o '<version>[^<]*' "$x" | cut -c10-)"; done | sort
run "dpkg -l | grep -E 'ros-humble-(robot-localization|rosbridge|navigation2|nav2-bringup|orbbec|ydlidar|teleop)' | awk '{print \$2, \$3}'"
} > report.txt

# 원본 파일 복사 (읽기만). wego 패키지 전체 launch/config/param, 라이다·카메라·EKF 설정, URDF
W=$(find "$WS/src" -maxdepth 3 -type d -name wego | head -1)
if [ -n "$W" ]; then
  mkdir -p files/wego; (cd "$W" && find . -maxdepth 3 \( -name '*.py' -o -name '*.yaml' -o -name '*.xml' -o -name '*.xacro' -o -name '*.urdf' -o -name '*.lua' -o -name '*.rviz' \) -print0 | xargs -0 -I{} cp --parents {} "$OUT/files/wego/")
fi
find "$WS/src" -path '*ydlidar*' -name '*.yaml' -exec cp --parents {} files/ \; 2>/dev/null
find "$WS/src" -path '*limo*' \( -name '*.launch.py' -o -name '*.xacro' -o -name '*.yaml' \) -exec cp --parents {} files/ \; 2>/dev/null
find "$WS/src" \( -iname '*ekf*' -o -iname '*localization*.yaml' \) -name '*.yaml' -exec cp --parents {} files/ \; 2>/dev/null
find "$WS/src" -path '*orbbec_camera/launch*' -iname '*dabai*' -exec cp --parents {} files/ \; 2>/dev/null

# 켜져 있으면 실제 그래프·파라미터·주기 (호스트 Humble 환경 그대로: teleop 과 같은 ROS_LOCALHOST_ONLY 등)
if pgrep -f teleop_launch.py >/dev/null; then
  ( source /opt/ros/humble/setup.bash; source "$WS/install/setup.bash"
    eval "$(tr '\0' '\n' < /proc/$(pgrep -f teleop_launch.py | head -1)/environ | grep -E '^(ROS_DOMAIN_ID|ROS_LOCALHOST_ONLY|RMW_IMPLEMENTATION)=' | sed 's/^/export /')"
    {
    log ROS 그래프
    run "ros2 node list"
    run "ros2 topic list -t"
    for t in /scan /odom /imu /odometry/filtered /camera/color/image_raw /camera/depth/image_raw /camera/depth_registered/points /tf /tf_static /joint_states /cmd_vel; do
      run "ros2 topic info -v $t | grep -E 'Node name|Reliability|Durability|Publisher count|Subscription count'"
    done
    log 주기 '(각 6 s)'
    for t in /scan /odom /imu /odometry/filtered /camera/color/image_raw /camera/depth/image_raw; do
      T=8 run "ros2 topic hz $t --window 50 2>&1 | grep -m3 average"
    done
    run "ros2 topic echo --once /scan --no-arr | head -20"
    run "ros2 topic echo --once /camera/color/camera_info --no-arr"
    } > graph.txt 2>&1
    mkdir -p params
    for n in $(ros2 node list 2>/dev/null); do T=10 timeout 10 ros2 param dump "$n" > "params/$(echo "$n" | tr / _).yaml" 2>&1; done
    ( cd files && T=15 timeout 15 ros2 run tf2_tools view_frames >/dev/null 2>&1 )
  )
else
  echo "teleop_launch 가 안 켜져 있어 토픽·파라미터는 못 모음 (파일만)" > graph.txt
fi
echo "모음: $OUT"; du -sh "$OUT"; ls "$OUT" "$OUT/files" | head -40
