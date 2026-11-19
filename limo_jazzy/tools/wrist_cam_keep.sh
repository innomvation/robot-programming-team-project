#!/bin/bash
# 호스트 ~/ts_sim/scripts/wrist_cam_keep.sh 의 번호 고정 수정판 (2026-11-19 host_ref 기준 원본은 /dev/video2 로 박혀 있음 -> 부팅마다 번호가 바뀜, 11/18 은 video0).
# 손목 = /dev/v4l/by-id/*USB_2.0_Camera*-index0, 본체 = *Dabai_DC1*-index0 로 찾는다. 컨테이너(open_manipulator) 안에서는 같은 번호로 보이는 경로를 쓴다.
LOG=/tmp/wrist_cam_keep.log
DX="docker exec open_manipulator"
real() { readlink -f "$(ls /dev/v4l/by-id/$1 2>/dev/null | head -1)" 2>/dev/null; }
while true; do
  EXP=$(cat ~/.wrist_cam_exposure 2>/dev/null || echo 100)
  W=$(real '*USB_2.0_Camera*-video-index0')
  if [ -n "$W" ] && $DX test -e "$W" 2>/dev/null; then
    CUR=$($DX v4l2-ctl -d "$W" -C auto_exposure,exposure_time_absolute 2>/dev/null)
    AE=$(echo "$CUR" | awk -F': ' '/auto_exposure/{print $2+0}')
    ET=$(echo "$CUR" | awk -F': ' '/exposure_time_absolute/{print $2+0}')
    if [ "$AE" != "1" ] || [ "$ET" != "$EXP" ]; then
      $DX v4l2-ctl -d "$W" -c power_line_frequency=2 -c exposure_dynamic_framerate=0 -c auto_exposure=1 -c exposure_time_absolute=$EXP \
        && echo "$(date '+%F %T') 손목 $W 적용 (이전 ae=$AE et=$ET -> $EXP)" >> $LOG
    fi
  fi
  B=$(real '*Dabai_DC1*-video-index0')
  if [ -n "$B" ] && $DX test -e "$B" 2>/dev/null; then
    PL=$($DX v4l2-ctl -d "$B" -C power_line_frequency 2>/dev/null | awk -F': ' '{print $2+0}')
    if [ -n "$PL" ] && [ "$PL" != "2" ]; then
      $DX v4l2-ctl -d "$B" -c power_line_frequency=2 && echo "$(date '+%F %T') 본체 $B 60Hz 적용 (이전 $PL)" >> $LOG
    fi
  fi
  sleep 30
done
