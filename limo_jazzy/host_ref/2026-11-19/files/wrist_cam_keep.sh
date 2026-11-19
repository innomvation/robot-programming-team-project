#!/bin/bash
# 카메라 설정 유지: 30초마다 확인, 풀려 있으면 다시 적용
# - 손목 카메라(/dev/video2): 수동 노출(값은 ~/.wrist_cam_exposure, 없으면 100), 프레임 속도 고정, 60 Hz
# - 본체 카메라(Dabai DC1): 60 Hz만 (노출은 자동 그대로)
LOG=/tmp/wrist_cam_keep.log
DX="docker exec open_manipulator"
while true; do
  EXP=$(cat ~/.wrist_cam_exposure 2>/dev/null || echo 100)
  if $DX test -e /dev/video2 2>/dev/null; then
    CUR=$($DX v4l2-ctl -d /dev/video2 -C auto_exposure,exposure_time_absolute 2>/dev/null)
    AE=$(echo "$CUR" | awk -F': ' '/auto_exposure/{print $2+0}')
    ET=$(echo "$CUR" | awk -F': ' '/exposure_time_absolute/{print $2+0}')
    if [ "$AE" != "1" ] || [ "$ET" != "$EXP" ]; then
      $DX v4l2-ctl -d /dev/video2 -c power_line_frequency=2 -c exposure_dynamic_framerate=0 -c auto_exposure=1 -c exposure_time_absolute=$EXP \
        && echo "$(date '+%F %T') 손목 적용 (이전 ae=$AE et=$ET → $EXP)" >> $LOG
    fi
  fi
  for d in /dev/video0 /dev/video1 /dev/video3; do
    $DX v4l2-ctl -d $d --info 2>/dev/null | grep -q "Dabai" || continue
    PL=$($DX v4l2-ctl -d $d -C power_line_frequency 2>/dev/null | awk -F': ' '{print $2+0}')
    [ -z "$PL" ] && continue
    if [ "$PL" != "2" ]; then
      $DX v4l2-ctl -d $d -c power_line_frequency=2 && echo "$(date '+%F %T') 본체 $d 60Hz 적용 (이전 $PL)" >> $LOG
    fi
  done
  sleep 30
done
