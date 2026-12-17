#!/usr/bin/env python3
"""손목 카메라를 정해진 간격으로 찍어 /tmp/vb/NNN.jpg 와 /tmp/vb/times.txt (시작부터 초) 에 남긴다. 팔 동작 중 무엇이 보였는지 나중에 본다.
어디서: 카메라를 쓸 수 있는 곳 (LIMO 호스트 또는 physical_ai_server). 손목 노드(wrist_vision_node)가 카메라를 쥐고 있으면 먼저
  wrist_vision.sh stop. 장치는 WV_DEV (기본 /dev/video0, 번호가 바뀌므로 /dev/v4l/by-id/*USB_2.0_Camera*-video-index0 의 실제 경로).
usage: WV_DEV=/dev/video0 python3 cam_burst.py <초> [간격 s=0.2]   → 이어서 cam_still.py 로 멈춘 장면만 추림
"""
import cv2, sys, time, os, shutil
dur = float(sys.argv[1]); step = float(sys.argv[2]) if len(sys.argv) > 2 else 0.2
shutil.rmtree('/tmp/vb', ignore_errors=True); os.makedirs('/tmp/vb')
c = cv2.VideoCapture(os.environ.get('WV_DEV', '/dev/video0'), cv2.CAP_V4L2); c.set(3, 640); c.set(4, 480)
c.set(cv2.CAP_PROP_BUFFERSIZE, 1)
for _ in range(8): c.read()
t0 = time.time(); i = 0
with open('/tmp/vb/times.txt', 'w') as tf:
    tf.write('t0 %.3f\n' % t0)
    while time.time() - t0 < dur:
        ts = time.time()
        for _ in range(2): ok, f = c.read()
        if ok:
            cv2.imwrite('/tmp/vb/%03d.jpg' % i, f); tf.write('%03d %.2f\n' % (i, time.time() - t0)); tf.flush(); i += 1
        time.sleep(max(0.0, step - (time.time() - ts)))
