#!/usr/bin/env python3
"""LIMO 호스트에서 돈다 (손목 카메라 /dev/video2, python3 + cv2). 팔이 움직였다가 멈추면 한 장 찍어 (/tmp/snap.jpg)
visual_align.servo 한 걸음을 계산해 JSON 한 줄로 찍는다. 팔 명령은 보내지 않는다 (ROS MCP 가 보낸다).
usage: python3 wrist_snap.py <dx 옮긴 양 m> <joint1 돌린 양 rad> [기다릴 최대 초=25] [teach.json] [state.json]
  먼저 이 스크립트를 켜고 → MCP 로 high 자세 traj 를 보낸다. 새 접시 위치로 처음 볼 때는 state.json 을 지운다.
"""
import cv2, sys, time, json, os, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import visual_align as v
u = [float(sys.argv[1]), float(sys.argv[2])]; tmax = float(sys.argv[3]) if len(sys.argv) > 3 else 25.0
c = cv2.VideoCapture('/dev/video2', cv2.CAP_V4L2); c.set(3, 640); c.set(4, 480); c.set(cv2.CAP_PROP_BUFFERSIZE, 1)
t0 = time.time(); prev = None; moved = False; still = 0; f = None; bad = 0
while time.time() - t0 < tmax:
    ok, f = c.read()
    if not ok:
        bad += 1; time.sleep(0.1); continue
    g = cv2.cvtColor(cv2.resize(f, (160, 120)), cv2.COLOR_BGR2GRAY).astype(np.int16)
    d = 0.0 if prev is None else float(np.abs(g - prev).mean()); prev = g
    if d > 4.0: moved = True; still = 0
    elif moved and d < 1.5:
        still += 1
        if still >= 25 and v.plate_feature(f) is not None: break     # 약 1 s 멈춤 + 접시가 보임 (든 자세가 아님)
    time.sleep(0.02)
if f is None:
    print(json.dumps({'ok': False, 'why': 'camera read failed %d' % bad})); sys.exit(1)
cv2.imwrite('/tmp/snap.jpg', f)
HERE = os.path.dirname(os.path.abspath(__file__))
t = json.load(open(sys.argv[4] if len(sys.argv) > 4 else os.path.join(HERE, '..', 'config', 'visual_teach', 'plate_1.json')))
sp = sys.argv[5] if len(sys.argv) > 5 else '/tmp/servo_state.json'
st = json.load(open(sp)) if os.path.exists(sp) else None
out, st = v.servo(t, st, f, u)
if st: json.dump(st, open(sp, 'w'))
out['t_s'] = round(time.time() - t0, 1); out['moved'] = moved; out['bad_reads'] = bad
print(json.dumps(out, ensure_ascii=False))
