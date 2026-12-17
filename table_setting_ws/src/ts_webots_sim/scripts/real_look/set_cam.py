#!/usr/bin/env python3
"""월드 파일의 OmxFArm { ... } 에 카메라 값 넣기. usage: set_cam.py IN.wbt OUT.wbt PARAMS.json (cam_fit 결과 또는 {"fov":..})"""
import json
import re
import sys

src, out, pj = sys.argv[1:4]
P = json.load(open(pj))
P = P.get('params', P)
fld = {'fov': 'cameraFieldOfView', 'pitch': 'cameraPitch', 'yaw': 'cameraYaw', 'roll': 'cameraRoll', 'noise': 'cameraNoise',
       'exposure': 'cameraExposure', 'ext': 'cameraBracketExtension'}
s = ''.join(' %s %.5f' % (fld[k], v) for k, v in P.items() if k in fld)
if any(k in P for k in ('ox', 'oy', 'oz')):
    s += ' cameraOffset %.5f %.5f %.5f' % (P.get('ox', 0), P.get('oy', 0), P.get('oz', 0))
if P.get('k1') or P.get('k2'):
    s += ' cameraRadial [ %.5f %.5f ]' % (P.get('k1', 0), P.get('k2', 0))
if 'arm_color' in P:
    s += ' armColor %.3f %.3f %.3f' % tuple(P['arm_color'])
w = open(src).read()
w = re.sub(r'cameraBracketExtension [0-9.eE+-]+ ', '', w)
w, n = re.subn(r'OmxFArm \{', 'OmxFArm {' + s, w, count=1)
assert n == 1
open(out, 'w').write(w)
