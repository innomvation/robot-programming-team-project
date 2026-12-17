#!/usr/bin/env python3
"""손목 카메라 브래킷을 늘릴 수 있게 그리퍼 메시를 두 조각으로 나눈다 (한 번만 돌리면 됨, 결과 STL 은 저장소에 있음).

입력: protos/meshes/omx_f/follower_06_pan_Revised.stl (ROBOTIS OMX-F, mm, link5 프레임)
출력: follower_06_pan_base.stl        z < 19 mm 삼각형 (그리퍼 몸통 + 지지대 아래쪽)
      follower_06_pan_camera_head.stl z > 19 mm 삼각형 (지지대 위쪽 + 카메라 머리)
z 16~22 mm 에는 꼭짓점이 없다 (곧은 지지대 = 긴 삼각형뿐). 19 mm 를 가로지르는 삼각형 33 개(지지대 옆면)는 버리고,
OmxFArm.proto 가 그 자리에 늘어난 길이만큼 상자(지지대)를 그린다. 그래서 연장 길이는 proto 필드 하나로 바뀐다.
"""
import os
import struct
import sys

D = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'protos', 'meshes', 'omx_f')
CUT = 19.0


def main():
    b = open(os.path.join(D, 'follower_06_pan_Revised.stl'), 'rb').read()
    n = struct.unpack('<I', b[80:84])[0]
    lo, hi, cross = [], [], 0
    for i in range(n):
        rec = b[84 + 50 * i:84 + 50 * (i + 1)]
        v = struct.unpack('<12f', rec[:48])
        zs = (v[5], v[8], v[11])
        if max(zs) < CUT:
            lo.append(rec)
        elif min(zs) > CUT:
            hi.append(rec)
        else:
            cross += 1
    for name, recs in (('follower_06_pan_base.stl', lo), ('follower_06_pan_camera_head.stl', hi)):
        with open(os.path.join(D, name), 'wb') as f:
            f.write(('split of follower_06_pan_Revised.stl at z %.0f mm' % CUT).encode().ljust(80, b' '))
            f.write(struct.pack('<I', len(recs)))
            f.write(b''.join(recs))
    print('base %d, camera head %d, dropped (bracket side walls) %d of %d' % (len(lo), len(hi), cross, n))
    return 0


if __name__ == '__main__':
    sys.exit(main())
