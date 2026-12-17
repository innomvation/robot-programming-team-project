#!/usr/bin/env python3
"""실물 라이다 녹화로 가구 찾기 판별 (geom_detect.detect + finder_pick, ts_furniture_finder 와 같은 코드) 을 다시 돌린다. ROS 없음.

  python3 test_real_replay.py                       # 기본: 11/25 실물 두 장 (~/Desktop/limo_sensors) 을 기대값과 비교
  python3 test_real_replay.py 폴더 [폴더 ...]       # scan.json (ranges, intensities) 또는 meta.json ('scan') 이 있는 폴더

11/25 실물 두 장 기대 (LIMO 틀, 영상·사진으로 확인): 식기함 가운데 약 (1.5, +0.5) (검은 옆면 반사 약 11),
식탁 가운데 약 (2.9, -0.6) (흰 옆면 반사 약 42). 그 밖의 것 (선반·벽·검은 하드 케이스·의자) 은 판별하지 않아야 한다.
"""
import glob
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import geom_detect as gd  # noqa: E402

REAL_1125 = os.path.expanduser('~/Desktop/limo_sensors')
EXPECT_1125 = {'holder': (1.50, 0.51), 'table': (2.90, -0.58)}
NAME = {'holder': '식기함', 'table': '식탁'}


def load(d):
    if os.path.exists(os.path.join(d, 'scan.json')):
        s = json.load(open(os.path.join(d, 'scan.json')))
        return s['angle_min'], s['angle_increment'], np.asarray(s['ranges'], float), s.get('intensities')
    s = json.load(open(os.path.join(d, 'meta.json')))['scan']
    return s['angle_min'], s.get('inc', s.get('angle_increment')), np.asarray(s['ranges'], float), s.get('intensities')


def run(d):
    a0, inc, r, inten = load(d)
    det = gd.detect(a0, inc, r, 0.103, inten=inten)
    picks, pend = gd.finder_pick(det)
    return picks, pend, det


def main(argv):
    dirs = argv or sorted(glob.glob(os.path.join(REAL_1125, '2026*')))
    if not dirs:
        print('녹화 폴더 없음: %s' % REAL_1125)
        return 1
    bad = 0
    for d in dirs:
        picks, pend, det = run(d)
        print('== %s: %s (다가가 볼 후보 %d)' % (os.path.basename(d.rstrip('/')),
              ', '.join('%s (%.2f, %+.2f)' % (NAME[k], c['center'][0], c['center'][1]) for k, c in picks) or '판별 없음', len(pend)))
        for x in gd.describe(det, show_rejects=False):
            print('   ' + x.replace('\n', '\n   '))
        if not argv:                       # 기본 11/25 두 장: 기대값과 비교
            kinds = [k for k, _ in picks]
            for k, (ex, ey) in EXPECT_1125.items():
                got = [c for k_, c in picks if k_ == k]
                if len(got) != 1 or math.hypot(got[0]['center'][0] - ex, got[0]['center'][1] - ey) > 0.15:
                    print('   실패: %s 기대 (%.2f, %+.2f) 에서 15 cm 안 하나' % (NAME[k], ex, ey))
                    bad += 1
            if len(kinds) != 2:
                print('   실패: 판별 %d 개 (식기함 1 + 식탁 1 이어야 함)' % len(kinds))
                bad += 1
    if not argv:
        print('결과: %s' % ('통과' if bad == 0 else '실패 %d' % bad))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
