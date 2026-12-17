#!/usr/bin/env python3
"""가구 '저장 자리 (prior)' 규칙 시험 (furniture_prior.py, 11/26). ROS·Webots 없음, 실물 라이다 녹화 (11/25 두 장) 로.

  python3 test_furniture_prior.py

A. 맞는 저장 자리 -> 첫 장부터 옆면 하나로 식기함·식탁 확인, hits_min 장이면 확정 (LIMO 가 map 원점에 있을 때와 다른 자리일 때 둘 다)
B. 저장 자리를 1 m 옮김 (앞·뒤·옆 네 쪽) -> 창 밖이라 안 받음, looks 번 뒤 '옮겨진 것 같음' (넓게 찾기로 넘어감)
C. 엉뚱한 것 (검은 하드 케이스·선반·벽·의자 덩어리) 자리에 저장 자리를 둠 -> 어느 종류·방향으로도 안 받음
D. 종류를 바꿔 둠 (식기함 자리에 식탁, 식탁 자리에 식기함) -> 반사 색이 달라 안 받음. 방향이 45° 다르면 안 받음
E. 확인 흐름: 제안 -> accept (고친 값 반영) / 취소 / 다른 제안 번호 / 오래된 제안, 지도 파일 저장 -> 다시 읽기 (map 틀 값 같음)
"""
import math
import os
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import furniture_prior as fp  # noqa: E402
import geom_detect as gd  # noqa: E402
import test_real_replay as rr  # noqa: E402

DIRS = [os.path.join(rr.REAL_1125, d) for d in ('20261125_161744', '20261125_162721')]
# 11/25 실물 (LIMO 틀, test_real_replay 기대값 + 판별 방향)
TRUE = [{'key': 'holder', 'kind': 'holder', 'center': [1.50, 0.51], 'yaw': math.radians(81), 'dims': [0.60, 0.40], 'number': None},
        {'key': 'table1', 'kind': 'table', 'center': [2.90, -0.58], 'yaw': math.radians(-8), 'dims': [0.65, 0.61], 'number': 1}]
res = []


def check(name, ok, detail=''):
    res.append(bool(ok))
    print('%s  %s  %s' % ('PASS' if ok else 'FAIL', name, detail))


def frames():
    out = []
    for d in DIRS:
        a0, inc, r, inten = rr.load(d)
        out.append(gd.detect(a0, inc, r, 0.103, inten=inten))
    return out


def in_map(priors, robot):
    """LIMO 틀 자리 -> LIMO 가 robot (map) 에 있을 때의 map 자리."""
    return [dict(p, center=list(fp.compose(robot, (p['center'][0], p['center'][1], p['yaw']))[:2]),
                 yaw=fp.compose(robot, (p['center'][0], p['center'][1], p['yaw']))[2]) for p in priors]


def run_vote(dets, priors_map, robot, looks=1, per_look=10):
    """한 번 볼 때 per_look 장 (녹화 두 장을 번갈아) 을 looks 번 -> PriorVote."""
    v = fp.PriorVote(priors_map)
    for _ in range(looks):
        for i in range(per_look):
            det = dets[i % len(dets)]
            v.frame(robot, fp.match_frame(gd, det, [fp.to_robot(p, robot) for p in priors_map], gd.DEFAULT_SPEC))
    return v


def main():
    if not all(os.path.isdir(d) for d in DIRS):
        print('녹화 폴더 없음: %s' % DIRS)
        return 1
    dets = frames()
    spec = gd.DEFAULT_SPEC

    # A. 맞는 저장 자리
    for robot in ((0.0, 0.0, 0.0), (1.2, -2.0, math.radians(37))):
        P = in_map(TRUE, robot)
        for i, det in enumerate(dets):
            m = fp.match_frame(gd, det, [fp.to_robot(p, robot) for p in P], spec)
            check('A 한 장 (%s, LIMO %s): 식기함·식탁 둘 다 저장 자리에서' % (os.path.basename(DIRS[i]), robot[:2]),
                  set(m) == {'holder', 'table1'} and all(x['how'] in ('side', 'corner', 'side1') for x in m.values()),
                  ', '.join('%s %s %.2f m %.0f° (%s)' % (k, x['how'], x['d'], x['dyaw_deg'], x['by']) for k, x in m.items()))
        v = fp.PriorVote(P)
        for n in range(fp.DEFAULTS['hits_min']):
            det = dets[n % 2]
            v.frame(robot, fp.match_frame(gd, det, [fp.to_robot(p, robot) for p in P], spec))
        c = v.confirmed()
        check('A hits_min (%d) 장만에 둘 다 확정 (LIMO %s)' % (fp.DEFAULTS['hits_min'], robot[:2]), set(c) == {'holder', 'table1'},
              ', '.join('%s 옮김 %.3f m' % (k, r['moved_m']) for k, r in c.items()))
        tb = c.get('table1')
        check('A 식탁 방향은 저장 방향 쪽 가지 (90° 뒤집힘 없음)',
              tb is not None and abs(fp.wrap(tb['yaw'] - P[1]['yaw'])) < math.radians(10),
              '%.0f° (저장 %.0f°)' % (math.degrees(tb['yaw']) if tb else float('nan'), math.degrees(P[1]['yaw'])))

    # B. 1 m 옮긴 저장 자리 -> 안 받음, 옮겨진 것 같음
    for dx, dy in ((1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)):
        P = [dict(p, center=[p['center'][0] + dx, p['center'][1] + dy]) for p in TRUE]
        v = run_vote(dets, P, (0.0, 0.0, 0.0), looks=fp.DEFAULTS['looks'])
        check('B 1 m 옮김 (%+.0f, %+.0f): 둘 다 안 받음 -> 옮겨진 것 같음' % (dx, dy), set(v.missing()) == {'holder', 'table1'},
              '맞은 장: ' + ', '.join('%s %d' % (k, len(h)) for k, h in v.hits.items()))
    P = [dict(TRUE[0], center=[TRUE[0]['center'][0] + 0.7, TRUE[0]['center'][1]]), TRUE[1]]
    v = run_vote(dets, P, (0.0, 0.0, 0.0))
    check('B 식기함만 0.7 m 옮김: 식탁은 확정, 식기함만 옮겨짐', v.missing() == ['holder'] and 'table1' in v.confirmed(), str(v.missing()))

    # C. 엉뚱한 것 자리 (덩어리·직선, 진짜 가구 0.6 m 밖) 에 저장 자리 -> 어떤 방향으로도 안 받음
    spots = []
    for d in DIRS:
        a0, inc, r, inten = rr.load(d)
        a, rg, Pxy = gd.scan_xy(a0, inc, r, 0.103)
        I = np.asarray(inten, float)
        for c in gd.clusters(a, rg, Pxy):
            q = Pxy[c].mean(axis=0)
            if all(math.hypot(q[0] - t['center'][0], q[1] - t['center'][1]) > fp.DEFAULTS['radius_m'] + 0.1 for t in TRUE):
                spots.append((float(q[0]), float(q[1]), float(np.median(I[c]))))
    dark = [s for s in spots if s[2] < 12]
    bad, n = [], 0
    for sx, sy, refl in spots:
        for kind, dims in (('holder', [0.60, 0.40]), ('table', [0.65, 0.61])):
            for yd in range(0, 180, 30):
                for off in (0.0, 0.25):        # 덩어리 자체 / 그 뒤 (가구 가운데는 보이는 면 뒤)
                    pr = {'key': 'x', 'kind': kind, 'center': [sx * (1 + off / max(0.1, math.hypot(sx, sy))), sy * (1 + off / max(0.1, math.hypot(sx, sy)))],
                          'yaw': math.radians(yd), 'dims': dims}
                    for det in dets:
                        n += 1
                        if fp.match_frame(gd, det, [pr], spec):
                            bad.append((kind, round(sx, 2), round(sy, 2), yd, refl))
    check('C 엉뚱한 것 %d 곳 (검은 덩어리 %d 곳, 하드 케이스 약 (1.0, +1.9) 포함) x 종류 x 방향 = %d 번: 하나도 안 받음' % (len(spots), len(dark), n),
          not bad and any(abs(s[0] - 1.0) < 0.3 and abs(s[1] - 1.9) < 0.3 for s in dark), str(bad[:5]))

    # D. 종류를 바꿔 둠 / 방향 45° 다름
    swap = [{'key': 'x1', 'kind': 'table', 'center': [1.62, 0.48], 'yaw': math.radians(-8), 'dims': [0.65, 0.61]},
            {'key': 'x2', 'kind': 'holder', 'center': [2.79, -0.57], 'yaw': math.radians(82), 'dims': [0.60, 0.40]}]
    got = [fp.match_frame(gd, det, swap, spec) for det in dets]
    check('D 식기함 자리에 식탁·식탁 자리에 식기함 (길이로는 맞음): 반사 색이 달라 안 받음', not any(got), str(got))
    rot = [dict(p, yaw=p['yaw'] + math.radians(45)) for p in TRUE]
    got = [fp.match_frame(gd, det, rot, spec) for det in dets]
    check('D 방향 45° 다른 저장 자리: 안 받음', not any(got), str(got))
    small = [dict(TRUE[0], dims=[0.45, 0.30])]
    got = [fp.match_frame(gd, det, small, spec) for det in dets]
    check('D 저장 크기가 종류 크기와 다름 (45x30): 안 받음', not any(got), str(got))

    # E. 확인 흐름 + 지도 파일
    items = [fp.proposal_item('holder', 'holder', 1.5, 0.5, math.radians(81), [0.6, 0.4], 9, 40, 10),
             fp.proposal_item('table1', 'table', 2.9, -0.58, math.radians(-8), [0.65, 0.61], 7, 40, 10, number=1)]
    prop = {'id': 'p1', 't': 1000.0, 'items': items}
    ok, why = fp.apply_confirm(prop, {'accept': True, 'proposal_id': 'p1', 'corrections': {'table1': {'x': 3.0, 'yaw_deg': 0}}}, now=1010.0)
    check('E accept + 고친 값 (식탁 x 3.0, 0°)', ok is not None and ok[1]['x'] == 3.0 and abs(ok[1]['yaw']) < 1e-9 and ok[1]['corrected'], why)
    check('E 취소 -> 저장 안 함', fp.apply_confirm(prop, {'accept': False}, now=1010.0)[0] is None)
    check('E 다른 제안 번호 -> 안 받음', fp.apply_confirm(prop, {'accept': True, 'proposal_id': 'old'}, now=1010.0)[0] is None)
    check('E 오래된 제안 (ttl 넘음) -> 안 받음', fp.apply_confirm(prop, {'accept': True}, now=1000.0 + 601)[0] is None)
    check('E 없는 가구를 고침 -> 안 받음', fp.apply_confirm(prop, {'accept': True, 'corrections': {'table9': {'x': 1}}}, now=1010.0)[0] is None)
    one = {'id': 'p2', 't': 1000.0, 'items': items[:1]}
    check('E 식탁 없는 제안은 저장 안 함', fp.apply_confirm(one, {'accept': True}, now=1010.0)[0] is None)
    with tempfile.TemporaryDirectory() as tmp:
        poses = os.path.join(tmp, 'poses.yaml')
        open(poses, 'w').write('poses:\n  home: [0.4, -0.3, 0.5]\n')
        mp = os.path.join(tmp, 'map.yaml')
        fp.save_map(mp, fp.map_doc(ok, fp.home_of(poses)))
        fp.save_map(mp, fp.map_doc(ok, fp.home_of(poses)))
        back, meta = fp.load_map(mp, poses)
        err = max(max(abs(b['center'][0] - o['x']), abs(b['center'][1] - o['y']), abs(fp.wrap(b['yaw'] - o['yaw']))) for b, o in zip(back, ok))
        check('E 저장 -> 다시 읽기: map 틀 값 같음 (출발 자리 (0.4, -0.3, 29°) 기준 저장), 시각·.bak',
              err < 1e-3 and meta.get('saved') and os.path.exists(mp + '.bak'), 'err %.5f, saved %s' % (err, meta.get('saved')))
    print('결과: %d/%d 통과' % (sum(res), len(res)))
    return 0 if all(res) else 1


if __name__ == '__main__':
    sys.exit(main())
