#!/usr/bin/env python3
"""물체 지도 처음 값 (config/semmap/objects.yaml) 을 시나리오 배치(scenario_layout.py)에서 만든다.

물체 자세 = 판 가운데 (x, y) + yaw(도, 판의 x 축 = 긴 변 쪽이 지도 +x 일 때 0). 다리 = 판 모서리에서 6 cm 안쪽 종이컵 (월드와 같음).
실물: 방 지도를 만든 뒤 LIMO 로 한 번 둘러보면 semantic_map_node 가 처음 보는 물체로 등록한다 (discover). 또는 이 파일을 실측으로 고친다.
usage: gen_objects.py [--out FILE]
"""
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
import scenario_layout as L  # noqa: E402


def models():
    def legs(sx, sy):
        return [[round(a * (sx / 2 - 0.06), 4), round(b * (sy / 2 - 0.06), 4)] for a in (-1, 1) for b in (-1, 1)]
    return {
        'holder': {'size': [L.H['size_x'], L.H['size_y']], 'top': L.TOP, 'legs': legs(L.H['size_x'], L.H['size_y']),
                   'leg_r': 0.031, 'skirt': os.environ.get('SCEN_SKIRT', '1') == '1'},   # 11/18 리드 정정: 식기함도 가림판(치마) -> 라이다엔 옆면
        # 식탁: 라이다 높이에서 다리가 아니라 곧은 옆면(치마)으로 보인다 (11/18 실물, SCEN_SKIRT=1 월드). 다리 값은 RViz 표시용으로만 남김
        'table': {'size': [L.T['size_x'], L.T['size_y']], 'top': L.T['top'], 'legs': legs(L.T['size_x'], L.T['size_y']),
                  'leg_r': 0.031, 'skirt': os.environ.get('SCEN_SKIRT', '1') == '1'},
        # 11/19 리드: 식탁 두 개를 짧은 변끼리 붙인 것 (130 x 61). 찾기·물체 지도에서만 쓰고 자리는 두 식탁(반쪽)의 자리 1 로 계산
        'table_pair': {'size': [2 * L.T['size_x'], L.T['size_y']], 'top': L.T['top'], 'legs': legs(2 * L.T['size_x'], L.T['size_y']),
                       'leg_r': 0.031, 'skirt': True, 'pair_of': 'table', 'find_only': True},
    }


def nominal():
    """물체 이름 -> 배치 자세 (x, y, yaw도). scenario_layout 의 계산이 쓰는 기준 자세."""
    out = {'holder': (round(sum(L.HOLDER_X) / 2, 4), round(sum(L.HOLDER_Y) / 2, 4), 0.0)}
    for t, c in L.TABLES.items():
        out['table%d' % t] = (round(c[0], 4), round(c[1], 4), 0.0)
    return out


def data():
    objs = {}
    for n, p in nominal().items():
        objs[n] = {'model': 'holder' if n == 'holder' else 'table', 'pose': list(p), 'confidence': 0.5,
                   'last_seen': None, 'updated_at': None, 'n_seen': 0}
    return {'models': models(), 'objects': objs}


if __name__ == '__main__':
    out = os.path.join(HERE, '..', '..', 'config', 'semmap', 'objects.yaml')
    if '--out' in sys.argv:
        out = sys.argv[sys.argv.index('--out') + 1]
    with open(out, 'w') as f:
        f.write('# 물체 지도 처음 값 (scripts/semantic_map/gen_objects.py 가 시나리오 배치에서 만듦). 자세 = 판 가운데 x, y (m), yaw (도)\n')
        yaml.safe_dump(data(), f, allow_unicode=True, sort_keys=False)
    print(os.path.abspath(out))
