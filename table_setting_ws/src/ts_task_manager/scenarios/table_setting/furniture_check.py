"""대기 자리에서 가구 찾기 (12/12 정후) — ROS 없음, 계산만 (dock_ctrl.py 와 같은 꼴: bt_nodes.py 는 얇게, 계산은 여기서 시험).

12/12 리드 요청: "식기함·식탁 예상 지점으로 가서 가구를 찾고, 찾은 자리에 도킹". 예전 BT 는 가구 지도 값만 믿고 대기 자리로 가
도킹 단계에서야 라이다로 쟀다. 여기서는 대기 자리에 선 채로 라이다 몇 장을 판별해 '예상 자리 근처에 정말 있나' 와 '얼마나 어긋났나' 를 낸다.

판별은 팀 코드 그대로다 (ts_demo/scripts: geom_detect = 라이다 한 장으로 식기함·식탁을 크기·반사로 판별, furniture_prior = 저장 자리 근처만
보고 hits_min 장이 같은 자리면 확인). ts_furniture_finder 의 '저장 자리 확인' 과 같은 규칙인데, 가구 하나만 보고 (식탁은 식기함 대기 자리에서
안 보이니 '없음' 으로 치지 않는다) 바퀴를 움직이지 않는다 (돌지도 다가가지도 않음).

찾은 자리는 map 틀 (위치 추정 노드의 map 자세 ∘ 라이다 판별). 가구 지도 파일·위치 추정 노드는 고치지 않는다 — BT 가 쓰는 가구 목록 사본만
바꿔 서는 자리·주차 자리를 다시 계산하게 한다 (bt_nodes.CheckFurniture). 로봇 자세 오차는 가구 자리에 그대로 실리지만, 도킹은 같은 자세로
같은 틀에서 하므로 '로봇에 대한 상대 위치' 는 맞는다 (12/11 15:47 처럼 지도 파일에 저장하면 안 되는 이유와 같다).
"""
import copy
import math
import os
import sys

DEFAULTS = {
    'radius_m': 1.0,        # 예상 자리에서 이 안만 (가운데끼리). 12/12 리드: 0.5 → 1.0 m (ts_furniture_finder 저장 자리 확인은 0.5 m 그대로)
    'yaw_deg': 20.0,        # 방향 차 (식기함 180°, 식탁 90° 주기로 봄)
    'size_tol_m': 0.05,
    'hits_min': 4,          # 이만큼의 장이 5 cm·6° 안에서 같은 자리여야 확인 (finder 주문 때 prior_hits_min 3 보다 한 장 더 엄격)
    'looks': 10,            # 판별할 라이다 장 수
    'timeout_s': 8.0,       # 이 안에 장이 모자라면 (움직이는 중·라이다 끊김) 그때까지 모은 걸로 판단
    'still_v': 0.03,        # 이보다 빠르게 움직이는 동안의 장은 세지 않는다 (m/s)
    'still_w': 0.06,        # (rad/s)
    'apply_min_m': 0.03,    # 이보다 덜 어긋나면 가구 목록을 고치지 않는다 (측정 흔들림·녹화 대략값 차이 2 cm 안. 도킹이 라이다로 다시 잰다)
    'apply_min_deg': 2.0,
    'refl_split': 25.0,     # 라이다 반사 세기 경계 (검은 식기함 < 경계 < 흰 식탁), finder 와 같은 값
    'lidar_x': 0.103,       # base_link 앞 라이다 위치 (m)
}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def load_mods(extra_dirs=()):
    """(geom_detect, furniture_prior, numpy). ts_demo/scripts 를 찾아 sys.path 에 넣는다. 못 찾으면 ImportError."""
    here = os.path.dirname(os.path.realpath(__file__))
    cands = list(extra_dirs) + [
        os.environ.get('TS_SCRIPTS_DIR') or '',
        os.path.join(here, '..', '..', '..', '..', 'scripts'),          # LIMO: ~/ts_demo/bt/ts_task_manager/scenarios/table_setting → ~/ts_demo/scripts
        os.path.join(here, '..', '..', '..', 'ts_demo', 'scripts'),     # 저장소: src/ts_task_manager/scenarios/table_setting → src/ts_demo/scripts
        os.path.expanduser('~/ts_demo/scripts'),
    ]
    for d in cands:
        if d and os.path.isfile(os.path.join(d, 'geom_detect.py')) and os.path.isfile(os.path.join(d, 'furniture_prior.py')):
            d = os.path.realpath(d)
            if d not in sys.path:
                sys.path.insert(0, d)
            import furniture_prior as fp
            import geom_detect as gd
            import numpy as np
            return gd, fp, np
    raise ImportError('geom_detect.py·furniture_prior.py 를 못 찾음 (찾은 곳: %s)' % ', '.join(c for c in cands if c))


def table_number(bb):
    """이 작업의 식탁 번호. 자리 이름 'table1_seat2' 에서, 없으면 bb['table']."""
    import re
    seat = ((bb or {}).get('task') or {}).get('seat')
    m = re.fullmatch(r'table(\d+)_seat(\d+)', seat or '')
    if m:
        return int(m.group(1))
    t = (bb or {}).get('table')
    return int(t) if t is not None else None


def pick_item(lst, kind, number=None):
    """가구 목록 (/ts/localizer/furniture_list) 에서 kind (식탁이면 번호까지) 한 개. 없으면 None."""
    for f in lst or []:
        if f.get('kind') != kind:
            continue
        if kind == 'table' and number is not None and int(f.get('number') or 0) != int(number):
            continue
        return f
    return None


class NearCheck:
    """가구 하나를 예상 자리 근처에서 라이다 여러 장으로 확인한다. add() 로 장을 넣고 result() 로 본다."""

    def __init__(self, item, opts=None, mods=None):
        self.o = dict(DEFAULTS)
        self.o.update({k: v for k, v in (opts or {}).items() if v is not None})
        self.gd, self.fp, self.np = mods or load_mods()
        kind = item['kind']
        self.prior = {'key': item.get('key') or kind, 'kind': kind, 'center': [float(item['center'][0]), float(item['center'][1])],
                      'yaw': float(item['yaw']), 'dims': [float(v) for v in (item.get('dims') or self.gd.DEFAULT_SPEC[kind]['size'])],
                      'number': item.get('number')}
        self.spec = copy.deepcopy(self.gd.DEFAULT_SPEC)
        self.spec['table']['refl_split'] = float(self.o['refl_split'])
        self.fpo = {'radius_m': self.o['radius_m'], 'yaw_deg': self.o['yaw_deg'], 'size_tol_m': self.o['size_tol_m'],
                    'hits_min': self.o['hits_min']}
        self.vote = self.fp.PriorVote([self.prior], self.fpo)
        self.frames = 0

    def add(self, robot, angle_min, angle_inc, ranges, intensities=None):
        """라이다 한 장. robot = 그 장을 받은 때 LIMO 의 map 자세 (x, y, yaw)."""
        np = self.np
        r = np.asarray(ranges, float)
        inten = np.asarray(intensities, float) if intensities is not None and len(intensities) == len(r) else None
        det = self.gd.detect(angle_min, angle_inc, r, float(self.o['lidar_x']), self.spec, inten=inten)
        m = self.fp.match_frame(self.gd, det, [self.fp.to_robot(self.prior, robot)], self.spec, self.fpo)
        self.vote.frame(robot, m)
        self.frames += 1

    def result(self):
        """None (한 장도 안 맞음) 또는 {confirmed, x, y, yaw, moved_m, dyaw_deg, frames_agreed, frames_looked, how, refl}. map 틀."""
        r = self.vote.result(self.prior['key'])
        if r is None:
            return None
        per = self.fp.period(self.prior['kind'])
        r = dict(r)
        r['dyaw_deg'] = round(math.degrees(abs(self.fp.wrap_p(r['yaw'] - self.prior['yaw'], per))), 1)
        return r

    def worth_applying(self, r):
        return bool(r and r['confirmed'] and (r['moved_m'] >= float(self.o['apply_min_m']) or r['dyaw_deg'] >= float(self.o['apply_min_deg'])))


def corrected_list(lst, item, r):
    """가구 목록 사본에서 item 한 개의 자리·방향만 찾은 값 (map 틀) 으로 바꾼다. 나머지는 그대로."""
    out = copy.deepcopy(lst)
    for f in out:
        if f.get('kind') == item['kind'] and f.get('key') == item.get('key') and f.get('number') == item.get('number'):
            f['center'] = [float(r['x']), float(r['y'])]
            f['yaw'] = float(r['yaw'])
            return out
    return out
