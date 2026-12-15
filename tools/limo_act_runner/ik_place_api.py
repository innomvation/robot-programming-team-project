"""12/03: BT 브리지 → ACT 실행기 (ts_act_runner.py) 의 /place 가 부르는 IK 놓기 경로 만들기.

입력: 물건 종류, 쥔 자세 qg (집을 때 act_try 가 로그에 적은 닫는 웨이포인트), 지금 관절 q_now, 놓을 손끝 (x, y) (base_link, m), 놓을 면 높이 z_top.
출력: 팔 데몬 traj 요청 (end: fold) 과 설명 dict.
세 놓기 스크립트 (place_table_left·place_cup·place_stick: 12/01~12/03 실물 시험) 의 build 를 그대로 쓴다. 같은 폴더에 둔다.
시작 자세: 쥔 뒤 운반 자세 (visual_req.CARRY_PATH[-1]) 와 모델 끝 자세 둘 다에서 경로가 만들어지고 데몬 검사 (속도 1.4) 를 통과함을 오프라인으로 확인했다 (12/03).
못 만들면 ValueError (안 닿음 등) — 팔은 움직이지 않는다.
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import omx_ik as K            # noqa: E402
import place_table_left as PT  # noqa: E402
import place_cup as PC         # noqa: E402
import place_stick as PS       # noqa: E402
import place_taught as PK      # noqa: E402  (12/15 가르친 자세로 내려놓기)

FAR = (9.0, 9.0)               # 주변 다른 식기 위치를 모를 때: 아주 멀리 (간격 검사에 안 걸림)
KINDS = ('plate', 'cup', 'chopsticks')
# 12/15 리드: 접시가 식탁 가장자리에 놓임 (12/14 21:13, 팔 끝 (-0.003, 0.269)) → 목표를 식탁 안쪽 (팔 축에서 바깥쪽) 으로 이만큼 더 뻗는다 (m, 각도는 그대로).
# 닿지 않으면 아래 12/12 손목 덜 숙이기 규칙이 받친다. 끄기(0): 환경 변수 ACT_PLATE_EXTRA=0. 되돌리기: ik_place_api.py.bak_1215.
PLATE_EXTRA_REACH = float(os.environ.get('ACT_PLATE_EXTRA', 0.04))
# 12/15 리드: 접시 내려놓기는 리더로 가르친 'middle' 자세로 (place_taught.py, 위로 높이 올려 가로질러 간 뒤 호를 그리며 수직으로 내려앉음 = over).
# 놓을 자리 (x, y)·z_top 은 쓰지 않는다 (가르친 자세는 도킹한 식탁 앞 고정 자리). 이전 규칙 (위 12/15 +4 cm·12/12 손목 덜 숙이기) 으로 되돌리기:
# 환경 변수 ACT_PLATE_TAUGHT=0 (또는 비움) 으로 실행기를 다시 켠다. 자세 바꾸기: ACT_PLATE_TAUGHT=far, 호 없는 낮은 경로: ACT_PLATE_STYLE=low
PLATE_TAUGHT = os.environ.get('ACT_PLATE_TAUGHT', 'middle')
PLATE_STYLE = os.environ.get('ACT_PLATE_STYLE', 'over')


def build(kind, qg, q_now, x, y, z_top=0.162, speed=1.4, obstacles=None, release_up=None):
    """obstacles = {'plate': (x, y), 'cup': (x, y)} (base_link, 놓을 자리 주변에 이미 놓인 식기 중심). 모르면 None."""
    obstacles = obstacles or {}
    q_now = [float(v) for v in list(q_now)[:5]]
    x, y = float(x), float(y)
    if kind == 'plate' and PLATE_TAUGHT in ('middle', 'far'):
        req, info = PK.build(PLATE_TAUGHT, q_now, min(float(speed), 1.0), style=PLATE_STYLE)   # 데몬 속도 상한 1.0 (실물 시험도 1.0)
        info['tip_xy'] = info['tip_place'][:2]
        info['path_kind'] = 'taught_%s_%s' % (PLATE_TAUGHT, PLATE_STYLE)
    elif kind == 'plate':
        jx, jy = K.J1[0], K.J1_Y
        deg, r = math.degrees(math.atan2(y - jy, x - jx)), math.hypot(x - jx, y - jy) + PLATE_EXTRA_REACH
        # 12/12 리드: 안 닿으면 손목을 5° 씩 최대 15° 덜 숙여 (접시가 그만큼 기운 채 내려감) 더 멀리 놓는다. 쥔 각도 그대로 손끝 최대 약 0.22 m → 15° 면 약 0.30 m
        err = None
        for relax_deg in (0, 5, 10, 15):
            try:
                req, info = PT.build(q_now, deg, r, float(z_top), 0.025 if release_up is None else float(release_up), 4, speed, peak=0.30,
                                     pitch_relax=math.radians(relax_deg))
                info['pitch_relax_deg'] = relax_deg
                info['extra_reach_m'] = PLATE_EXTRA_REACH
                break
            except ValueError as e:
                err = e
        else:
            raise err
    elif kind == 'cup':
        if not qg:
            raise ValueError('컵: 쥔 자세 기록 (qg) 없음')
        PC.PLATE = tuple(obstacles.get('plate') or FAR)
        req, info = PC.build([float(v) for v in qg], q_now, 0.02 if release_up is None else float(release_up), speed, target=(x, y))
    elif kind == 'chopsticks':
        if not qg:
            raise ValueError('젓가락: 쥔 자세 기록 (qg) 없음')
        obst = dict(PS.OBST)
        obst['plate'] = (tuple(obstacles.get('plate') or FAR),) + tuple(obst['plate'][1:])
        obst['cup'] = (tuple(obstacles.get('cup') or FAR),) + tuple(obst['cup'][1:])
        req, info = PS.build([float(v) for v in qg], q_now, 0.05 if release_up is None else float(release_up), speed, obst, (x, y))
    else:
        raise ValueError('IK 놓기를 모르는 물건: %s' % kind)
    return req, info
