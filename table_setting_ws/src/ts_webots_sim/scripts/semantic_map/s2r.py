"""11/18 (3) 실물과의 차이 — 바퀴 명령 쪽 (SEMMAP_S2R=1, 기본 켬). 센서 쪽은 limo_sensors_ekf.py.

실물 측정 (rpt-demo demo_runner.yaml 주석, 11/18): 느린 제자리 회전에 반응이 늦다 (0.12~0.35 rad/s 로 27도 명령 -> 25.6도).
그래서 제자리(|v| < 2 cm/s)에서 |w| < S2R_W_DEAD(0.10 rad/s) 는 돌지 않고, 도는 속도는 씨앗마다 0.90~1.00 배 (미끄러짐).
=> 모든 회전은 시간이 아니라 오도메트리(IMU 방향)로 닫고, 제자리 최소 회전 속도는 W_MIN(0.12 rad/s) 이상으로 명령해야 한다.
접시를 쥐면 어깨(joint2)가 0.1 rad 처진다 (11/18 실물): sag() 가 실행기 팔 명령에 더한다. 보정(S2R_SAG_COMP, 기본 켬)은 미리 0.1 을 뺀다.
"""
import os

import numpy as np

ON = os.environ.get('SEMMAP_S2R', '1') == '1'
_RNG = np.random.default_rng(int(os.environ.get('SEMMAP_SEED', '0') or 0) + 104729)
W_DEAD = float(os.environ.get('S2R_W_DEAD', '0.10'))
W_SCALE = float(_RNG.uniform(0.90, 1.00))
W_MIN = 0.12                       # 실물 데모 min_angular 와 같음
SAG = 0.10                         # 접시 쥔 동안 어깨 처짐 (rad, 실물 11/18)
SAG_TRUE = SAG + float(_RNG.uniform(-0.02, 0.02))     # 시뮬 '실제' 처짐 (보정값과 조금 다르게)
SAG_COMP = os.environ.get('S2R_SAG_COMP', '1') == '1'


def cmd_model(v, w):
    """명령 (v, w) -> 실제로 바퀴에 가는 (v, w)."""
    if not ON:
        return v, w
    if abs(v) < 0.02 and abs(w) < W_DEAD:
        w = 0.0
    return v, w * W_SCALE


def joint2_offset(holding_plate):
    """팔 명령 joint2 에 더할 값: 시뮬 처짐(+) - 보정(-)."""
    if not ON or not holding_plate:
        return 0.0
    return SAG_TRUE - (SAG if SAG_COMP else 0.0)
