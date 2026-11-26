#!/usr/bin/env python3
"""arm_daemon 의 /ts/phase 가볍게 로직만 가짜 상태로 시험 (ROS·실물 불필요). usage: python3 scripts/check_arm_phase_lean.py"""
import os
import sys
import threading
import types

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
try:
    import arm_daemon
except ImportError as e:
    sys.exit('arm_daemon import 실패 (ROS 환경 필요할 수 있음): %r' % e)

D = arm_daemon.ArmDaemon if hasattr(arm_daemon, 'ArmDaemon') else [v for v in vars(arm_daemon).values() if isinstance(v, type) and hasattr(v, '_power_tick')][0]


class FakeNode:
    def create_subscription(self, *a, **k):
        return object()

    def destroy_subscription(self, s):
        pass


def make(kind='arm_joint'):
    o = types.SimpleNamespace()
    o.d = dict(arm_daemon.DEFAULTS, joint_states_topic='/js'); o.node = FakeNode(); o.log = lambda *_: None
    o.phase = 'drive'; o.lean = False; o.running = False; o.busy = threading.Lock()
    o.maybe_holding = False; o.last_result = None; o.grip_kind = kind
    o.js_sub = object(); o.djs_sub = object(); o.djs_got = False; o.alarm_next = 0.0
    o.JointState = o.DynamicJointState = object
    o._on_js = o._on_djs = o._on_djs_sample = None
    for n in ('holding_now', 'want_lean', '_power_tick'):
        setattr(o, n, types.MethodType(getattr(D, n), o))
    return o


o = make(); o._power_tick(); assert o.lean and o.js_sub is None, '빈손+drive → lean'
o = make(); o.maybe_holding = True; o._power_tick(); assert not o.lean and o.js_sub is not None, '쥠+drive → lean 아님'
o = make(); o.last_result = {'holding_object': True}; o._power_tick(); assert not o.lean, '직전 결과 쥠 → lean 아님'
o = make(); o._power_tick(); assert o.lean
o.running = True; o._power_tick(); assert not o.lean and o.js_sub is not None, 'run 도착 → 한 틱 안에 해제'
o = make(); o.maybe_holding = True; o.phase = 'arm'; o._power_tick(); assert not o.lean
o = make('action'); o._power_tick(); assert o.lean and o.js_sub is not None, 'action 방식은 joint_states 유지(g 출처)'
o = make(); o.phase = 'drive'; o.lean = True; o.maybe_holding = True; o._power_tick(); assert not o.lean, '가볍던 중 쥠 → 해제'
print('OK: 모든 시험 통과')
