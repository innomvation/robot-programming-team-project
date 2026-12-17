#!/usr/bin/env python3
"""Run a sequence of arm / gripper steps in ONE process (11-02 paper cups: one process + 3 re-publishes per pose made
one cup take ~3 min). Sim or real: scripts/robot_io.py (ROBOT_MODE, DRY_RUN, ROBOT_PROFILE).

usage: arm_seq.py "STEP | STEP | ..."
  A T Q1;Q2;...      arm through the poses (one trajectory, T seconds total, Q = [q1, q2, q3, q4, q5])
  G G1 RAMP [FROM]   gripper_joint_1 -> G1 (ramp seconds from FROM, then waits max(RAMP, GRIP_WAIT))
  C MIN              grasp check: gripper_joint_1 from /joint_states must be >= MIN (blocked by the object, not
                     closed past it); prints GRASP_POS=..., exits 3 when it fails (DRY_RUN: skipped)
  M NAME             prints "MARK NAME <time>" (sim time with TS_CLOCK=sim, else wall time)
  W S                wait S seconds
Every arm pose is checked against the real joint limits (omx_ik), gripper openings against gripper_open_max.
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from robot_io import RobotIO  # noqa: E402

GRIP_WAIT = float(os.environ.get('GRIP_WAIT', 0.4))


def parse_q(s):
    return [float(v) for v in s.strip().strip('[]').replace(',', ' ').split()]


def main(spec):
    steps = [x.strip() for x in spec.split('|') if x.strip()]
    rio = RobotIO('arm_seq', odom=False)
    rio.s['gripper_repeat'] = 1          # one process: the subscriber is confirmed, no re-publishing needed
    code = 0
    try:
        for st in steps:
            op, _, rest = st.partition(' ')
            if op == 'A':
                t, _, qs = rest.strip().partition(' ')
                rio.arm_path([parse_q(q) for q in qs.split(';') if q.strip()], float(t))
            elif op == 'G':
                a = rest.split()
                g1, ramp = float(a[0]), float(a[1]) if len(a) > 1 else 0.0
                rio.gripper(g1, None, ramp, float(a[2]) if len(a) > 2 else None)
                if not rio.dry and rio.s['gripper'] == 'forward':
                    time.sleep(GRIP_WAIT)
            elif op == 'C':
                lo = float(rest)
                g = rio.joint_position('gripper_joint_1')
                if g is None:
                    print('GRASP_POS=none (%s)' % ('dry run' if rio.dry else 'no joint_states'))
                    if not rio.dry and rio.mode == 'real':
                        code = 3
                        break
                else:
                    ok = g >= lo
                    print('GRASP_POS=%.4f MIN=%.4f -> %s' % (g, lo, 'OK' if ok else 'EMPTY'))
                    if not ok:
                        code = 3
                        break
            elif op == 'M':
                print('MARK %s %.3f' % (rest.strip(), rio.now()), flush=True)
            elif op == 'W':
                if not rio.dry:
                    time.sleep(float(rest))
            else:
                raise ValueError('unknown step %r' % st)
    except ValueError as e:
        rio.log('REFUSED: %s' % e)
        code = 2
    finally:
        rio.close()
    return code


if __name__ == '__main__':
    sys.exit(main(sys.argv[1]))
