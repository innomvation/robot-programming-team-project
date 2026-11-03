#!/usr/bin/env python3
"""Base-pose planner for the standing release (ADR-4: reachability-based base pose vs fixed frontal approach).

The LIMO drives straight D m (odom), then turns in place by YAW, then places the held chopstick with the
standing release: open over the release point, nudge sideways (S = +1: +y, -1: -y in the base frame) so it
falls the measured distance towards the target. This script picks (D, YAW, S) so that every arm pose of the
release (pre / place / up / nudge) is inside IK reach and the real joint limits, and the turning LIMO keeps its
front wheels off the table (the wheel tops are at table-box height; the body box is above the table top).

usage:
  base_pose.py plan  PX PY            best plan for a place target (world); prints KEY=VALUE lines
  base_pose.py fixed PX PY D          the frontal approach (YAW=0, straight D, as before ADR-4) for comparison
  base_pose.py eval  PX PY OX OY OYAW_DEG S   release poses from the ACTUAL odom pose after the motion
  base_pose.py grid                   reachable count over the table: frontal vs planner
All numbers mirror check_ik_pick_place.sh; overrides by environment (FALL_DY, FALL_DY_NEG, KX_NEG, ...).
"""
import math
import os
import shlex
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import omx_ik as k  # noqa: E402
import env_config  # noqa: E402

E = lambda n, d: float(os.environ.get(n, d))
_D = env_config.derived()
LIMO_Z = _D['limo_z']
# table box (config A1, A2, A4; axis-aligned, sim 0.09 / 0.67 / 1.27 / 0.40)
TABLE_TOP, TX0, TX1, TY = _D['table_top'], _D['table_x0'], _D['table_x1'], _D['table_half_y']
ZP = E('TABLE_TOP', TABLE_TOP) + 0.1567 + E('PLACE_MARGIN', 0.005) - LIMO_Z   # tool z at release (base frame)
ZPRE, ZUP = ZP + 0.05, ZP + 0.043
# Standing-release fall offsets (end - release point, base frame), measured 2026-10-30 with the gripper opening
# capped at 0.70 (real teleop range). -y side: dx -1.9 -1.9 -1.9 -1.9 -2.1 -2.8 -2.0 cm, dy -12.1 -12.5 -12.4
# -12.2 -12.1 -12.0 -12.2 cm (7 runs). +y side: dx +1.0, dy +12.0 cm (1 run). With the old 0.9 opening the +y fall
# was 11.5 cm and the -y side drifted -x in proportion to joint1 (KX_NEG 0.086 m/rad); with the cap the -x drift is
# a constant ~2 cm, so KX_NEG is 0 by default.
FALL_DX_POS = E('FALL_DX_POS', 0.010)
FALL_DY = E('FALL_DY', 0.120)
FALL_DX_NEG = E('FALL_DX_NEG', -0.021)
FALL_DY_NEG = E('FALL_DY_NEG', 0.122)
KX_NEG = E('KX_NEG', 0.0)
NUDGE_DY = E('NUDGE_DY', 0.05)
DRIVE_OVERSHOOT = 0.015          # drive_distance.py stops ~1.5 cm late (measured)
DRIVE_CLEAR = E('DRIVE_CLEAR', 0.005)
D_MIN = 0.30
YAW_MAX = E('YAW_MAX_DEG', 40.0)
# front-wheel footprint in the base frame (protos/LimoOmx.proto: wheel centre x 0.100, y +-0.065, radius 0.045,
# width 0.045 outwards). These are the only parts at table-box height (z 0.05..0.09 world).
WHEEL_PTS = [(0.145, 0.110), (0.145, -0.110), (0.145, 0.065), (0.145, -0.065), (0.055, 0.110), (0.055, -0.110)]
MARGIN_GOOD = 0.010


def ikq(x, y, z):
    q1 = k.q1_of(x, y)
    yaw = round(q1 / (math.pi / 2)) * (math.pi / 2)
    return k.ik(x, y, z, yaw=yaw)


_rmax = {}


def rmax(z):
    """Largest horizontal reach (from the joint1 axis) at tool height z, by bisection on the IK."""
    if z not in _rmax:
        lo, hi = 0.05, 0.40
        for _ in range(40):
            m = (lo + hi) / 2
            try:
                k.ik(k.J1[0] + m, k.J1_Y, z)
                lo = m
            except ValueError:
                hi = m
        _rmax[z] = lo
    return _rmax[z]


def release(rx, ry, s):
    """Release point (base frame) for a target at (rx, ry) in the base frame, nudging to side s."""
    if s > 0:
        return rx - FALL_DX_POS, ry - FALL_DY
    by = ry + FALL_DY_NEG
    bx0 = rx - FALL_DX_NEG
    q1 = k.q1_of(bx0, by)
    return bx0 + KX_NEG * q1, by


def poses(bx, by, s):
    """IK for pre / place / up / nudge; returns (dict, margin) or raises ValueError."""
    pts = {'PRE': (bx, by, ZPRE), 'PLACE': (bx, by, ZP), 'UP': (bx, by, ZUP), 'NUDGE': (bx, by + s * NUDGE_DY, ZP)}
    q = {n: ikq(*p) for n, p in pts.items()}
    margin = min(rmax(p[2]) - math.hypot(p[0] - k.J1[0], p[1] - k.J1_Y) for p in pts.values())
    return q, margin


def to_base(px, py, ox, oy, yaw):
    dx, dy = px - ox, py - oy
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx + s * dy, -s * dx + c * dy


def turn_clear(ox, yaw):
    """Max world x of the front-wheel footprint while turning from 0 to yaw at (ox, 0)."""
    worst = -1e9
    n = max(2, int(abs(math.degrees(yaw))) + 1)
    for i in range(n + 1):
        a = yaw * i / n
        c, s = math.cos(a), math.sin(a)
        worst = max(worst, max(ox + c * x - s * y for x, y in WHEEL_PTS))
    return worst


def max_d():
    return round(TX0 - 0.145 - DRIVE_CLEAR - DRIVE_OVERSHOOT, 3)


def evaluate(px, py, d, yaw_deg, sides=(1, -1)):
    ox = d + DRIVE_OVERSHOOT
    yaw = math.radians(yaw_deg)
    if d > max_d() + 1e-9:
        return None, 'drive %.3f > max %.3f (front wheels reach the table)' % (d, max_d())
    if turn_clear(ox, yaw) > TX0 - DRIVE_CLEAR:
        return None, 'turning %.0f deg at x=%.3f sweeps the wheels into the table' % (yaw_deg, ox)
    rx, ry = to_base(px, py, ox, 0.0, yaw)
    best, why = None, ''
    for s in sides:
        bx, by = release(rx, ry, s)
        try:
            q, m = poses(bx, by, s)
        except ValueError as e:
            why = 'side %+d: release (%.3f,%.3f) %s' % (s, bx, by, e)
            continue
        if best is None or m > best['MARGIN']:
            best = dict(D=d, YAW_DEG=yaw_deg, S=s, BX=bx, BY=by, MARGIN=m, **{'Q_' + n: v for n, v in q.items()})
    return best, why


def plan(px, py):
    cands = []
    yaws = sorted({0.0} | {float(v) for v in range(-int(YAW_MAX), int(YAW_MAX) + 1, 2)}, key=abs)
    for yd in yaws:
        d = max_d()
        while d >= D_MIN - 1e-9:
            p, _ = evaluate(px, py, round(d, 3), yd)
            if p:
                cands.append(p)
            d -= 0.005
    if not cands:
        return None, 'no base pose found (yaw +-%.0f deg, drive %.2f..%.3f m)' % (YAW_MAX, D_MIN, max_d())
    good = [c for c in cands if c['MARGIN'] >= MARGIN_GOOD] or cands
    ymin = min(abs(c['YAW_DEG']) for c in good)
    pick = max((c for c in good if abs(c['YAW_DEG']) == ymin), key=lambda c: c['MARGIN'])
    return pick, ''


def show(p, why=''):
    if not p:
        print('OK=0'); print('REASON=' + shlex.quote(why)); return
    print('OK=1')
    for key in ('D', 'YAW_DEG', 'S', 'BX', 'BY', 'MARGIN'):
        v = p[key]
        print('%s=%s' % (key, ('%d' % v) if key == 'S' else ('%.4f' % v)))
    for n in ('PRE', 'PLACE', 'UP', 'NUDGE'):
        print('Q_%s="[%s]"' % (n, ', '.join('%.4f' % v for v in p['Q_' + n])))


def main(a):
    if a[0] == 'plan':
        show(*plan(float(a[1]), float(a[2])))
    elif a[0] == 'fixed':
        show(*evaluate(float(a[1]), float(a[2]), min(float(a[3]), max_d()), 0.0))
    elif a[0] == 'eval':
        px, py, ox, oy, oyaw, s = map(float, a[1:7])
        rx, ry = to_base(px, py, ox, oy, math.radians(oyaw))
        best, why = None, ''
        for side in (int(s), -int(s)):
            bx, by = release(rx, ry, side)
            try:
                q, m = poses(bx, by, side)
                best = dict(D=0, YAW_DEG=oyaw, S=side, BX=bx, BY=by, MARGIN=m, **{'Q_' + n: v for n, v in q.items()})
                break
            except ValueError as e:
                why = 'side %+d: release (%.3f,%.3f) %s' % (side, bx, by, e)
        show(best, why)
    elif a[0] == 'grid':
        xs = [round(TX0 + 0.02 + 0.01 * i, 3) for i in range(0, 20)]          # 0.69 .. 0.88 (beyond ~0.80 is out of any reach)
        ys = [round(-0.20 + 0.02 * j, 3) for j in range(0, 21)]               # -0.20 .. 0.20
        nf = npl = 0
        for x in xs:
            for y in ys:
                f, _ = evaluate(x, y, max_d(), 0.0)
                p, _ = plan(x, y)
                nf += f is not None
                npl += p is not None
        tot = len(xs) * len(ys)
        print('grid x %.2f..%.2f y %.2f..%.2f (%d points, 1-2 cm step)' % (xs[0], xs[-1], ys[0], ys[-1], tot))
        print('frontal fixed approach (yaw 0, drive %.3f): %d/%d reachable' % (max_d(), nf, tot))
        print('base-pose planner (yaw +-%.0f, drive %.2f..%.3f): %d/%d reachable' % (YAW_MAX, D_MIN, max_d(), npl, tot))


if __name__ == '__main__':
    main(sys.argv[1:])
