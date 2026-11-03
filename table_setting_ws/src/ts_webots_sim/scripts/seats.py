#!/usr/bin/env python3
"""Seat geometry for the two-seat setting (ADR-3: seat positions are computed, no seat markers).

Table (team table): 80 x 60 cm top, 4 seats of 40 x 30 cm, two on each long (80 cm) edge. The robot sets the two
seats on the long edge that faces it (seat 1 = the left one seen from the robot, seat 2 = the right one).
Input is the table pose (centre x, y and yaw of the 60 cm axis, world frame). In the sim it comes from the
supervisor probe (DEF TABLE); on the real robot it will come from the camera (YOLO + depth, ADR-2).

Chopstick point inside a seat (a real setting puts chopsticks on the diner's right): the diner sits at the robot-side
edge facing into the table, so "right" = to the robot's right. The point is RIGHT_IN from the seat's right edge and
DEPTH_IN in from the table edge (the arm only reaches ~8 cm into the table, so the point stays near the edge).
If that point is out of reach (or has less than REACH_MARGIN of IK reach left), the nearest such point inside the seat
(1 cm grid, 2 cm inset) is used.

Reachability uses the same planner as check_ik_pick_place.sh (scripts/base_pose.py, ADR-4) after an approach lane:
the robot first moves sideways to LANE y (turn, drive, turn back, at x = 0 far from the table) when |y| > LANE_MIN,
so a seat that is not in front of the start is approached head-on. On top of base_pose.plan, the standing-release
point itself must be ON the table (RELEASE_MARGIN from its edges): near a table side edge the planner may otherwise
nudge towards the inside and release over the edge, and the stick falls off the table (2026-10-31, run 1, seat 2).

usage:
  seats.py TX TY TYAW_DEG      prints KEY=VALUE lines for both seats (world frame, robot home at 0,0 heading +x)
  seats.py inside N X Y TX TY TYAW_DEG    -> "1" if (X, Y) is inside seat N, else "0"
  seats.py plan PX PY X0 Y0 TX TY TYAW_DEG  -> D / YAW / S re-planned from the actual pose after the approach lane
                                              (X0, Y0 = odom position, heading ~0), release point kept on the table
"""
import math
import os
import shlex
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import base_pose as bp  # noqa: E402
import env_config  # noqa: E402

E = lambda n, d: float(os.environ.get(n, d))
_C = env_config.load()
DEPTH, WIDTH = _C['table']['A2_depth'], _C['table']['A2_width']   # table top (config A2): 60 cm (table x) x 80 cm (y)
SEAT_W, SEAT_D = _C['seats']['seat_width'], _C['seats']['seat_depth']
RIGHT_IN = E('SEAT_RIGHT_IN', _C['seats']['right_in'])   # chopstick point: this far from the seat's right edge
DEPTH_IN = E('SEAT_DEPTH_IN', _C['seats']['depth_in'])   # ... and this far in from the table edge (0.06 left only 1.4 cm
                                      # reach margin for seat 2 and the stick was dragged off the table, run 3)
LANE_MIN = E('LANE_MIN', 0.10)        # move sideways to the seat's y only when it is this far off the start line
INSET = _C['seats']['inset']
RELEASE_MARGIN = E('RELEASE_MARGIN', 0.03)
REACH_MARGIN = E('REACH_MARGIN', 0.02)   # a point counts as reachable only with this much IK reach left


def geometry(tx, ty, tyaw_deg, home=(0.0, 0.0)):
    """Returns the robot-side edge and the two seats: dict with edge midpoint m, inward normal n, robot-left l."""
    a = math.radians(tyaw_deg)
    ex, ey = (math.cos(a), math.sin(a)), (-math.sin(a), math.cos(a))
    # the two long edges are at +-DEPTH/2 along the table x axis; take the one nearer the robot home
    cands = []
    for s in (1, -1):
        m = (tx + s * DEPTH / 2 * ex[0], ty + s * DEPTH / 2 * ex[1])
        cands.append((math.hypot(m[0] - home[0], m[1] - home[1]), s, m))
    _, s, m = min(cands)
    n = (-s * ex[0], -s * ex[1])                 # inward normal (into the table)
    left = (-n[1], n[0])                          # robot's left when facing the table
    seats = {}
    for k, sign in ((1, 1), (2, -1)):             # seat 1: left half, seat 2: right half
        # seat k spans along `left` from 0 to sign*SEAT_W (from the edge midpoint), inward 0..SEAT_D
        u0, u1 = sorted((0.0, sign * SEAT_W))
        right_u = u0                              # the diner's right = robot's right = smaller `left` coordinate
        pu, pv = right_u + RIGHT_IN, DEPTH_IN
        seats[k] = dict(u0=u0, u1=u1, pu=pu, pv=pv)
    return dict(m=m, n=n, left=left, seats=seats)


def to_world(g, u, v):
    m, n, l = g['m'], g['n'], g['left']
    return m[0] + u * l[0] + v * n[0], m[1] + u * l[1] + v * n[1]


def to_seat(g, x, y):
    m, n, l = g['m'], g['n'], g['left']
    dx, dy = x - m[0], y - m[1]
    return dx * l[0] + dy * l[1], dx * n[0] + dy * n[1]


def inside(g, k, x, y):
    u, v = to_seat(g, x, y)
    s = g['seats'][k]
    return s['u0'] <= u <= s['u1'] and 0.0 <= v <= SEAT_D


def lane_for(py):
    return py if abs(py) > LANE_MIN else 0.0


def on_table(tab, x, y, margin):
    tx, ty, tyaw = tab
    a = math.radians(tyaw)
    dx, dy = x - tx, y - ty
    u, v = dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)
    return abs(u) <= DEPTH / 2 - margin and abs(v) <= WIDTH / 2 - margin


def plan_safe(px, py, lane, tab):
    """base_pose.plan in the lane frame, keeping only plans whose release point is on the table."""
    rx, ry = px, py - lane
    cands = []
    yaws = sorted({0.0} | {float(v) for v in range(-int(bp.YAW_MAX), int(bp.YAW_MAX) + 1, 2)}, key=abs)
    for yd in yaws:
        d = bp.max_d()
        while d >= bp.D_MIN - 1e-9:
            for side in (1, -1):
                p, _ = bp.evaluate(rx, ry, round(d, 3), yd, sides=(side,))
                if not p:
                    continue
                ox, yaw = round(d, 3) + bp.DRIVE_OVERSHOOT, math.radians(yd)
                wx = ox + math.cos(yaw) * p['BX'] - math.sin(yaw) * p['BY']
                wy = lane + math.sin(yaw) * p['BX'] + math.cos(yaw) * p['BY']
                if on_table(tab, wx, wy, RELEASE_MARGIN):
                    p['RWX'], p['RWY'] = wx, wy
                    cands.append(p)
            d -= 0.005
    if not cands:
        return None, 'no base pose with the release point on the table'
    good = [c for c in cands if c['MARGIN'] >= bp.MARGIN_GOOD] or cands
    ymin = min(abs(c['YAW_DEG']) for c in good)
    return max((c for c in good if abs(c['YAW_DEG']) == ymin), key=lambda c: c['MARGIN']), ''


def reachable(px, py, tab):
    """Best (plan, lane): lane candidates are the seat's y and the two lanes that put the release point straight
    ahead of the base (y = target - fall for the +y nudge, target + fall for the -y nudge), which gives the most
    reach margin (run 2: with the lane at the seat's y a 1.3 cm lane overshoot made the -y release unreachable)."""
    if abs(py) <= LANE_MIN:
        lanes = [0.0]
    else:
        lanes = [py, py - bp.FALL_DY, py + bp.FALL_DY_NEG]
    best = None
    why = ''
    for lane in lanes:
        p, w = plan_safe(px, py, lane, tab)
        if not p:
            why = w
            continue
        key = (abs(p['YAW_DEG']), -p['MARGIN'])
        if best is None or key < best[0]:
            best = (key, p, lane)
    if best is None:
        return None, lane_for(py), why
    return best[1], best[2], ''


def choose(g, k, tab):
    s = g['seats'][k]
    nx, ny = to_world(g, s['pu'], s['pv'])
    p, lane, why = reachable(nx, ny, tab)
    if p and p['MARGIN'] >= REACH_MARGIN:
        return dict(PX=nx, PY=ny, LANE=lane, NOMINAL=1, NX=nx, NY=ny, plan=p)
    pts = []
    u = s['u0'] + INSET
    while u <= s['u1'] - INSET + 1e-9:
        v = INSET
        while v <= SEAT_D - INSET + 1e-9:
            x, y = to_world(g, u, v)
            pts.append((math.hypot(x - nx, y - ny), x, y))
            v += 0.01
        u += 0.01
    for _, x, y in sorted(pts):
        p, lane, _ = reachable(x, y, tab)
        if p and p['MARGIN'] >= REACH_MARGIN:
            return dict(PX=x, PY=y, LANE=lane, NOMINAL=0, NX=nx, NY=ny, plan=p)
    return dict(PX=nx, PY=ny, LANE=lane_for(ny), NOMINAL=1, NX=nx, NY=ny, plan=None, why=why)


def main(a):
    if a[0] == 'plan':
        px, py, x0, y0, tx, ty, tyaw = map(float, a[1:8])
        tx0 = bp.TX0
        bp.TX0 = tx0 - x0          # base_pose measures the table edge from the start x of the straight drive
        try:
            p, why = plan_safe(px - x0, py, y0, (tx - x0, ty, tyaw))
        finally:
            bp.TX0 = tx0
        if not p:
            print('OK=0'); print('REASON=' + shlex.quote(why)); return
        print('OK=1\nD=%.4f\nYAW_DEG=%.4f\nS=%d' % (p['D'], p['YAW_DEG'], p['S']))
        print('RELEASE_W="%.4f %.4f"' % (p['RWX'] + x0, p['RWY']))
        return
    if a[0] == 'inside':
        k, x, y, tx, ty, tyaw = int(a[1]), *map(float, a[2:7])
        print(1 if inside(geometry(tx, ty, tyaw), k, x, y) else 0)
        return
    tx, ty, tyaw = map(float, a[:3])
    g = geometry(tx, ty, tyaw)
    print('EDGE_M="%.4f %.4f"' % g['m'])
    for k in (1, 2):
        s = g['seats'][k]
        corners = [to_world(g, u, v) for u, v in ((s['u0'], 0), (s['u1'], 0), (s['u1'], SEAT_D), (s['u0'], SEAT_D))]
        c = choose(g, k, (tx, ty, tyaw))
        print('SEAT%d_RECT=%s' % (k, shlex.quote(' '.join('(%.3f,%.3f)' % p for p in corners))))
        print('SEAT%d_NOMINAL_XY="%.4f %.4f"' % (k, c['NX'], c['NY']))
        print('SEAT%d_PX=%.4f' % (k, c['PX']))
        print('SEAT%d_PY=%.4f' % (k, c['PY']))
        print('SEAT%d_LANE=%.4f' % (k, c['LANE']))
        print('SEAT%d_IS_NOMINAL=%d' % (k, c['NOMINAL']))
        print('SEAT%d_OK=%d' % (k, 1 if c['plan'] else 0))
        if c['plan']:
            p = c['plan']
            print('SEAT%d_D=%.4f\nSEAT%d_YAW=%.4f\nSEAT%d_S=%d' % (k, p['D'], k, p['YAW_DEG'], k, p['S']))
            print('SEAT%d_RELEASE_W="%.4f %.4f"' % (k, p['RWX'], p['RWY']))
        if not c['plan']:
            print('SEAT%d_REASON=%s' % (k, shlex.quote(c.get('why', ''))))


if __name__ == '__main__':
    main(sys.argv[1:])
