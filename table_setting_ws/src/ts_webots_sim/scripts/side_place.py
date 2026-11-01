#!/usr/bin/env python3
"""Side-on arrival + oriented lay-down of the chopstick (2026-10-31, team lead feedback after the GUI demo).

Why: facing the table head-on keeps the arm base 17.6 cm behind the table edge (front wheels 14.5 cm ahead of
the base + clearance + drive overshoot + joint1 11 mm behind the base), and laying the stick down in front made
the wrist hit the LIMO front (depth camera / lidar, 10-30 run 4). Standing SIDE-ON (parallel to the table edge,
arm side towards the table) puts the arm base only half a body width (11 cm) + clearance behind the edge, and the
arm reaches sideways where nothing of the LIMO sticks out at arm height.

Grasp: the stick (210 mm) is held near its TOP end, tool point GRIP_FROM_TOP (2.5 cm) below the tip (finger pads
cover 1.6..2.8 cm below the tip). Laid down with the gripper horizontal (pitch 0), the stick lies along the arm's
radial direction, its centre CENTER_AHEAD = 0.185 - 0.105 = 0.080 m ahead of the tool point.

Alignment (team rule ADR-8): the stick must lie along the seat's depth direction (table inward normal n). The
radial line from joint1 through the stick centre is n when joint1 sits on the line through the target along n,
so the base pose puts joint1 there; from the ACTUAL (odom) pose the radial line goes through the target (exact
position, yaw error = atan(lateral offset / radius), ~2 deg per cm).

Approach (diff drive cannot move sideways, and turning in place near the table sweeps the wheel corners out to
R_TURN = hypot(0.145, 0.110) = 0.182 m): go to waypoint S far enough from the edge for a full turn, facing along
the edge but tilted DELTA (10 deg) towards the table, drive straight L until the base is at the final distance,
then turn the last DELTA in place (sweep 0.145 sin(DELTA) + 0.110 cos(DELTA) = 0.1335 m). Leaving is the reverse.

Collision model (same shapes as protos/OmxFArm.proto and protos/LimoOmx.proto): arm link colliders (link2..5,
finger pads) and the held stick are sampled as points and checked against the LIMO boxes (body, depth camera,
lidar, wheels; ARM_MARGIN) and the table top (TABLE_MARGIN), along every joint-space segment the controller
interpolates (12 samples per move).

usage:
  side_place.py depth TX TY TYAW              reachable stick-centre depth (from the table edge) per mode, seats 1/2
  side_place.py points TX TY TYAW             seat 1/2 cutlery points (right of the plate, as deep as reachable)
  side_place.py approach PX PY TX TY TYAW     side-on plan: SIGMA, waypoint S, final pose F, leg length
  side_place.py leg OX OY OYAW PX PY TX TY TYAW SIGMA   drive length / final turn from the actual odom pose at S
  side_place.py lay PX PY OX OY OYAW TX TY TYAW         lay-down poses from the actual odom pose (+ collision check)
  side_place.py check Q...                    (debug) collision report for one joint vector at the start pose
"""
import math
import os
import shlex
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import omx_ik as k  # noqa: E402
import lay_place as lp  # noqa: E402
import seats as st  # noqa: E402
import base_pose as bp  # noqa: E402
import env_config  # noqa: E402

E = lambda n, d: float(os.environ.get(n, d))
_D = env_config.derived()
LIMO_Z = _D['limo_z']                              # LIMO body origin height (LIMO model)
TABLE_TOP = _D['table_top']                        # config A1 (sim 0.09)
STICK_LEN = _D['stick_len']                        # config C1 (sim 0.21)
GRIP_FROM_TOP = E('GRIP_FROM_TOP', _D['grip_from_top'])   # tool point below the stick's top end (team lead: grasp near the top)
GRIP_TO_BOTTOM = STICK_LEN - GRIP_FROM_TOP         # 0.185
CENTER_AHEAD = GRIP_TO_BOTTOM - STICK_LEN / 2      # 0.080
LAY_AXIS_CLEAR = E('LAY_AXIS_CLEAR', 0.024)        # stick axis above the table top at release (real finger mesh 21.3 mm)
ZL = TABLE_TOP + LAY_AXIS_CLEAR - LIMO_Z           # tool z at release (base frame)
HIGH_ZB = E('HIGH_ZB', 0.18)                       # carry height (base frame): stick bottom at world 0.14
FRONT_CARRY = (k.J1[0] + 0.22085, k.J1_Y - 0.0016)   # front carry tool point (base frame; sim (0.2096, -0.0016))
HIGH_R = FRONT_CARRY[0] - k.J1[0]                  # carry radius from the joint1 axis (= the front carry pose)
HALF_L, HALF_W = 0.145, 0.110                      # wheel footprint (protos/LimoOmx.proto: wheels x +-0.1 r 0.045, y to +-0.11)
R_TURN = math.hypot(HALF_L, HALF_W)
CLEAR = E('SIDE_CLEAR', 0.010)                     # wheels to table edge at the final pose (drive clearance + leg error)
TURN_CLEAR = E('TURN_CLEAR', 0.020)                # extra gap for the full turn at waypoint S
DELTA = math.radians(E('SIDE_DELTA_DEG', 10.0))
FRONT_V0 = -(HALF_L + bp.DRIVE_CLEAR + bp.DRIVE_OVERSHOOT)   # head-on: base origin 16.5 cm before the edge (as base_pose)
ARM_MARGIN = E('ARM_MARGIN', 0.010)
TABLE_MARGIN = E('TABLE_MARGIN', 0.008)
DEPTH_MARGIN = E('DEPTH_MARGIN', 0.02)             # chosen point this much inside the reachable depth range
SEAT_END_IN = E('SEAT_END_IN', 0.015)              # stick ends at least this far inside the seat (depth)
DRIVE_OVERSHOOT = 0.015
LEG_TILT_MIN, LEG_TILT_MAX = 4.0, 13.0

# LIMO collision boxes in the base frame: centre, half extents (protos/LimoOmx.proto boundingObjects)
LIMO_BOXES = [
    ('body', (0.0, 0.0, 0.0), (0.065, 0.060, 0.050)),
    ('camera', (0.084, 0.0, 0.030), (0.010, 0.030, 0.0075)),
    ('lidar', (0.103, 0.0, -0.034), (0.032, 0.032, 0.008)),
] + [('wheel', (sx * 0.100, sy * 0.0875, -0.100), (0.045, 0.0225, 0.045)) for sx in (1, -1) for sy in (1, -1)]


def _T(x, y, z):
    m = np.eye(4); m[:3, 3] = (x, y, z); return m


def _R(axis, a):
    c, s = math.cos(a), math.sin(a); m = np.eye(4)
    i, j = {'x': (1, 2), 'y': (2, 0), 'z': (0, 1)}[axis]
    m[i, i], m[i, j], m[j, i], m[j, j] = c, -s, s, c
    return m


def frames(q):
    q1, q2, q3, q4, q5 = q
    f1 = _T(0, 0, k.MOUNT_Z) @ _T(k.J1[0], k.J1_Y, k.J1[1]) @ _R('z', q1)
    f2 = f1 @ _T(0, 0, k.J2_Z) @ _R('y', q2)
    f3 = f2 @ _T(k.A[0], 0, k.A[1]) @ _R('y', q3)
    f4 = f3 @ _T(k.L2, 0, 0) @ _R('y', q4)
    f5 = f4 @ _T(0.0287, 0, 0) @ _R('x', q5)
    return f1, f2, f3, f4, f5


def _seg(c, ax, hl, n):
    return [tuple(c[i] + t * ax[i] for i in range(3)) for t in np.linspace(-hl, hl, n)]


def _box(c, h, n=4):
    g = [np.linspace(-1, 1, n)] * 3
    return [(c[0] + a * h[0], c[1] + b * h[1], c[2] + d * h[2]) for a in g[0] for b in g[1] for d in g[2]]


_S3 = math.sin(0.3515), math.cos(0.3515)
# (link index, points in the link frame, radius, tag)
LINK_PTS = [
    (1, _seg((0.02075, 0, 0.05658), (_S3[0], 0, _S3[1]), 0.045, 7), 0.014, 'link2'),
    (2, _seg((0.081, 0, 0), (1, 0, 0), 0.06, 9), 0.013, 'link3'),
    (3, _box((0.0145, 0, 0), (0.015, 0.0175, 0.015)), 0.0, 'link4'),
    (4, _box((0.017, 0, 0), (0.017, 0.017, 0.013)), 0.0, 'link5'),
    (4, _box((0.0885, 0, 0), (0.006, 0.012, 0.009), 3), 0.0, 'pads'),
]


def arm_points(q, holding):
    """[(point base frame, radius, tag)] for the arm colliders (+ the held stick)."""
    fr = frames(q)
    out = []
    for li, pts, r, tag in LINK_PTS:
        m = fr[li]
        for p in pts:
            out.append((m[:3, :3] @ np.array(p) + m[:3, 3], r, tag))
    if holding:
        m = fr[4]
        tool = m[:3, :3] @ np.array([0.09193, 0, 0]) + m[:3, 3]
        ax = m[:3, 0]
        for t in np.linspace(-GRIP_FROM_TOP, GRIP_TO_BOTTOM, 23):
            out.append((tool + t * ax, 0.003, 'stick'))
    return out


def collisions(q, holding, pose, g, release=False):
    """List of 'tag-obstacle' hits for one joint vector. pose = base (x, y, yaw) in the world."""
    hits = set()
    x0, y0, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    for p, r, tag in arm_points(q, holding):
        for name, bc, bh in LIMO_BOXES:
            if tag in ('link2',) and name == 'body':
                continue   # link2 sits on top of the body (mount), it can only touch the body by folding back
            if all(abs(p[i] - bc[i]) <= bh[i] + r + ARM_MARGIN for i in range(3)):
                hits.add('%s-%s' % (tag, name))
        wx, wy, wz = x0 + c * p[0] - s * p[1], y0 + s * p[0] + c * p[1], p[2] + LIMO_Z
        u, v = st.to_seat(g, wx, wy)
        mg = r + TABLE_MARGIN
        if -mg <= v <= st.DEPTH + mg and abs(u) <= st.WIDTH / 2 + mg and wz < TABLE_TOP + mg:
            if not (release and tag == 'stick'):
                hits.add('%s-table' % tag)
    return sorted(hits)


def path_hits(seq, pose, g, n=12):
    """seq = [(name, q, holding)]; joint-space interpolation between consecutive poses (the trajectory controller)."""
    for (n0, a, _), (n1, b, h) in zip(seq, seq[1:]):
        for t in np.linspace(0, 1, n + 1)[1:]:
            q = [a[i] + (b[i] - a[i]) * t for i in range(5)]
            hit = collisions(q, h, pose, g, release=(n1 == 'PLACE' and t == 1.0))
            if hit:
                return '%s->%s (t=%.2f): %s' % (n0, n1, t, ','.join(hit))
    return ''


def q_high_front():
    return k.ik(FRONT_CARRY[0], FRONT_CARRY[1], HIGH_ZB, yaw=0.0)


def to_base(px, py, pose):
    x0, y0, yaw = pose
    dx, dy = px - x0, py - y0
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx + s * dy, -s * dx + c * dy


def lay_sequence(px, py, pose, center_ahead=None, side=True):
    """Arm poses for laying the stick (centre at world px, py) down from a base pose. Returns (seq, info) or raises."""
    ca = CENTER_AHEAD if center_ahead is None else center_ahead
    cx, cy = to_base(px, py, pose)
    q1 = k.q1_of(cx, cy)
    qf = q_high_front()
    if side:
        hx, hy = k.J1[0] + HIGH_R * math.cos(q1), k.J1_Y + HIGH_R * math.sin(q1)
        qs = k.ik(hx, hy, HIGH_ZB, yaw=q1)
    else:
        hx, hy, qs = FRONT_CARRY[0], FRONT_CARRY[1], qf
    _, tx, ty, ps = lp.poses(cx, cy, ZL, hx, hy, HIGH_ZB, center_ahead=ca)
    seq = [('HIGH_FRONT', qf, True)]
    if side:
        seq.append(('SIDE_HIGH', qs, True))
    down = True
    for name, q in ps:
        if name == 'UP':
            down = False
        seq.append((name, q, down))
    if side:
        seq.append(('SIDE_HIGH_EMPTY', qs, False))
    seq.append(('HIGH_FRONT_EMPTY', qf, False))
    yaw_w = math.degrees(pose[2] + q1)
    return seq, dict(q1_deg=math.degrees(q1), tool=(tx, ty), yaw_w=yaw_w)


def sweep(delta):
    """Max distance of the wheel footprint towards the table while turning the last `delta` in place (side-on)."""
    return max(HALF_L * math.sin(a) + HALF_W * math.cos(a) for a in np.linspace(0, delta, 20))


def side_pose(ut, sigma, g):
    """Final base pose (world x, y, yaw) for a side-on arrival with joint1 on the depth line u = ut."""
    vo = -(CLEAR + sweep(DELTA))
    uo = ut + (-k.J1[0]) * sigma           # joint1 is 11.25 mm behind the base origin along the heading (sigma*left)
    wx, wy = st.to_world(g, uo, vo)
    lx, ly = g['left']
    return (wx, wy, math.atan2(sigma * ly, sigma * lx)), uo, vo


def front_pose(ut, g):
    vo = FRONT_V0
    wx, wy = st.to_world(g, ut, vo)
    nx, ny = g['n']
    return (wx, wy, math.atan2(ny, nx)), ut, vo


def feasible(px, py, pose, g, side, ca=None):
    try:
        seq, info = lay_sequence(px, py, pose, center_ahead=ca, side=side)
    except ValueError as e:
        return False, 'IK: %s' % e, None, None
    h = path_hits(seq, pose, g)
    return (not h), h, seq, info


def depth_range(ut, g, mode, ca=None, v_max=0.40, step=0.005):
    """Feasible stick-centre depths v (from the table edge) at column u = ut. Returns list of v and a sample reason."""
    ok, why = [], {}
    for v in np.arange(0.0, v_max + 1e-9, step):
        px, py = st.to_world(g, ut, v)
        if mode == 'side':
            res = None
            for sigma in (1, -1):
                pose, _, _ = side_pose(ut, sigma, g)
                f, h, _, _ = feasible(px, py, pose, g, True, ca)
                if f:
                    res = True; break
                why[round(v, 3)] = h
            if res:
                ok.append(round(v, 3))
        else:
            pose, _, _ = front_pose(ut, g)
            f, h, _, _ = feasible(px, py, pose, g, False, ca)
            if f:
                ok.append(round(v, 3))
            else:
                why[round(v, 3)] = h
    return ok, why


def intervals(vs, step=0.005):
    out = []
    for v in vs:
        if out and abs(v - out[-1][1] - step) < 1e-6:
            out[-1][1] = v
        else:
            out.append([v, v])
    return out


def columns(g):
    """Cutlery column (u) per seat: right of the plate = RIGHT_IN from the seat's right edge (seats.py)."""
    return {kk: g['seats'][kk]['pu'] for kk in (1, 2)}


def stand_depths(ut, g, tab):
    """Existing method (head-on approach lanes + base_pose ADR-4 + standing release, old grasp) for comparison."""
    ok = []
    for v in np.arange(0.0, 0.30 + 1e-9, 0.01):
        px, py = st.to_world(g, ut, v)
        p, _, _ = st.reachable(px, py, tab)
        if p and p['MARGIN'] >= st.REACH_MARGIN:
            ok.append(round(v, 3))
    return ok


def fmt(iv):
    return ' '.join('%.3f..%.3f' % (a, b) for a, b in iv) if iv else 'none'


def choose_point(ut, g):
    """Deepest comfortable point: inside the reachable range by DEPTH_MARGIN, stick fully inside the seat."""
    vs, _ = depth_range(ut, g, 'side')
    if not vs:
        return None, vs
    iv = max(intervals(vs), key=lambda a: a[1] - a[0])
    lo_seat, hi_seat = STICK_LEN / 2 + SEAT_END_IN, st.SEAT_D - STICK_LEN / 2 - SEAT_END_IN
    lo, hi = max(iv[0] + DEPTH_MARGIN, lo_seat), min(iv[1] - DEPTH_MARGIN, hi_seat)
    if lo > hi:
        lo, hi = max(iv[0], lo_seat), min(iv[1], hi_seat)
        if lo > hi:
            return None, vs
    return round(hi, 3), vs


def approach(px, py, g):
    ut, vt = st.to_seat(g, px, py)
    best = None
    for sigma in (1, -1):
        pose, uo, vo = side_pose(ut, sigma, g)
        f, h, _, info = feasible(px, py, pose, g, True)
        if not f:
            continue
        vs = -(R_TURN + CLEAR + TURN_CLEAR)
        L = (vo - vs) / math.sin(DELTA)
        us = uo - sigma * L * math.cos(DELTA)
        sx, sy = st.to_world(g, us, vs)
        lx, ly = g['left']; nx, ny = g['n']
        dx, dy = sigma * lx * math.cos(DELTA) + nx * math.sin(DELTA), sigma * ly * math.cos(DELTA) + ny * math.sin(DELTA)
        dist = math.hypot(sx, sy)                    # from home (0, 0)
        cand = dict(SIGMA=sigma, S_X=sx, S_Y=sy, S_YAW=math.degrees(math.atan2(dy, dx)), F_X=pose[0], F_Y=pose[1],
                    F_YAW=math.degrees(pose[2]), L=L, V_O=vo, U_O=uo, YAW_W=info['yaw_w'], DIST=dist)
        if best is None or dist < best['DIST']:
            best = cand
    return best


def main(a):
    cmd = a[0]
    if cmd in ('depth', 'points'):
        tx, ty, tyaw = map(float, a[1:4])
        g = st.geometry(tx, ty, tyaw)
        cols = columns(g)
        if cmd == 'depth':
            print('stick-centre depth v from the robot-side table edge (m), stick along the depth direction')
            print('side-on base: origin %.4f m before the edge (clearance %.3f + final-turn sweep %.4f, DELTA %.0f deg); '
                  'head-on: origin %.4f m before the edge (wheels 0.145 + clearance %.3f + overshoot %.3f)' % (
                      -side_pose(0, 1, g)[2], CLEAR, sweep(DELTA), math.degrees(DELTA), -FRONT_V0, bp.DRIVE_CLEAR, bp.DRIVE_OVERSHOOT))
            for kk, ut in cols.items():
                wx, wy = st.to_world(g, ut, 0)
                print('seat %d column u=%.3f (world y=%.3f):' % (kk, ut, wy))
                for label, mode, ca in (('side-on lay-down, near-top grasp', 'side', None),
                                        ('head-on lay-down, near-top grasp', 'front', None),
                                        ('head-on lay-down, old grasp (5.3 cm below top)', 'front', 0.1567 - STICK_LEN / 2)):
                    vs, why = depth_range(ut, g, mode, ca)
                    iv = intervals(vs)
                    print('  %-48s centre depth %s' % (label, fmt(iv)))
                    if vs:
                        print('  %-48s whole stick on the table needs centre >= %.3f; far end reaches %.3f' % ('', STICK_LEN / 2, max(vs) + STICK_LEN / 2))
                    for v in (0.10, 0.15, 0.20, 0.25):
                        if round(v, 3) in why:
                            print('  %-48s   v=%.2f blocked: %s' % ('', v, why[round(v, 3)]))
                sd = stand_depths(ut, g, (tx, ty, tyaw))
                print('  %-48s fallen-stick centre depth %s (stick orientation not controlled)' % (
                    'head-on standing release (existing, ADR-4)', fmt(intervals(sd, 0.01))))
        else:
            for kk, ut in cols.items():
                v, vs = choose_point(ut, g)
                print('SEAT%d_RANGE="%s"' % (kk, fmt(intervals(vs))))
                if v is None:
                    print('SEAT%d_OK=0' % kk); continue
                px, py = st.to_world(g, ut, v)
                ap = approach(px, py, g)
                print('SEAT%d_OK=%d\nSEAT%d_PX=%.4f\nSEAT%d_PY=%.4f\nSEAT%d_DEPTH=%.3f' % (kk, 1 if ap else 0, kk, px, kk, py, kk, v))
                print('SEAT%d_LANE=0\nSEAT%d_YAW_TARGET=%.2f' % (kk, kk, math.degrees(math.atan2(g['n'][1], g['n'][0]))))
        return
    if cmd == 'approach':
        px, py, tx, ty, tyaw = map(float, a[1:6])
        g = st.geometry(tx, ty, tyaw)
        ap = approach(px, py, g)
        if not ap:
            print('OK=0'); print('REASON=%s' % shlex.quote('no collision-free side-on lay-down')); return
        print('OK=1')
        for key in ('SIGMA', 'S_X', 'S_Y', 'S_YAW', 'F_X', 'F_Y', 'F_YAW', 'L', 'V_O', 'YAW_W'):
            print('%s=%s' % (key, ('%d' % ap[key]) if key == 'SIGMA' else '%.4f' % ap[key]))
        return
    if cmd == 'leg':
        ox, oy, oyaw, px, py, tx, ty, tyaw, sigma = map(float, a[1:10])
        g = st.geometry(tx, ty, tyaw)
        ut, _ = st.to_seat(g, px, py)
        _, uo, vo = side_pose(ut, int(sigma), g)
        _, vcur = st.to_seat(g, ox, oy)
        nx, ny = g['n']
        h = math.radians(oyaw)
        rate = math.cos(h) * nx + math.sin(h) * ny       # dv per metre driven
        L = (vo - vcur) / rate if abs(rate) > 0.05 else 0.0
        lx, ly = g['left']
        final = math.degrees(math.atan2(sigma * ly, sigma * lx))
        turn = (final - oyaw + 180) % 360 - 180
        # aim the leg at the final pose F itself (2026-10-31 try 1: fixing only the edge distance left the base 5 cm
        # short along the edge after a 6 mm go_to_pose error at S -> stick yaw error 8.7 deg). Keep the tilt towards the
        # table within LEG_TILT_MIN..MAX so the final in-place turn still clears the table (sweep(13 deg) = 0.139 m).
        fx, fy = st.to_world(g, uo, vo)
        bear = math.atan2(fy - oy, fx - ox)
        tilt = math.degrees(math.asin(max(-1.0, min(1.0, math.cos(bear) * nx + math.sin(bear) * ny))))
        if LEG_TILT_MIN <= tilt <= LEG_TILT_MAX:
            aim = (math.degrees(bear) - oyaw + 180) % 360 - 180
            L = math.hypot(fx - ox, fy - oy)
        else:
            aim = 0.0
        print('L=%.4f\nL_CMD=%.4f\nTURN=%.3f\nV_CUR=%.4f\nV_O=%.4f\nAIM=%.3f\nTILT=%.2f' % (
            L, max(0.0, L - DRIVE_OVERSHOOT), turn, vcur, vo, aim, tilt))
        return
    if cmd == 'lay':
        px, py, ox, oy, oyaw, tx, ty, tyaw = map(float, a[1:9])
        g = st.geometry(tx, ty, tyaw)
        pose = (ox, oy, math.radians(oyaw))
        f, h, seq, info = feasible(px, py, pose, g, True)
        if seq is None:
            print('OK=0'); print('REASON=%s' % shlex.quote(h)); return
        print('OK=%d' % (1 if f else 0))
        if not f:
            print('REASON=%s' % shlex.quote('collision: ' + h))
        print('EXP_YAW=%.3f\nQ1_DEG=%.2f' % (info['yaw_w'], info['q1_deg']))
        names = []
        for name, q, _ in seq:
            nm = name.replace('HIGH_FRONT_EMPTY', 'HF2').replace('SIDE_HIGH_EMPTY', 'SH2')
            names.append(nm)
            print('LQ_%s="[%s]"' % (nm, ', '.join('%.4f' % v for v in q)))
        print('L_SEQ=%s' % shlex.quote(' '.join(names)))
        return
    if cmd == 'check':
        q = list(map(float, a[1:6]))
        g = st.geometry(_D['table_x'], _D['table_y'], _D['table_yaw_deg'])
        print(collisions(q, True, (0, 0, 0), g))
        return
    print(__doc__)


if __name__ == '__main__':
    main(sys.argv[1:])
