#!/usr/bin/env python3
"""Paper-cup demo planner (2026-11-02, team lead: cups instead of chopsticks for the 11/5 demo).

Scene (config/environment.yaml, holder.B3_type stand + cups + table):
  식기함 B3_tray_length x B3_tray_width x B4 at B1: stand = solid flat-topped block (11-02 real one), tray = open box;
  long side towards the parked joint1 axis (B3_tray_yaw_deg null).
  3 paper cups MOUTH DOWN, 2-tier pyramid: two on the stand top / tray floor along the long side (near = towards the arm, far),
  rims 1 mm apart, one on top resting on their upturned bases. Cups are not nested.
  small table A1/A2 (15.8 x 15.6 x 4.5 cm box) on the robot's left, further forward (A4/A5).
Task (11-02, team lead): cups.count / CUPS_N = 1 (default): only the TOP cup, placed mouth down at the cup spot of
the one-person setting on the small table (ADR-8 scaled: plate centre, utensils right, cup = guest's left + inner
side; setting.guest_edge / cup_left / cup_inner). The two bottom cups stay in the tray.
CUPS_N = 3: all three, one at a time (top, near bottom, far bottom), at cups.targets (far row first).

Why the tray's long side points at the arm: the fingers close tangentially (q5 = 0, across the arm's radial
direction). Two bottom cups side by side tangentially would leave no room for a finger between them; one behind
the other (radially) leaves the far cup behind the fingertips, and the near one is picked first.

Layout (11-02, team lead): TRAY - LIMO - TABLE in a line. The LIMO starts at the config origin, drives STRAIGHT in
to cups.park_x and parks between the tray (left, joint1 ~ +90 deg) and the table (right, joint1 ~ -90 deg); it does
not drive while holding a cup. The arm swings from the tray to the table along an arc through the front at the carry
height (arc(), joint1 never wrapped, real limit +-2.6047). Afterwards the robot backs out to the start.

Grasp: side grasp, gripper tilted PITCH below horizontal (first of cups.pitch_deg that passes the real joint limits
and the collision model), q5 = 0, pad centre on the cup axis. Open (open_cmd) above the cup, straight down in 3 cm
steps, close to (cup diameter at the grasp height - squeeze), straight up until the rim is lift_clear above the
lower cups / tray wall, up to the carry height (rim at carry_rim_z). Place: across at the carry height, straight down
until the rim is place_drop above the table, open to release_cmd, straight up. No wrist roll or tilt: the cup stays
upright the whole time (centre of mass near the grasp, little torque in the fingers).

Collision model (planning; every joint-space move sampled 12x): arm links 2-5 (scripts/side_place.py), both fingers
as point sets at the commanded opening with the REAL finger height (+-21.3 mm, follower_07 STL), the held cup
(frustum surface points) against the LIMO boxes, the table box, the tray walls and the other cups (frusta).

usage:
  cups.py plan [TX TY TYAW]              scene + targets (KEY=VALUE for bash). Table pose default = config.
  cups.py pick K OX OY OYAW [Q_START]    pick poses for cup K (1..3) from the odom pose (base frame), KEY=VALUE
  cups.py place K OX OY OYAW TX TY TYAW Q_START PITCH   place poses for cup K from the carry pose Q_START (pick pitch)
  cups.py check                          whole task from the nominal poses (home / park), joint margins
"""
import math
import os
import shlex
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import env_config  # noqa: E402
import omx_ik as k  # noqa: E402
import side_place as sp  # noqa: E402

E = lambda n, d: float(os.environ.get(n, d))
_C = env_config.load()
_D = _C['d']
CU, H, T, SET = _C['cups'], _C['holder'], _C['table'], _C['setting']
LIMO_Z = _D['limo_z']
CUP_H, RIM_D, BASE_D = CU['E1_height'], CU['E2_rim_diameter'], CU['E3_base_diameter']
N_WORLD = 3                              # cups in the pyramid (the world always has 3)
N_CUPS = int(os.environ.get('CUPS_N') or CU.get('count') or 1)   # cups to move: 1 = the top cup to the setting's cup spot
if N_CUPS not in (1, 3):
    raise SystemExit('CUPS_N / cups.count must be 1 or 3')
NAMES = {1: 'top', 2: 'bottom near', 3: 'bottom far'}
PAD_INSET = 0.0034                       # tool point beyond the pad centre (URDF)
FINGER_HALF_H = E('FINGER_HALF_H', 0.0213)   # real finger mesh height +-21.3 mm (sim pad 9 mm)
STEP = float(os.environ.get('CUP_STEP') or CU.get('step') or 0.03)   # Cartesian step of straight moves (m)
CHECK_LIFT = 0.02                        # small lift before the grasp check
LINK_MARGIN = E('CUP_LINK_MARGIN', 0.010)
FINGER_MARGIN = E('CUP_FINGER_MARGIN', 0.004)
HELD_MARGIN = E('CUP_HELD_MARGIN', 0.005)
WHEEL_Y = 0.11                           # LIMO wheel outer side (protos/LimoOmx.proto)

# tray / stand (식기함). 11-02 team lead: the real one is a solid flat-topped stand (B3_type stand), cups ON it.
STAND = _D['holder_type'] == 'stand'
TRAY_C = (H['B1_x'], H['B1_y'])
TRAY_Z = H['B2_base_height']
FLOOR_Z = TRAY_Z + (H['B4_height'] if STAND else H['B3_floor'])   # what the bottom cups' rims stand on
TRAY_WALL_TOP = TRAY_Z + H['B4_height']
_ty = H.get('B3_tray_yaw_deg')
_PARK0 = CU['park_x'] if CU.get('park_x') is not None else 0.0     # joint1 world x at the parking pose (heading +x)
TRAY_YAW = (math.radians(_ty) if _ty is not None
            else math.atan2(TRAY_C[1] - k.J1_Y, TRAY_C[0] - (_PARK0 + k.J1[0])))
TRAY_U = (math.cos(TRAY_YAW), math.sin(TRAY_YAW))      # long side (away from the arm when automatic)
TRAY_V = (-TRAY_U[1], TRAY_U[0])
# pyramid on the stand: its own centre (cups.pyramid_offset from the stand centre) and axis (bottom cups one behind the
# other as seen from the parked joint1, so no finger has to go between two touching cups)
_po = CU.get('pyramid_offset') or [0.0, 0.0]
PYR_C = (TRAY_C[0] + _po[0], TRAY_C[1] + _po[1])
_py = CU.get('pyramid_yaw_deg')
PYR_YAW = (math.radians(_py) if _py is not None
           else math.atan2(PYR_C[1] - k.J1_Y, PYR_C[0] - (_PARK0 + k.J1[0])))
PYR_U = (math.cos(PYR_YAW), math.sin(PYR_YAW))
CUP_GAP = 0.001


def cup_d(h):
    """Cup diameter at height h above its rim (mouth down: the rim is the bottom)."""
    return RIM_D + (BASE_D - RIM_D) * max(0.0, min(1.0, h / CUP_H))


def grip_h(kk):
    return CU['grip_h_top'] if kk == 1 else CU['grip_h_bottom']


def gap_of(g):
    """Gap between the sim finger pads (inner faces) at gripper_joint_1 = g (protos/OmxFArm.proto geometry)."""
    return 0.0183 + 0.118 * math.sin(g) - 0.018 * math.cos(g)


def cmd_for_gap(gap):
    lo, hi = -0.2, 1.0
    for _ in range(60):
        m = (lo + hi) / 2
        lo, hi = (m, hi) if gap_of(m) < gap else (lo, m)
    return (lo + hi) / 2


# Finger geometry (protos/OmxFArm.proto): hinges at link5 (0.0295, +0.0075) / (0.0295, -0.0108), rotating about the
# link5 z axis, pad inner face 9 mm inside the finger line from 53 to 65 mm along the finger.
# 11-02 sim: with the gripper near horizontal (pitch 30) the cup axis is parallel to the hinge axes; the tilted pad faces
# (~26 deg at contact on a 6 cm cup) and the pads' arc motion pushed the light cup out of the fingers (3 tries: 1.2 cm,
# 1.2 cm, 0.6-0.75 cm, never lifted; a slow 3 s close did not help). TOP-DOWN (pitch >= 45): the cup axis runs along the
# gripper axis, the pads touch the cup with the back (inner) edge of their faces and push only horizontally - the
# squeeze cannot expel the cup, and while closing it is supported from below. Contact height = tool + EDGE_ABOVE.
def _rot(g, xf, yf, hinge):
    return hinge[0] + xf * math.cos(g) - yf * math.sin(g), hinge[1] + xf * math.sin(g) + yf * math.cos(g)


def _solve(f):
    lo, hi = 0.0, 1.0
    for _ in range(60):
        m = (lo + hi) / 2
        lo, hi = (m, hi) if f(m) < 0 else (lo, m)
    return (lo + hi) / 2


def contact_geom(kk, pitch):
    """(contact angle g_c, b): b = signed offset of the contact centre on the cup axis from the tool point along the
    gripper axis (+ = beyond the tool). Top-down: back pad edge on the cup side; side: pad face centre tangent."""
    R = cup_d(grip_h(kk)) / 2
    yc = sp.TOOL_PT[1]
    if pitch >= math.radians(45):
        g = _solve(lambda g: _rot(g, 0.053, -0.009, (0.0295, 0.0075))[1] - (yc + R))
        return g, _rot(g, 0.053, -0.009, (0.0295, 0.0075))[0] - sp.TOOL_PT[0]
    g = _solve(lambda g: 0.0075 + 0.059 * math.sin(g) - (0.009 + R) * math.cos(g) - yc)
    return g, 0.0295 + 0.059 * math.cos(g) + (0.009 + R) * math.sin(g) - sp.TOOL_PT[0]


def close_cmd(kk, pitch):
    """Close a little past the contact angle (squeeze in m of pad travel, ~0.12 m/rad): gentle in a current-limited
    real gripper (확인 필요), full stall torque in the sim."""
    if _real() and CU.get('real_close_cmd') is not None:
        return CU['real_close_cmd']          # measured on the real gripper (11-03)
    return contact_geom(kk, pitch)[0] - CU['squeeze'] / 0.12


def _real():
    return os.environ.get('ROBOT_MODE', '') == 'real'


def grasp_min(kk, pitch):
    """gripper_joint_1 at/above this after closing = the cup is between the pads (blocked)."""
    if _real() and CU.get('real_grasp_min') is not None:
        return CU['real_grasp_min']
    return contact_geom(kk, pitch)[0] - CU.get('grasp_check_below', 0.025)


def initial_cups():
    """{k: (x, y, rim z)} world, k = pick order (1 top, 2 bottom near, 3 bottom far)."""
    s = (RIM_D + CUP_GAP) / 2
    cx, cy = PYR_C
    return {1: (cx, cy, FLOOR_Z + CUP_H),
            2: (cx - s * PYR_U[0], cy - s * PYR_U[1], FLOOR_Z),
            3: (cx + s * PYR_U[0], cy + s * PYR_U[1], FLOOR_Z)}


def table_pose(tx=None, ty=None, tyaw=None):
    return (_D['table_x'] if tx is None else tx, _D['table_y'] if ty is None else ty,
            math.radians(_D['table_yaw_deg'] if tyaw is None else tyaw))


GUEST_EDGES = {'+x': (1.0, 0.0), '-x': (-1.0, 0.0), '+y': (0.0, 1.0), '-y': (0.0, -1.0)}


def cup_spot_offset():
    """Cup spot of the one-person setting (ADR-8 scaled to the small table), table frame: guest's left + inner side.
    The guest sits at setting.guest_edge facing into the table; left = facing direction turned +90 deg."""
    e = GUEST_EDGES[str(SET['guest_edge'])]
    inner = (-e[0], -e[1])                 # away from the guest = the guest's facing direction
    left = (-inner[1], inner[0])
    return (SET['cup_left'] * left[0] + SET['cup_inner'] * inner[0], SET['cup_left'] * left[1] + SET['cup_inner'] * inner[1])


def targets(tp):
    tx, ty, ta = tp
    c, s = math.cos(ta), math.sin(ta)
    offs = [cup_spot_offset()] if N_CUPS == 1 else CU['targets']
    if N_CUPS != 1 and ty < 0:      # 3-cup layout is written for a table on the robot's left: mirror for the right
        offs = [(dx, -dy) for dx, dy in offs]
    return {i + 1: (tx + c * dx - s * dy, ty + s * dx + c * dy, _D['table_top']) for i, (dx, dy) in enumerate(offs)}


def park_x(tp):
    """Base x of the PICK spot (straight drive along +x from the start = config origin). cups.park_x, else the
    joint1 axis beside the table centre."""
    return CU['park_x'] if CU.get('park_x') is not None else tp[0] - k.J1[0]


PLACE_DX = float(CU.get('place_dx') or 0.0)   # 11-02: drive this far (forward) holding the cup, pick spot -> place spot


def place_pose(pick_pose):
    x, y, yaw = pick_pose
    return (x + PLACE_DX * math.cos(yaw), y + PLACE_DX * math.sin(yaw), yaw)


def to_base(x, y, pose):
    x0, y0, yaw = pose
    dx, dy = x - x0, y - y0
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx + s * dy, -s * dx + c * dy


def to_world(p, pose):
    x0, y0, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (x0 + c * p[0] - s * p[1], y0 + s * p[0] + c * p[1], p[2] + LIMO_Z)


# ---------------------------------------------------------------- collision model
def finger_points(f5, g):
    """Points (base frame) of both fingers at opening g: inner face to a little outside, real height."""
    out = []
    for hinge, sgn in (((0.0295, 0.0075), 1), ((0.0295, -0.0108), -1)):
        a = sgn * g
        ca, sa = math.cos(a), math.sin(a)
        for xf in (0.012, 0.03, 0.045, 0.055, 0.065):
            for yf in (-0.009 * sgn, 0.004 * sgn):
                px, py = hinge[0] + ca * xf - sa * yf, hinge[1] + sa * xf + ca * yf
                for zf in (-FINGER_HALF_H, 0.0, FINGER_HALF_H):
                    out.append(f5[:3, :3] @ np.array([px, py, zf]) + f5[:3, 3])
    return out


def held_cup_points(f5, kk):
    """Surface points of the held cup (upright, axis at the pad centre), base frame."""
    R, o = f5[:3, :3], f5[:3, 3]
    tool = R @ np.array(sp.TOOL_PT) + o
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    b = contact_geom(kk, pitch)[1]
    centre = tool + b * R[:, 0]
    if pitch >= math.radians(45):   # top-down: the cup axis is vertical through the contact centre
        centre = np.array([tool[0], tool[1], centre[2]]) + b * np.array([R[0, 0], R[1, 0], 0.0])
    rim = centre[2] - grip_h(kk)
    pts = []
    for hh in (0.0, CUP_H / 2, CUP_H):
        r = cup_d(hh) / 2
        for i in range(12):
            a = 2 * math.pi * i / 12
            pts.append(np.array([centre[0] + r * math.cos(a), centre[1] + r * math.sin(a), rim + hh]))
    return pts


def _in_cup(w, c, m, mz=None):
    hh = w[2] - c[2]
    mz = m if mz is None else mz
    if hh < -m or hh > CUP_H + mz:
        return False
    return math.hypot(w[0] - c[0], w[1] - c[1]) <= cup_d(hh) / 2 + m


def _in_table(w, tp, m, mz=None):
    u, v = to_base(w[0], w[1], (tp[0], tp[1], tp[2]))
    mz = m if mz is None else mz
    return abs(u) <= _D['table_depth'] / 2 + m and abs(v) <= _D['table_width'] / 2 + m and w[2] <= _D['table_top'] + mz


def _in_tray_wall(w, m):
    if w[2] > TRAY_WALL_TOP + m:
        return False
    dx, dy = w[0] - TRAY_C[0], w[1] - TRAY_C[1]
    a, b = abs(dx * TRAY_U[0] + dy * TRAY_U[1]), abs(dx * TRAY_V[0] + dy * TRAY_V[1])
    L2, W2, t = H['B3_tray_length'] / 2, H['B3_tray_width'] / 2, H['B3_wall']
    inside_outer = a <= L2 + m and b <= W2 + m
    if STAND:   # solid block
        return inside_outer
    inside_inner = a <= L2 - t - m and b <= W2 - t - m
    return inside_outer and (not inside_inner or w[2] <= FLOOR_Z + m)


def collisions(q, g, held, pose, tp, cups, target=None):
    """Hits for one joint vector. cups = {k: (x, y, rim z)} still standing (world); held = cup index or None;
    target = the cup being grasped (fingers may touch it, links may not)."""
    hits = set()
    lifting = bool(held) and held > 100        # straight lift out of its resting place: the held cup skips tray/cups
    if lifting:
        held -= 100
    fr = sp.frames(q)
    groups = [('link', [(p, r) for p, r, tag in sp.arm_points(q, False) if tag != 'pads'], LINK_MARGIN),
              ('finger', [(p, 0.0) for p in finger_points(fr[4], g)], FINGER_MARGIN)]
    if held:
        groups.append(('cup', [(p, 0.0) for p in held_cup_points(fr[4], held)], HELD_MARGIN))
    for tag, pts, m in groups:
        for p, r in pts:
            for name, bc, bh in sp.LIMO_BOXES:
                if tag == 'link' and name == 'body' and p[2] > 0.0:
                    continue   # link2 sits on the body (mount)
                if all(abs(p[i] - bc[i]) <= bh[i] + r + m for i in range(3)):
                    hits.add('%s-limo_%s' % (tag, name))
            w = to_world(p, pose)
            if _in_table(w, tp, r + m, mz=0.002 if tag == 'cup' else None):   # held cup released place_drop above
                hits.add('%s-table' % tag)
            if tag == 'cup' and lifting:
                continue
            if _in_tray_wall(w, r + m):
                hits.add('%s-tray' % tag)
            for ck, c in cups.items():
                if ck == held or (ck == target and tag == 'finger'):
                    continue
                # the held cup may rest ON another cup (the top cup on the bottom ones when the lift starts)
                if _in_cup(w, c, r + m, mz=-0.002 if tag == 'cup' else None):
                    hits.add('%s-cup%d' % (tag, ck))
    return sorted(hits)


def path_hits(seq, pose, tp, cups, target=None, n=12):
    """seq = [(name, q, g, held)]; joint-space interpolation (the trajectory controller)."""
    for (n0, a, _, _), (n1, b, g, h) in zip(seq, seq[1:]):
        for t in np.linspace(0, 1, n + 1)[1:]:
            q = [a[i] + (b[i] - a[i]) * t for i in range(5)]
            hit = collisions(q, g, h, pose, tp, cups, target)
            if hit:
                return '%s->%s (t=%.2f): %s' % (n0, n1, t, ','.join(hit))
    return ''


# ---------------------------------------------------------------- sequences
def _steps(z0, z1):
    n = max(1, int(math.ceil(abs(z1 - z0) / STEP - 1e-9)))
    return [z0 + (z1 - z0) * i / n for i in range(1, n + 1)]


def carry_rim():
    """Rim height while carrying / swinging: carry_clear above the highest top (lower tier of the pyramid, the table
    top plus a placed cup when several cups are moved). cups.carry_rim_z (old key) overrides."""
    if CU.get('carry_rim_z') is not None:
        return CU['carry_rim_z']
    tops = [FLOOR_Z + CUP_H, TRAY_WALL_TOP, _D['table_top'] + (CUP_H if N_CUPS > 1 else 0.0)]
    return max(tops) + CU['carry_clear']


def carry_zw(kk):
    return carry_rim() + grip_h(kk)


def _tool(bx, by, zw, pitch, kk):
    """Tool point (base x, y) and its height offset so the pads touch cup kk (axis at bx, by) at height zw."""
    q1 = k.q1_of(bx, by)
    b = contact_geom(kk, pitch)[1]
    return bx - b * math.cos(pitch) * math.cos(q1), by - b * math.cos(pitch) * math.sin(q1), zw + b * math.sin(pitch)


ARC_STEP = 0.35                         # rad of joint1 per waypoint when the arm swings (left tray <-> right table)


def arc(q_start, tx, ty, z, pitch, g, held, prefix):
    """Cartesian waypoints at height z (world) along an arc around joint1 from the tool point of q_start to above
    (tx, ty): the arm swings through the FRONT (joint1 angles are not wrapped, so it never passes behind)."""
    x0, y0, _ = k.fk(q_start)
    a0, a1 = math.atan2(y0 - k.J1_Y, x0 - k.J1[0]), math.atan2(ty - k.J1_Y, tx - k.J1[0])
    r0, r1 = math.hypot(x0 - k.J1[0], y0 - k.J1_Y), math.hypot(tx - k.J1[0], ty - k.J1_Y)
    n = max(3, int(math.ceil(abs(a1 - a0) / ARC_STEP)))
    out = []
    for i in range(1, n + 1):
        f = i / n
        a, r = a0 + (a1 - a0) * f, r0 + (r1 - r0) * f
        out.append(('%s%d' % (prefix, i), k.ik_q5(k.J1[0] + r * math.cos(a), k.J1_Y + r * math.sin(a), z - LIMO_Z, 0.0, pitch), g, held))
    return out


def pick_seq(kk, pose, pitch, q_start=None):
    c = initial_cups()[kk]
    bx, by = to_base(c[0], c[1], pose)
    gh = grip_h(kk)
    tx, ty, dz = _tool(bx, by, 0.0, pitch, kk)
    zg = c[2] + gh                                         # world, pad contact height
    zabove = max(carry_zw(kk), c[2] + CUP_H + FINGER_HALF_H + 0.015)
    # what the rim must clear on the straight lift: the lower tier's tops (the top cup sits on them; a bottom cup stands
    # 1 mm from its neighbour), and the tray wall
    below = max(FLOOR_Z + CUP_H, TRAY_WALL_TOP) if (kk == 1 or kk < N_WORLD) else TRAY_WALL_TOP
    zlift = max(zg, below + CU['lift_clear'] + gh)
    ik = lambda z: k.ik_q5(tx, ty, z + dz - LIMO_Z, 0.0, pitch)
    go, gc = CU['open_cmd'], close_cmd(kk, pitch)
    seq = [('START', q_start, go, None)] if q_start else []
    if q_start:     # coming back from the table side: swing through the front at the approach height
        seq += arc(q_start, tx, ty, zabove + dz, pitch, go, None, 'PK_A')[:-1]
    seq.append(('PK_HIGH', ik(zabove), go, None))
    for i, z in enumerate(_steps(zabove, zg)[:-1]):
        seq.append(('PK_D%d' % (i + 1), ik(z), go, None))
    seq.append(('PK_GRASP', ik(zg), go, None))
    seq.append(('PK_CHECK', ik(zg + CHECK_LIFT), gc, kk + 100))   # +100: lifting straight out (collisions())
    ups = _steps(zg + CHECK_LIFT, zlift)
    for i, z in enumerate(ups[:-1]):
        seq.append(('PK_L%d' % (i + 1), ik(z), gc, kk + 100))
    seq.append(('PK_LIFT', ik(zlift), gc, kk + 100))
    zc = carry_zw(kk)
    if zc > zlift + 1e-6:
        for i, z in enumerate(_steps(zlift, zc)[:-1]):
            seq.append(('PK_U%d' % (i + 1), ik(z), gc, kk))
        seq.append(('PK_CARRY', ik(zc), gc, kk))
    else:
        seq.append(('PK_CARRY', ik(zlift), gc, kk))
    return seq, dict(tool=(tx, ty), grasp_zw=zg, lift_zw=zlift, carry_zw=max(zc, zlift), close=gc)


def place_seq(kk, pose, tp, pitch, q_start):
    t = targets(tp)[kk]
    bx, by = to_base(t[0], t[1], pose)
    gh = grip_h(kk)
    tx, ty, dz = _tool(bx, by, 0.0, pitch, kk)
    zc = carry_zw(kk)
    zp = t[2] + CU['place_drop'] + gh
    gc, gr = close_cmd(kk, pitch), CU['release_cmd']
    ik = lambda x, y, z: k.ik_q5(x, y, z + dz - LIMO_Z, 0.0, pitch)
    seq = [('START', q_start, gc, kk)]
    # swing at the carry height along an arc through the front to above the target (the pick pose is on the left)
    seq += arc(q_start, tx, ty, zc + dz, pitch, gc, kk, 'PL_M')
    for i, z in enumerate(_steps(zc, zp)[:-1]):
        seq.append(('PL_D%d' % (i + 1), ik(tx, ty, z), gc, kk))
    seq.append(('PL_PLACE', ik(tx, ty, zp), gc, kk))
    zu = max(zc, _D['table_top'] + CUP_H + FINGER_HALF_H + 0.015)
    ups = _steps(zp, zu)
    for i, z in enumerate(ups[:-1]):
        seq.append(('PL_U%d' % (i + 1), ik(tx, ty, z), gr, None))
    seq.append(('PL_UP', ik(tx, ty, zu), gr, None))
    return seq, dict(tool=(tx, ty), place_zw=zp, target=t)


def standing(kk, phase):
    """Cups that are obstacles: phase 'pick' -> the ones still in the tray (k..3) + placed (<k) on the table;
    'place' -> placed (<k) on the table + still in the tray (>k)."""
    ic = initial_cups()
    out = {j: ic[j] for j in range(kk + (0 if phase == 'pick' else 1), N_WORLD + 1)}
    return out


def placed_obstacles(kk, tp):
    t = targets(tp)
    return {10 + j: (t[j][0], t[j][1], t[j][2]) for j in range(1, kk)}


MARGIN_MIN = E('CUP_MARGIN_MIN', 0.15)   # rad to the real joint limits (joint2..4) for a pitch to be preferred


def seq_margin(seqs):
    m = 9.0
    for s_ in seqs:
        for _, q, _, _ in s_:
            if q is None:
                continue
            for i, j in ((1, 'joint2'), (2, 'joint3'), (3, 'joint4')):
                lo, hi = k.LIMITS[j]
                m = min(m, q[i] - lo, hi - q[i])
    return m


def _try_pick(kk, pose, pd, q_start, tp):
    p = math.radians(pd)
    try:
        seq, info = pick_seq(kk, pose, p, q_start)
    except ValueError as e:
        return None, None, 'pitch %g: IK %s' % (pd, e)
    cups = dict(standing(kk, 'pick')); cups.update(placed_obstacles(kk, tp))
    h = path_hits(seq, pose, tp, cups, target=kk)
    if h:
        return None, None, 'pitch %g: %s' % (pd, h)
    info['pitch_deg'] = pd
    return seq, info, ''


def _try_place(kk, pose, tp, pd, q_start):
    p = math.radians(pd)
    try:
        seq, info = place_seq(kk, pose, tp, p, q_start)
    except ValueError as e:
        return None, None, 'pitch %g: IK %s' % (pd, e)
    cups = dict(standing(kk, 'place')); cups.update(placed_obstacles(kk, tp))
    h = path_hits(seq, pose, tp, cups)
    if h:
        return None, None, 'pitch %g: %s' % (pd, h)
    info['pitch_deg'] = pd
    return seq, info, ''


def carry_seq(kk, pose, tp, pitch, q_start):
    """At the pick spot: swing (arc through the front, carry height) from the carry pose to above where the target
    will be once the robot has driven PLACE_DX; returns (seq, info). The drive itself is checked by drive_hits()."""
    t = targets(tp)[kk]
    pp = place_pose(pose)
    bx, by = to_base(t[0], t[1], pp)
    tx, ty, dz = _tool(bx, by, 0.0, pitch, kk)
    gc = close_cmd(kk, pitch)
    seq = [('START', q_start, gc, kk)] + arc(q_start, tx, ty, carry_zw(kk) + dz, pitch, gc, kk, 'CA_')
    return seq, dict(tool=(tx, ty))


def drive_hits(q, kk, pose, tp, cups, n=8):
    """Arm + held cup fixed in the base frame while the robot drives pick spot -> place spot."""
    pp = place_pose(pose)
    g = close_cmd(kk, math.radians(60))
    for i in range(n + 1):
        f = i / n
        p = (pose[0] + (pp[0] - pose[0]) * f, pose[1] + (pp[1] - pose[1]) * f, pose[2])
        h = collisions(q, g, kk, p, tp, cups)
        if h:
            return 'drive %.0f%%: %s' % (f * 100, ','.join(h))
    return ''


def _try_carry(kk, pose, tp, pd, q_start):
    try:
        seq, info = carry_seq(kk, pose, tp, math.radians(pd), q_start)
    except ValueError as e:
        return None, None, 'pitch %g: IK %s' % (pd, e)
    cups = dict(standing(kk, 'place')); cups.update(placed_obstacles(kk, tp))
    h = path_hits(seq, pose, tp, cups) or drive_hits(seq[-1][1], kk, pose, tp, cups)
    if h:
        return None, None, 'pitch %g: %s' % (pd, h)
    return seq, info, ''


def plan_pick(kk, pose, q_start=None, tp=None):
    """One pitch per cup for the pick AND the place (the cup stays upright in the fingers): every candidate in
    cups.pitch_deg whose pick (from `pose`) and place (from the nominal park pose) pass; the first with joint margins
    >= MARGIN_MIN, else the one with the largest margin."""
    tp = tp or table_pose()
    why, best = [], None
    for pd in CU['pitch_deg']:
        seq, info, w = _try_pick(kk, pose, pd, q_start, tp)
        if not seq:
            why.append(w); continue
        q_from = seq[-1][1]
        sc = []
        if PLACE_DX:
            sc, _, w = _try_carry(kk, pose, tp, pd, q_from)
            if not sc:
                why.append('carry ' + w); continue
            q_from = sc[-1][1]
        s2, i2, w = _try_place(kk, place_pose(pose), tp, pd, q_from)
        if not s2:
            why.append('place ' + w); continue
        m = seq_margin([seq, sc, s2])
        info['margin'] = m
        if m >= MARGIN_MIN:
            return seq, info, ''
        if best is None or m > best[1]['margin']:
            best = (seq, info)
    if best:
        return best[0], best[1], ''
    return None, None, '; '.join(why)


def plan_place(kk, pose, tp, q_start, pitch_deg):
    seq, info, w = _try_place(kk, pose, tp, pitch_deg, q_start)
    return seq, info, w


def qs(q):
    return '[' + ', '.join('%.4f' % v for v in q) + ']'


def margins(seqs):
    names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
    out = {}
    for i, j in enumerate(names):
        vals = [q[i] for s in seqs for _, q, _, _ in s if q is not None] or [0.0]
        lo, hi = k.LIMITS[j]
        out[j] = (min(vals), max(vals), min(vals) - lo, hi - max(vals))
    return out


def scene_lines(tp):
    out = []
    ic, tg = initial_cups(), targets(tp)
    out.append('CUP_N=%d' % N_CUPS)
    out.append('TRAY_X=%.4f\nTRAY_Y=%.4f\nTRAY_YAW_DEG=%.2f' % (TRAY_C[0], TRAY_C[1], math.degrees(TRAY_YAW)))
    out.append('PYR_X=%.4f\nPYR_Y=%.4f\nPYR_YAW_DEG=%.2f' % (PYR_C[0], PYR_C[1], math.degrees(PYR_YAW)))
    out.append('CUP_SPOT_DX=%.4f\nCUP_SPOT_DY=%.4f' % cup_spot_offset())
    for kk in range(1, N_CUPS + 1):
        out.append('CUP%d_X=%.4f\nCUP%d_Y=%.4f\nCUP%d_Z=%.4f' % (kk, ic[kk][0], kk, ic[kk][1], kk, ic[kk][2]))
        out.append('TGT%d_X=%.4f\nTGT%d_Y=%.4f' % (kk, tg[kk][0], kk, tg[kk][1]))
        out.append('CLOSE%d=%.3f' % (kk, close_cmd(kk, math.radians(CU['pitch_deg'][0]))))
    out.append('PARK_X=%.4f\nPLACE_DX=%.4f' % (park_x(tp), PLACE_DX))
    out.append('GRIP_OPEN_CUP=%.2f\nGRIP_RELEASE_CUP=%.2f' % (CU['open_cmd'], CU['release_cmd']))
    out.append('TABLE_WHEEL_CLEAR=%.4f' % (abs(tp[1]) - _D['table_width'] / 2 - WHEEL_Y))
    half_y = abs(H['B3_tray_length'] / 2 * TRAY_U[1]) + abs(H['B3_tray_width'] / 2 * TRAY_V[1])
    out.append('TRAY_WHEEL_CLEAR=%.4f' % (abs(TRAY_C[1]) - half_y - WHEEL_Y))
    return out


def main(a):
    cmd = a[0] if a else 'check'
    if cmd == 'plan':
        tp = table_pose(*map(float, a[1:4])) if len(a) >= 4 else table_pose()
        print('\n'.join(scene_lines(tp)))
        return 0
    if cmd == 'pick':
        kk = int(a[1]); pose = (float(a[2]), float(a[3]), math.radians(float(a[4])))
        q0 = eval(a[5]) if len(a) > 5 and a[5] else None
        seq, info, why = plan_pick(kk, pose, q0)
        if not seq:
            print('OK=0\nREASON=%s' % shlex.quote('pick cup %d: %s' % (kk, why))); return 0
        g_c = contact_geom(kk, math.radians(info['pitch_deg']))[0]
        print('OK=1\nPITCH=%g\nGRIP_CLOSE_K=%.3f\nGRASP_MIN=%.3f\nGRASP_ZW=%.4f\nLIFT_ZW=%.4f\nCARRY_ZW=%.4f\nMARGIN=%.3f' % (
            info['pitch_deg'], info['close'], grasp_min(kk, math.radians(info['pitch_deg'])), info['grasp_zw'], info['lift_zw'],
            info['carry_zw'], info['margin']))
        names = [n for n, *_ in seq if n != 'START']
        for n, q, _, _ in seq:
            if n != 'START':
                print('%s="%s"' % (n, qs(q)))
        print('PK_SEQ=%s' % shlex.quote(' '.join(names)))
        return 0
    if cmd == 'carry':
        kk = int(a[1]); pose = (float(a[2]), float(a[3]), math.radians(float(a[4])))
        tp = table_pose(float(a[5]), float(a[6]), float(a[7]))
        seq, info, why = _try_carry(kk, pose, tp, float(a[9]), eval(a[8]))
        if not seq:
            print('OK=0\nREASON=%s' % shlex.quote('carry cup %d: %s' % (kk, why))); return 0
        names = [n for n, *_ in seq if n != 'START']
        print('OK=1\nPLACE_DX=%.4f' % PLACE_DX)
        for n, q, _, _ in seq:
            if n != 'START':
                print('%s="%s"' % (n, qs(q)))
        print('CA_SEQ=%s' % shlex.quote(' '.join(names)))
        return 0
    if cmd == 'place':
        kk = int(a[1]); pose = (float(a[2]), float(a[3]), math.radians(float(a[4])))
        tp = table_pose(float(a[5]), float(a[6]), float(a[7]))
        q0 = eval(a[8])
        seq, info, why = plan_place(kk, pose, tp, q0, float(a[9]))
        if not seq:
            print('OK=0\nREASON=%s' % shlex.quote('place cup %d: %s' % (kk, why))); return 0
        print('OK=1\nPITCH=%g\nPLACE_ZW=%.4f\nTGT_X=%.4f\nTGT_Y=%.4f' % (info['pitch_deg'], info['place_zw'], *info['target'][:2]))
        names = [n for n, *_ in seq if n != 'START']
        for n, q, _, _ in seq:
            if n != 'START':
                print('%s="%s"' % (n, qs(q)))
        print('PL_SEQ=%s' % shlex.quote(' '.join(names)))
        return 0
    if cmd == 'check':
        tp = table_pose()
        print('\n'.join(scene_lines(tp)))
        park = (park_x(tp), 0.0, 0.0)          # pick spot; the place spot is PLACE_DX further (driving with the cup)
        home = park
        allseq, q_last, ok = [], None, True
        for kk in range(1, N_CUPS + 1):
            seq, info, why = plan_pick(kk, home, q_last, tp)
            if not seq:
                print('cup %d (%s) pick: REFUSED %s' % (kk, NAMES[kk], why)); ok = False; break
            print('cup %d (%s) pick: pitch %g (margin %.3f rad), grasp z %.3f, lift z %.3f, carry z %.3f, close %.3f, grasp q %s' % (
                kk, NAMES[kk], info['pitch_deg'], info['margin'], info['grasp_zw'], info['lift_zw'], info['carry_zw'], info['close'],
                qs(dict((n, q) for n, q, _, _ in seq)['PK_GRASP'])))
            allseq.append(seq)
            q_from = seq[-1][1]
            if PLACE_DX:
                sc, _, why = _try_carry(kk, park, tp, info['pitch_deg'], q_from)
                if not sc:
                    print('cup %d carry: REFUSED %s' % (kk, why)); ok = False; break
                print('cup %d carry: swing %d points, then drive %.3f m holding the cup' % (kk, len(sc) - 1, PLACE_DX))
                allseq.append(sc); q_from = sc[-1][1]
            seq2, info2, why = plan_place(kk, place_pose(park), tp, q_from, info['pitch_deg'])
            if not seq2:
                print('cup %d place: REFUSED %s' % (kk, why)); ok = False; break
            print('cup %d place: pitch %g, target (%.3f, %.3f), place z %.3f, place q %s' % (
                kk, info2['pitch_deg'], info2['target'][0], info2['target'][1], info2['place_zw'],
                qs(dict((n, q) for n, q, _, _ in seq2)['PL_PLACE'])))
            allseq.append(seq2)
            q_last = seq2[-1][1]
        for j, (lo, hi, mlo, mhi) in margins(allseq).items():
            print('%s range %.4f..%.4f  margin to limits: low %.3f high %.3f rad' % (j, lo, hi, mlo, mhi))
        print('CHECK=%s' % ('OK' if ok else 'REFUSED'))
        return 0 if ok else 1
    print(__doc__)
    return 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
