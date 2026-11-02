"""Supervisor probe for the grasp tests: logs LIMO, chopstick and tool-point poses to a CSV.

Reads the scene. Optional (only when TRIAL_XY is set): at start it moves the chopstick holder
(DEF HOLDER) and the chopstick (DEF CHOP) to the given x,y (world frame) and resets their physics.
Output file: $GRASP_LOG (default /tmp/grasp_probe.csv).
Columns: t, limo x y z, chop x y z, chop_tilt_deg, tool x y z (world, NaN if the arm is not found), chop_yaw_deg,
(contact columns), limo_yaw_deg (heading of the LIMO in the world, for turn-in-place checks),
then (2026-10-31, two-seat scene; NaN when DEF CHOP2 / TABLE do not exist) chop2 x y z, chop2_tilt_deg, chop2_yaw_deg,
table x y yaw_deg (pose of DEF TABLE: the seat geometry is computed from it, later from the camera).
(chop_yaw_deg = heading of the stick's long axis in the world xy plane, meaningful when it lies down),
then contact counts at that sample (2026-10-30, simple arm colliders):
  arm_limo arm_table arm_holder arm_chop arm_self arm_floor arm_unknown = contact points of arm links LINK1..LINK5
  with the LIMO body / table / holder / chopstick / another arm link / floor / not identified (LIMO body or arm);
  fing_table fing_holder fing_chop fing_floor fing_unknown = the same for the fingertip pads (FINGER1, FINGER2).
2026-11-02 (round cup, generated world): last column nb_disp_max = largest displacement (m) of the other sticks in the
cup (DEF NB1.., NaN when there are none) from their positions 1 s after the start (after settling); their contact
points count as "holder" (an arm link touching them is a collision, fingers touching them show in fing_holder).
2026-11-02 (paper-cup demo): after nb_disp_max, per cup DEF CUP1..: cupK_x, cupK_y, cupK_z (rim plane centre), cupK_tilt_deg;
cup contact points count as "holder" like the tray (DEF HOLDER).
LIMO contact points are attributed to an arm link geometrically (point on the link's simple collider); the other
body is found by the same point (within 3 mm) in the table / holder / chopstick lists or another LIMO part.
"""
import math
import os

from controller import Supervisor

TOOL = (0.09193, -0.0016, 0.0)   # end_effector_link in the link5 frame (OMX-F URDF)

sup = Supervisor()
dt = int(sup.getBasicTimeStep())
limo = sup.getFromDef('LIMO')
chop = sup.getFromDef('CHOP')
holder = sup.getFromDef('HOLDER')
chop2 = sup.getFromDef('CHOP2')
holder2 = sup.getFromDef('HOLDER2')
NB = []
while sup.getFromDef('NB%d' % (len(NB) + 1)):
    NB.append(sup.getFromDef('NB%d' % (len(NB) + 1)))
nb_ref = None
CUPS = []
while sup.getFromDef('CUP%d' % (len(CUPS) + 1)):
    CUPS.append(sup.getFromDef('CUP%d' % (len(CUPS) + 1)))
link5 = None
try:
    arm = limo.getField('armSlot').getMFNode(0)
    link5 = arm.getFromProtoDef('LINK5')
except Exception:
    link5 = None

trial = os.environ.get('TRIAL_XY')
if trial and chop and holder:
    tx, ty = map(float, trial.split(','))
    hz = holder.getField('translation').getSFVec3f()[2]
    cz = chop.getField('translation').getSFVec3f()[2]
    holder.getField('translation').setSFVec3f([tx, ty, hz])
    chop.getField('translation').setSFVec3f([tx, ty, cz])
    chop.getField('rotation').setSFRotation([0, 0, 1, 0])
    holder.resetPhysics()
    chop.resetPhysics()

def _get(defn):
    try:
        return arm.getFromProtoDef(defn)
    except Exception:
        return None


ARM, FING = [], []
try:
    ARM = [(i, _get('LINK%d' % i)) for i in range(1, 6)]
    ARM = [(i, n) for i, n in ARM if n]
    FING = [n for n in (_get('FINGER1'), _get('FINGER2')) if n]
except NameError:
    pass
table = sup.getFromDef('TABLE')
PERIOD = dt * 5
for n in [x for x in (table, holder, chop, holder2, chop2) if x] + NB + CUPS:
    n.enableContactPointsTracking(PERIOD)
if limo:
    limo.enableContactPointsTracking(PERIOD, True)
# Internal PROTO nodes (arm links) cannot be tracked one by one (their id is -1), so contact points of the
# whole LIMO robot are attributed to an arm link GEOMETRICALLY: a point belongs to a link if it lies on that
# link's simple collider (same shapes as protos/OmxFArm.proto), within TOL.
# (kind, centre in the link frame, half extents / (radius, half-length, axis))
import math as _m
COLL = {
    1: ('box', (0.0, 0.0, 0.035), (0.0175, 0.025, 0.035)),
    2: ('cap', (0.02075, 0.0, 0.05658), (0.014, 0.045, (_m.sin(0.3515), 0.0, _m.cos(0.3515)))),
    3: ('cap', (0.081, 0.0, 0.0), (0.013, 0.06, (1.0, 0.0, 0.0))),
    4: ('box', (0.0145, 0.0, 0.0), (0.015, 0.0175, 0.015)),
    5: ('box', (0.017, 0.0, 0.0), (0.017, 0.017, 0.013)),
}
PADS = [((0.059, -0.006, 0.0), (0.006, 0.003, 0.009)), ((0.059, 0.006, 0.0), (0.006, 0.003, 0.009))]
TOL = 0.004


def _local(node, p):
    o, m = node.getPosition(), node.getOrientation()   # m row-major, columns = local axes in world
    d = [p[i] - o[i] for i in range(3)]
    return [sum(m[3 * r + c] * d[r] for r in range(3)) for c in range(3)]


def _on_box(q, c, h):
    return all(abs(q[i] - c[i]) <= h[i] + TOL for i in range(3))


def _on_cap(q, c, r, hl, ax):
    d = [q[i] - c[i] for i in range(3)]
    t = max(-hl, min(hl, sum(d[i] * ax[i] for i in range(3))))
    e = [d[i] - t * ax[i] for i in range(3)]
    return _m.sqrt(sum(v * v for v in e)) <= r + TOL


def _owner(p):
    for i, n in ARM:
        kind, c, g = COLL[i]
        q = _local(n, p)
        if (kind == 'box' and _on_box(q, c, g)) or (kind == 'cap' and _on_cap(q, c, *g)):
            return 'L%d' % i
    for j, n in enumerate(FING):
        c, h = PADS[j]
        if _on_box(_local(n, p), c, h):
            return 'F'
    return None


def _pts(node, desc=False):
    try:
        return node.getContactPoints(desc) if node else []
    except Exception:
        return []


def _near(p, pts, tol=0.003):
    return any(abs(p[0] - q[0]) < tol and abs(p[1] - q[1]) < tol and abs(p[2] - q[2]) < tol for q in pts)


def contacts():
    """Returns arm-link and fingertip contact counts by the other body (see module docstring)."""
    tp = [c.getPoint() for c in _pts(table)]
    hp = [c.getPoint() for c in _pts(holder)] + [c.getPoint() for c in _pts(holder2)]
    hp += [c.getPoint() for n in NB + CUPS for c in _pts(n)]
    cp_ = [c.getPoint() for c in _pts(chop)] + [c.getPoint() for c in _pts(chop2)]
    allp = [(c.getPoint(), c.getNodeId()) for c in _pts(limo, True)]
    own = [(p, nid, _owner(p)) for p, nid in allp]
    arm = dict(limo=0, table=0, holder=0, chop=0, self=0, floor=0, unknown=0)
    fin = dict(table=0, holder=0, chop=0, floor=0, unknown=0)
    for p, nid, ow in own:
        if ow is None:
            continue
        mates = [o2 for p2, n2, o2 in own if n2 != nid and _near(p, [p2], 0.006)]
        if _near(p, tp): k = 'table'
        elif _near(p, hp): k = 'holder'
        elif _near(p, cp_): k = 'chop'
        elif p[2] < 0.005: k = 'floor'
        elif any(o2 and o2.startswith('L') for o2 in mates): k = 'self'
        elif mates: k = 'limo'
        else: k = 'unknown'      # not on table/holder/stick/floor: LIMO body or arm itself (self-collision)
        if k == 'unknown' and os.environ.get('PROBE_DEBUG') and int(sup.getTime() * 20) % 20 == 0:
            print('DEBUG unknown owner=%s nid=%d p=(%.3f,%.3f,%.3f) mates=%s' % (ow, nid, p[0], p[1], p[2], mates), flush=True)
        if ow == 'F':
            fin[k if k in fin else 'unknown'] += 1
        else:
            arm[k] += 1
    return arm, fin


path = os.environ.get('GRASP_LOG', '/tmp/grasp_probe.csv')
f = open(path, 'w')
f.write('t,limo_x,limo_y,limo_z,chop_x,chop_y,chop_z,chop_tilt_deg,tool_x,tool_y,tool_z,chop_yaw_deg,'
        'arm_limo,arm_table,arm_holder,arm_chop,arm_self,arm_floor,arm_unknown,'
        'fing_table,fing_holder,fing_chop,fing_floor,fing_unknown,limo_yaw_deg,'
        'chop2_x,chop2_y,chop2_z,chop2_tilt_deg,chop2_yaw_deg,table_x,table_y,table_yaw_deg,nb_disp_max'
        + ''.join(',cup%d_x,cup%d_y,cup%d_z,cup%d_tilt_deg' % ((i + 1,) * 4) for i in range(len(CUPS))) + '\n')
k = 0
while sup.step(dt) != -1:
    k += 1
    if k % 5:          # every 5 steps (50 ms at 10 ms)
        continue
    nan3 = [float('nan')] * 3
    lp = limo.getPosition() if limo else nan3
    cp = chop.getPosition() if chop else nan3
    tilt = yaw = float('nan')
    if chop:
        m = chop.getOrientation()          # 3x3 row-major; local z axis = column 2
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, m[8]))))
        yaw = math.degrees(math.atan2(m[5], m[2]))   # long axis heading (sign is arbitrary: a stick has two ends)
    tp = nan3
    if link5:
        p, m = link5.getPosition(), link5.getOrientation()
        tp = [p[i] + m[3 * i] * TOOL[0] + m[3 * i + 1] * TOOL[1] + m[3 * i + 2] * TOOL[2] for i in range(3)]
    limo_yaw = float('nan')
    if limo:
        lm = limo.getOrientation()
        limo_yaw = math.degrees(math.atan2(lm[3], lm[0]))   # heading of the LIMO body x axis in the world
    ac, fc = contacts()
    cupcols = ''
    for n in CUPS:
        p_, m_ = n.getPosition(), n.getOrientation()
        cupcols += ',%.4f,%.4f,%.4f,%.1f' % (p_[0], p_[1], p_[2], math.degrees(math.acos(max(-1.0, min(1.0, m_[8])))))
    nbd = float('nan')
    if NB:
        pos = [n.getPosition() for n in NB]
        if nb_ref is None and sup.getTime() >= 1.0:
            nb_ref = pos
        if nb_ref is not None:
            nbd = max(math.dist(a, b) for a, b in zip(pos, nb_ref))
    c2p, tilt2, yaw2 = nan3, float('nan'), float('nan')
    if chop2:
        c2p = chop2.getPosition(); m2 = chop2.getOrientation()
        tilt2 = math.degrees(math.acos(max(-1.0, min(1.0, m2[8])))); yaw2 = math.degrees(math.atan2(m2[5], m2[2]))
    tbp, tyaw = (float('nan'),) * 2, float('nan')
    if table:
        tp_, tm = table.getPosition(), table.getOrientation()
        tbp, tyaw = (tp_[0], tp_[1]), math.degrees(math.atan2(tm[3], tm[0]))
    f.write('%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.1f,%.4f,%.4f,%.4f,%.1f,' % (sup.getTime(), *lp, *cp, tilt, *tp, yaw)
            + ','.join(str(ac[k]) for k in ('limo', 'table', 'holder', 'chop', 'self', 'floor', 'unknown')) + ','
            + ','.join(str(fc[k]) for k in ('table', 'holder', 'chop', 'floor', 'unknown'))
            + ',%.2f,' % limo_yaw + ','.join('%.4f' % v for v in c2p) + ',%.1f,%.1f,' % (tilt2, yaw2)
            + '%.4f,%.4f,%.2f,' % (*tbp, tyaw) + '%.4f' % nbd + cupcols + '\n')
    f.flush()
