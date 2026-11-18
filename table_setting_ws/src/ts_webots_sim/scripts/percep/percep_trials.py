#!/usr/bin/env python3
"""인식 + 계산 집기 강건성 시험 (Webots 컨트롤러, LIMO 에 extern). 물건을 확정 배치 자리에서 일부러 옮기고 집는다.
  webots-controller --port=P --robot-name=LIMO percep_trials.py TRIALS.json OUT.jsonl
TRIALS.json = [{"name", "item": "cup"|"plate", "k": 0|1, "dx", "dy" (월드 m, 옮긴 거리), "method": "fixed"|"percep",
                "cam": "sim"|"real", "seed"}]
월드 = SCEN_REAL=1 SCEN_LOOK=real SCEN_PLATE_VERTICAL=1 gen_scenario_world.py --out X + real_look/make_render_world.py X Y --physics
  (마찰 집기·오목한 접시·실물 겉모습, LIMO 가 supervisor). run_trials.sh 가 만든다.
감독(supervisor)이 아는 정답: 물건 실제 위치 -> 위치 추정 오차, 든 높이 -> 성공(3 cm 넘게 들림). 팔 이동은 관절 직선 보간,
관절 속도 1.2 rad/s 한계 (scenario_runner SCEN_REAL 과 같음). 시간 = 접은 자세에서 출발 ~ 들어 올림 끝 (시뮬 초)."""
import json
import math
import os
import sys

import numpy as np
from controller import Supervisor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'real_look'))
import percep_core as C  # noqa: E402
import postproc  # noqa: E402
import scenario_layout as L  # noqa: E402

trials, outf = json.load(open(sys.argv[1])), sys.argv[2]
if os.environ.get('PERCEP_STATION_B_DX'):     # 배치 제안 확인용: 오른쪽(컵·수저) 서는 자리를 x 로 옮김 (확정 배치 파일은 그대로)
    _s = L.STATIONS['holder_b']
    L.STATIONS['holder_b'] = (_s[0] + float(os.environ['PERCEP_STATION_B_DX']), _s[1], _s[2])
SNAP = os.environ.get('PERCEP_SNAP')          # 폴더: 잰 화면 저장
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
VMAX = 1.2
r = Supervisor()
dt = int(r.getBasicTimeStep())
mot = {j: r.getDevice(j) for j in JOINTS + ['gripper_joint_1', 'gripper_joint_2']}
sen = {j: r.getDevice(j + '_sensor') for j in JOINTS + ['gripper_joint_1']}
for s in sen.values():
    s.enable(dt)
cam = r.getDevice('wrist_camera')
me = r.getSelf()
LINK5 = me.getField('armSlot').getMFNode(0).getFromProtoDef('LINK5')
cfg = postproc.cfg()
DEFS = {('cup', 0): 'CUP1', ('cup', 1): 'CUP2', ('plate', 0): 'PLATE1', ('plate', 1): 'PLATE2',
        ('chopsticks', 0): 'CHOP1', ('chopsticks', 1): 'CHOP2', ('spoon', 0): 'SPOON1', ('spoon', 1): 'SPOON2'}
HOLDERS = {'chopsticks': 'CHOPHOLDER', 'spoon': 'SPOONHOLDER'}     # run_trials.sh 가 월드의 수저통 Solid 에 DEF 를 붙임
INIT = {d: r.getFromDef(d).getField('translation').getSFVec3f() for d in list(DEFS.values()) + list(HOLDERS.values())}
INIT_ROT = {d: r.getFromDef(d).getField('rotation').getSFRotation() for d in DEFS.values()}
RAD = {'cup': C.CUP[0], 'plate': C.PLATE_RO}
# 배치 제안 확인용 (확정 배치 파일은 그대로): PERCEP_SPOT_SHIFT="cup0:0.04,spoon:-0.02" = 컵1 자리 x +4 cm, 숟가락통(과 숟가락 2개) x -2 cm.
# 배치 값(대략 위치)과 월드 물건을 같이 옮긴다.
for tok in filter(None, os.environ.get('PERCEP_SPOT_SHIFT', '').split(',')):
    nm, v, *vy = tok.split(':')
    v = float(v)
    vy = float(vy[0]) if vy else 0.0
    if nm in ('spoon', 'chopsticks'):
        for kk in (0, 1):
            o = L.ITEMS[nm][kk]
            o['xy'] = (o['xy'][0] + v, o['xy'][1])
            o['holder_xy'] = (o['holder_xy'][0] + v, o['holder_xy'][1])
            INIT[DEFS[(nm, kk)]][0] += v
        INIT[HOLDERS[nm]][0] += v
    else:
        it, kk = nm[:-1], int(nm[-1])
        o = L.ITEMS[it][kk]
        o['xy'] = (o['xy'][0] + v, o['xy'][1] + vy)
        INIT[DEFS[(it, kk)]][0] += v
        INIT[DEFS[(it, kk)]][1] += vy


def axis_angle(R):
    a = math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2)))
    ax = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    n = np.linalg.norm(ax)
    return [float(v) for v in (ax / n if n > 1e-9 else [0, 0, 1.0])] + [a]


def rot_mat(rot):
    x, y, z, a = rot
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def stick_grip_point(d):
    """수저 축 위 grip_z 높이 점 (정답). 원점 = 아래 끝, 로컬 +z = 길이 방향."""
    n = r.getFromDef(d)
    p, R = np.array(n.getPosition()), np.array(n.getOrientation()).reshape(3, 3)
    a = R[:, 2]
    t = (L.I['grip_z'] - p[2]) / a[2]
    return p + t * a
cur = [0.0] * 5


def step(n=1):
    for _ in range(n):
        if r.step(dt) == -1:
            sys.exit(0)


def arm(T, qs):
    global cur
    prev = [sen[j].getValue() for j in JOINTS]
    need = 0.0
    p = prev
    for q in qs:
        need += max(abs(a - b) for a, b in zip(q, p)) / VMAX
        p = q
    T = max(T, need)
    seg = T / len(qs)
    a = prev
    for q in qs:
        n = max(1, int(round(seg * 1000 / dt)))
        for i in range(1, n + 1):
            for j, a0, b0 in zip(JOINTS, a, q):
                mot[j].setPosition(a0 + (b0 - a0) * i / n)
            step()
        a = q
    cur = list(qs[-1])
    step(15)


def grip(g, T):
    mot['gripper_joint_1'].setPosition(g)
    mot['gripper_joint_2'].setPosition(-g)
    step(int(max(T, 0.3) * 1000 / dt))


def image():
    cam.enable(dt)
    step(3)
    a = np.frombuffer(cam.getImage(), np.uint8).reshape(cam.getHeight(), cam.getWidth(), 4)[..., :3].copy()
    cam.disable()
    return postproc.realize(a, cfg, RNG, jpeg=True), [sen[j].getValue() for j in JOINTS]


def pos(d):
    return r.getFromDef(d).getField('translation').getSFVec3f()


def place_sticks(tr, rng):
    """수저통(대상 종류)을 dx, dy 옮기고, 그 안 수저 2개를 lean 도 기울여(방향 무작위) 세운 뒤 물리로 기대게. 다른 통은 제자리,
    옮긴 통이 다른 통과 겹치면 다른 통과 그 수저를 치움."""
    removed = []
    hx = {it: list(INIT[h]) for it, h in HOLDERS.items()}
    hx[tr['item']][0] += tr['dx']
    hx[tr['item']][1] += tr['dy']
    other = [it for it in HOLDERS if it != tr['item']][0]
    if math.dist(hx[other][:2], hx[tr['item']][:2]) < 0.075:
        hx[other] = [6.0, 6.0, hx[other][2]]
        removed.append(HOLDERS[other])
    for it, h in HOLDERS.items():
        o = r.getFromDef(h)
        o.getField('translation').setSFVec3f(hx[it])
        o.resetPhysics()
        for k in (0, 1):
            d = DEFS[(it, k)]
            p = list(INIT[d])
            p[0] += hx[it][0] - INIT[h][0]
            p[1] += hx[it][1] - INIT[h][1]
            lean = math.radians(tr.get('lean', 0) if (it, k) == (tr['item'], tr['k']) else 0)
            az = rng.uniform(0, 2 * math.pi)
            ax = np.array([-math.sin(az), math.cos(az), 0.0])       # 기울어지는 방향 az
            Rt = rot_mat(list(ax) + [lean]) @ rot_mat(INIT_ROT[d])
            p[2] += 0.002
            r.getFromDef(d).getField('translation').setSFVec3f(p)
            r.getFromDef(d).getField('rotation').setSFRotation(axis_angle(Rt))
            r.getFromDef(d).resetPhysics()
    return removed


def place(tr):
    """물건 처음 자리 + 대상만 옮김. 같은 종류 이웃과 겹치면 이웃을 치움 (기록)."""
    tgt = DEFS[(tr['item'], tr['k'])]
    rng = np.random.RandomState(tr.get('seed', 0))
    if tr['item'] in C.STICKS:
        return place_sticks(tr, rng)
    jit = rng.uniform(-0.002, 0.002, 2) if tr.get('jitter', True) else np.zeros(2)
    P = {d: list(p) for d, p in INIT.items() if d in DEFS.values() and not d.startswith(('CHOP', 'SPOON'))}
    P[tgt][0] += tr['dx'] + jit[0]
    P[tgt][1] += tr['dy'] + jit[1]
    removed = []
    for (it, k), d in DEFS.items():
        if d != tgt and it == tr['item'] and math.dist(P[d][:2], P[tgt][:2]) < 2 * RAD[it] + 0.006:
            P[d] = [5.0 + k, 5.0, 0.05]
            removed.append(d)
    for d, p in P.items():
        o = r.getFromDef(d)
        o.getField('translation').setSFVec3f(p)
        o.getField('rotation').setSFRotation([0, 0, 1, float(rng.uniform(0, 6.283))])
        o.resetPhysics()
    return removed


def run_gen(gen, logs):
    reply = None
    while True:
        try:
            c = gen.send(reply)
        except StopIteration as e:
            return e.value
        reply = None
        if c[0] == 'arm':
            arm(c[1], c[2])
        elif c[0] == 'grip':
            grip(c[1], c[2])
        elif c[0] == 'image':
            reply = image()
            if SNAP:
                import cv2
                os.makedirs(SNAP, exist_ok=True)
                cv2.imwrite('%s/%s_%02d.jpg' % (SNAP, NAME[0], len([x for x in logs if 'IMG' in x])), reply[0])
                logs.append('IMG')
        elif c[0] == 'gripper':
            step(30)
            reply = sen['gripper_joint_1'].getValue()
            p, R = LINK5.getPosition(), np.array(LINK5.getOrientation()).reshape(3, 3)
            tool = np.array(p) + R @ np.array([0.09193, -0.0016, 0.0])
            o = list(stick_grip_point(DEFS[CUR[0]])) if CUR[0][0] in C.STICKS else pos(DEFS[CUR[0]])
            logs.append('  [정답] 닫을 때 손끝 - 물건 축: 가로 %.1f cm, 높이(바닥 위) %.1f cm, 명령 대비 관절 오차 최대 %.3f rad' % (
                math.dist(tool[:2], o[:2]) * 100, (tool[2] - o[2]) * 100,
                max(abs(sen[j].getValue() - v) for j, v in zip(JOINTS, cur))))
            print(logs[-1], flush=True)
            if os.environ.get('PERCEP_PADS'):        # 디버그: 손가락 패드 가운데 (물건 기준 좌표)
                arm_n = me.getField('armSlot').getMFNode(0)
                on = r.getFromDef(DEFS[CUR[0]])
                Ro, po = np.array(on.getOrientation()).reshape(3, 3), np.array(on.getPosition())
                for fd, py in (('FINGER1', -0.006), ('FINGER2', 0.006)):
                    fn = arm_n.getFromProtoDef(fd)
                    pc = np.array(fn.getPosition()) + np.array(fn.getOrientation()).reshape(3, 3) @ np.array([0.059, py, 0])
                    rel = Ro.T @ (pc - po)
                    print('  [패드] %s 물건 기준 r %.1f cm z %.1f cm' % (fd, np.hypot(rel[0], rel[1]) * 100, rel[2] * 100), flush=True)
                    R5, p5 = np.array(LINK5.getOrientation()).reshape(3, 3), np.array(LINK5.getPosition())
                    print('  [패드] %s link5 기준 %s mm' % (fd, np.round((R5.T @ (pc - p5)) * 1000, 1)), flush=True)
            if os.environ.get('PERCEP_VIEWSNAP'):      # 디버그: 손끝 옆에서 본 화면 (정답 위치 정보)
                os.makedirs(os.environ['PERCEP_VIEWSNAP'], exist_ok=True)
                for nm, off in (('a', (-0.12, 0.12, 0.05)), ('b', (0.0, -0.15, 0.02))):
                    set_view(tool + np.array(off), tool)
                    step(2)
                    r.exportImage('%s/%s_%d_%s.jpg' % (os.environ['PERCEP_VIEWSNAP'], NAME[0], len(logs), nm), 90)
        elif c[0] == 'phase':
            pass
        elif c[0] == 'log':
            logs.append(c[1])
            print(c[1], flush=True)


def set_view(eye, tgt):
    """보기 화면 (PERCEP_SHOW 때): eye 에서 tgt 를 봄 (Webots Viewpoint: x 앞, z 위)."""
    f = np.array(tgt, float) - eye
    f /= np.linalg.norm(f)
    left = np.cross([0, 0, 1.0], f)
    left /= np.linalg.norm(left)
    R = np.c_[f, left, np.cross(f, left)]
    a = math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2)))
    ax = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    ax = ax / np.linalg.norm(ax) if np.linalg.norm(ax) > 1e-9 else np.array([0, 0, 1.0])
    v = r.getFromDef('VIEW')
    v.getField('position').setSFVec3f([float(x) for x in eye])
    v.getField('orientation').setSFRotation([float(ax[0]), float(ax[1]), float(ax[2]), a])


NAME = ['']
CUR = [None]
for tr in trials:
    NAME[0] = tr['name']
    RNG = np.random.RandomState(tr.get('seed', 0) + 1000)
    item, k = tr['item'], tr['k']
    CUR[0] = (item, k)
    pose = L.STATIONS[L.ITEM_STATION[item]]
    me.getField('translation').setSFVec3f([pose[0], pose[1], me.getField('translation').getSFVec3f()[2]])
    me.getField('rotation').setSFRotation([0, 0, 1, math.radians(pose[2])])
    me.resetPhysics()
    grip(L.GRIP[item][0], 0.3)
    for j, v in zip(JOINTS, C.FOLD):
        mot[j].setPosition(v)
    step(80)
    removed = place(tr)
    step(60)                                   # 물건이 가라앉게
    d = DEFS[(item, k)]
    truth = pos(d)
    if item in C.STICKS:
        truth = list(stick_grip_point(d))
        tilt = {kk: round(math.degrees(math.acos(min(1.0, np.array(r.getFromDef(DEFS[(item, kk)]).getOrientation()).reshape(3, 3)[2, 2]))), 1)
                for kk in (0, 1)}
        z_st = {kk: pos(DEFS[(item, kk)])[2] for kk in (0, 1)}
        grips0 = [stick_grip_point(DEFS[(item, kk)]) for kk in (0, 1)]
    elif abs(truth[2] - INIT[d][2]) > 0.01:      # 판에서 떨어짐 (옮긴 자리가 판 밖)
        res = dict(tr, ok=False, reason='물건이 판 밖으로 떨어짐 (시험 불가)', skip=True)
        print('RESULT', json.dumps(res, ensure_ascii=False), flush=True)
        open(outf, 'a').write(json.dumps(res, ensure_ascii=False) + '\n')
        continue
    if os.environ.get('PERCEP_SHOW') == '1':
        set_view(np.array([pose[0] - 0.75, pose[1] - 0.55, 0.75]), [truth[0] + 0.05, truth[1] - 0.05, 0.2])
        r.setLabel(0, '%s %d: moved %+.0f/%+.0f cm from its spot -> perception + IK grasp (%s camera values)' % (
            item, k + 1, tr['dx'] * 100, tr['dy'] * 100, tr['method'] == 'percep' and tr['cam'] or 'fixed joints'),
            0.01, 0.01, 0.07, 0x202020, 0.0, 'Arial')
        step(100)
    t0 = r.getTime()
    logs = []
    print('== %s' % tr['name'], flush=True)
    if tr['method'] == 'percep':
        out = run_gen(C.pick(item, k, pose, C.CAMS[tr['cam']]), logs)
    else:
        out = run_gen(C.pick_fixed(item, k, pose), logs)
    t_pick = r.getTime() - t0
    step(50)
    if item in C.STICKS:      # 수저는 통 안 2개 중 어느 것을 들어도 됨 (같은 물건)
        lifts = {kk: pos(DEFS[(item, kk)])[2] - z_st[kk] for kk in (0, 1)}
        lift = max(lifts.values())
    else:
        lift = pos(d)[2] - truth[2]
    ok_true = lift > 0.03
    res = dict(tr, ok=bool(out['ok'] and ok_true), held_judge=bool(out['ok']), lift_m=round(lift, 3), reason=out['reason'],
               t=round(t_pick, 2), tries=out['tries'], looks=out.get('looks', 0), removed=removed,
               truth=[round(truth[0], 4), round(truth[1], 4)])
    if item in C.STICKS:
        res['tilt_deg'] = tilt
        res['which'] = max(lifts, key=lifts.get) if ok_true else None
    if out.get('est_list'):
        errs = [math.dist(e, truth[:2]) for e in out['est_list']]
        if item in C.STICKS:      # 통 안 2개 중 가까운 것 기준 (어느 것을 잡아도 됨). 첫 시도 잰 위치 - 그때 정답 쥘 점
            errs = [min(math.dist(e, g[:2]) for g in grips0) for e in out['est_list']]
        res['err_cm'] = [round(e * 100, 2) for e in errs]
        res['est'] = [[round(v, 4) for v in e] for e in out['est_list']]
    if out['ok'] and not ok_true:
        res['reason'] = '그리퍼는 잡음 판정, 실제로는 안 들림'
    res['chop_tilt_after'] = [round(math.degrees(math.acos(min(1.0, np.array(r.getFromDef(DEFS[('chopsticks', kk)]).getOrientation()).reshape(3, 3)[2, 2]))), 1) for kk in (0, 1)]
    print('RESULT', json.dumps(res, ensure_ascii=False), flush=True)
    if os.environ.get('PERCEP_SHOW') == '1':
        r.setLabel(1, 'result: %s, lifted %.1f cm, estimate error %s cm, %.1f s' % (
            'SUCCESS' if res['ok'] else 'FAIL', lift * 100, res.get('err_cm', ['-'])[0], t_pick), 0.01, 0.06, 0.07, 0x202020, 0.0, 'Arial')
        step(300)
    with open(outf, 'a') as f:
        f.write(json.dumps(res, ensure_ascii=False) + '\n')
    if os.environ.get('PERCEP_SHOW') == '1' and tr is trials[-1]:
        break                                   # 보기용: 마지막 물건은 든 채로 둔다
    grip(L.GRIP[item][0], 0.3)
    arm(1.5, [C.FOLD])
print('DONE', flush=True)
if os.environ.get('PERCEP_KEEP') != '1':
    r.simulationSetMode(r.SIMULATION_MODE_PAUSE)
