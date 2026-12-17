#!/usr/bin/env python3
"""같은 자세 렌더 (Webots 컨트롤러, LIMO 에 extern 으로 붙음, 렌더 월드 = make_render_world.py).
  webots-controller --port=P --robot-name=LIMO pose_render.py JOBS.json
JOBS.json = [{"q": [j1..j5, grip], "limo": [x, y, yaw], "out": "a.png",
              "set": {"CUP1": [x, y, z]} (선택: DEF 이름 물건 옮기기)}, ...]
팔은 모터로 그 자세까지 움직이고(오차 < 1 mrad 또는 3 s), 그 순간 손목 카메라 화면을 저장한다. LIMO 몸통은 매 스텝 제자리로 붙잡는다."""
import json
import math
import sys

from controller import Supervisor

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
jobs = json.load(open(sys.argv[1]))
r = Supervisor()
dt = int(r.getBasicTimeStep())
mot = {j: r.getDevice(j) for j in JOINTS}
g2 = r.getDevice('gripper_joint_2')
sen = {j: r.getDevice(j + '_sensor') for j in JOINTS}
for s in sen.values():
    s.enable(dt)
cam = r.getDevice('wrist_camera')
cam.enable(dt)
me = r.getSelf()
tr, rot = me.getField('translation'), me.getField('rotation')
z0 = tr.getSFVec3f()[2]
for m in list(mot.values()) + [g2]:
    m.setVelocity(m.getMaxVelocity())
for k, job in enumerate(jobs):
    x, y, yaw = job.get('limo', tr.getSFVec3f()[:2] + [0.0])
    for name, p in job.get('set', {}).items():
        n = r.getFromDef(name)
        n.getField('translation').setSFVec3f(list(p))
    q = [min(max(v, mot[j].getMinPosition() + 1e-4), mot[j].getMaxPosition() - 1e-4) if mot[j].getMaxPosition() > mot[j].getMinPosition() else v
         for j, v in zip(JOINTS, job['q'])]   # 시뮬 관절 한계 밖 값(시범 접은 자세 joint2 -1.694 < -1.684)은 한계로
    for j, v in zip(JOINTS, q):
        mot[j].setPosition(v)
    g2.setPosition(-q[5])
    tr.setSFVec3f([x, y, z0])
    rot.setSFRotation([0, 0, 1, yaw])
    me.resetPhysics()
    for i in range(300):
        tr.setSFVec3f([x, y, z0])
        r.step(dt)
        if i > 3 and max(abs(sen[j].getValue() - v) for j, v in zip(JOINTS, q)) < 1e-3:
            break
    for _ in range(2):
        tr.setSFVec3f([x, y, z0])
        r.step(dt)
    cam.saveImage(job['out'], 95)
    if k % 50 == 0:
        print('render %d/%d %s err %.4f' % (k, len(jobs), job['out'], max(abs(sen[j].getValue() - v) for j, v in zip(JOINTS, q))), flush=True)
print('DONE %d' % len(jobs), flush=True)
r.simulationSetMode(r.SIMULATION_MODE_PAUSE)
