"""Replay Webots logs (run.csv joints + probe.csv cup pose, both in the LIMO base frame) with the MuJoCo model, offscreen.
usage: replay_webots.py OUT.mp4 [LABEL=]TRIAL_DIR [...]   (side by side; run from the ts_rl folder)
The pyramid's bottom cups, the holder and the table are drawn where they should be (not logged); the LIMO drive
(0.5 m, OVERLAP=1) is approximated as a smooth ramp during the swing."""
import csv, math, os, re, subprocess, sys
os.environ.setdefault('MUJOCO_GL', 'egl')
sys.path.insert(0, '.')
import mujoco, numpy as np
from PIL import Image, ImageDraw, ImageFont
from ts_rl import model as M
K = M.omx_ik
out, dirs = sys.argv[1], sys.argv[2:]
W, H = 640, 480
FONT = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc', 20)
FONT_S = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc', 16)
m = M.load(cup=True)
m.geom_rgba[m.geom('stand').id][3] = 0
m.vis.global_.offwidth, m.vis.global_.offheight = W, H
d = mujoco.MjData(m)
ren = mujoco.Renderer(m, H, W)
JA = {n: m.joint(n).qposadr[0] for n in ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1', 'gripper_joint_2', 'cup', 'cupA', 'cupB')}

def quat_up(u):
    u = np.asarray(u, float); u /= np.linalg.norm(u)
    z = np.array([0, 0, 1.0]); ax = np.cross(z, u); s = np.linalg.norm(ax); c = float(z @ u)
    if s < 1e-9: return np.array([1.0, 0, 0, 0])
    ang = math.atan2(s, c); ax /= s
    return np.r_[math.cos(ang / 2), math.sin(ang / 2) * ax]

def load(D):
    r = list(csv.DictReader(open(D + '/run.csv'))); p = list(csv.DictReader(open(D + '/probe.csv')))
    log = open(D + '/runner.log').read()
    kh = int(re.search(r'HANDOFF at step (\d+)', log).group(1))
    spot = np.array([float(v) for v in re.search(r'spot \[([^\]]+)\]', log).group(1).split()])
    res = re.search(r'PLACE (PASS|FAIL)[^\n]*', log).group(0)
    rt = np.array([float(x['t']) for x in r]); rq = np.array([[float(x[k]) for k in ('q1', 'q2', 'q3', 'q4', 'q5', 'grip')] for x in r])
    rk = np.array([int(x['k']) for x in r])
    pt = np.array([float(x['t']) for x in p]); pc = np.array([[float(x[k]) for k in ('cx', 'cy', 'cz', 'ux', 'uy', 'uz', 'tilt_deg')] for x in p])
    t0 = rt[0]; th = rt[rk == kh][0]
    t_sw = th + 0.75 + 0.1                         # swing (and drive) starts after the first lift
    t_end = rt[-1] + 1.0
    return dict(rt=rt, rq=rq, rk=rk, pt=pt, pc=pc, t0=t0, th=th, t_sw=t_sw, t_end=t_end, spot=spot, kh=kh, res=res,
                c0=pc[np.searchsorted(pt, t0)][:3], name=os.path.basename(os.path.dirname(D.rstrip('/'))) + '/' + os.path.basename(D.rstrip('/')))

def drive_x(L, t):                                 # LIMO progress along base x (approximate ramp, 0.5 m)
    a, b = L['t_sw'] + 1.5, L['t_sw'] + 4.9
    u = min(max((t - a) / (b - a), 0.0), 1.0)
    return 0.5 * (10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5)

def box(scn, pos, size, rgba):
    if scn.ngeom >= scn.maxgeom: return
    g = scn.geoms[scn.ngeom]
    mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_BOX, np.array(size, float), np.array(pos, float), np.eye(3).ravel(), np.array(rgba, np.float32))
    scn.ngeom += 1

def frame(L, t):
    i = min(max(np.searchsorted(L['rt'], t) - 1, 0), len(L['rt']) - 1)
    q = L['rq'][i]
    for n, v in zip(('joint1', 'joint2', 'joint3', 'joint4', 'joint5'), q[:5]): d.qpos[JA[n]] = v
    d.qpos[JA['gripper_joint_1']], d.qpos[JA['gripper_joint_2']] = q[5], -q[5]
    j = min(np.searchsorted(L['pt'], t), len(L['pt']) - 1); c = L['pc'][j]
    d.qpos[JA['cup']:JA['cup'] + 7] = np.r_[c[:3], quat_up(c[3:6])]
    dx = drive_x(L, t)
    c0 = L['c0']; u = np.array([c0[0] - K.J1[0], c0[1] - K.J1_Y, 0]); u /= np.linalg.norm(u)
    for s, n in ((-1, 'cupA'), (1, 'cupB')):
        p = c0 + s * 0.0355 * u + np.array([-dx, 0, -0.092 - 0.002])
        d.qpos[JA[n]:JA[n] + 7] = np.r_[p, 1, 0, 0, 0]
    mujoco.mj_kinematics(m, d)
    cam = mujoco.MjvCamera(); cam.lookat[:] = [0.0, 0.0, 0.03]; cam.distance = 0.95; cam.azimuth = 180; cam.elevation = -28
    ren.update_scene(d, cam)
    sc = ren.scene
    hc = c0 + np.array([-dx, 0, 0])
    box(sc, [hc[0], hc[1], hc[2] - 0.092 - 0.002 - 0.046 - 0.004], [0.06, 0.1, 0.004], [.6, .5, .4, 1])   # holder top
    sp = L['spot'] + np.array([0.5 - dx, 0, 0])
    box(sc, [sp[0], sp[1] - 0.03, sp[2] - 0.0225], [0.12, 0.09, 0.0225], [.75, .62, .45, 1])  # table (drawn around the spot)
    box(sc, [sp[0], sp[1], sp[2] + 0.0005], [0.035, 0.035, 0.0005], [.3, .7, .3, 1])                      # cup spot
    img = Image.fromarray(ren.render().copy()); dr = ImageDraw.Draw(img)
    tt = t - L['t0']
    ph = '강화학습: 다가가 쥐기' if t < L['th'] else ('BT: 들어 올리기' if t < L['t_sw'] else (
        'BT: 옆으로 돌리며 주행' if t < L['t_sw'] + 5.9 else 'BT: 식탁에 놓기'))
    dr.rectangle([0, 0, W, 34], fill=(255, 255, 255))
    dr.text((10, 3), ph, fill=(0, 0, 0), font=FONT)
    dr.text((W - 150, 6), '%.1f s' % tt, fill=(0, 0, 0), font=FONT_S)
    dr.text((10, H - 28), 'Webots 기록 재생  기울기 %2.0f°' % c[6], fill=(255, 255, 255), font=FONT_S)
    dr.text((10, 40), L.get('label', ''), fill=(255, 230, 120), font=FONT_S)
    return np.asarray(img)

Ls = []
for a in dirs:
    lab, D = a.split('=', 1) if '=' in a else ('', a)
    Ls.append(load(D)); Ls[-1]['label'] = lab
dur = max(L['t_end'] - L['t0'] for L in Ls)
p = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', '%dx%d' % (W * len(Ls), H),
                      '-r', '20', '-i', '-', '-pix_fmt', 'yuv420p', '-vcodec', 'libx264', out], stdin=subprocess.PIPE)
for f in range(int(dur * 20) + 20):
    row = [frame(L, min(L['t0'] + f / 20, L['t_end'])) for L in Ls]
    p.stdin.write(np.concatenate(row, 1).tobytes())
p.stdin.close(); p.wait()
for L in Ls: print(L['name'], L['res'])
print('saved', out)
