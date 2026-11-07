"""CPU CupLiftEnv vs GpuCupEnv: same start state, same actions (the trained policy, run on the CPU env), compare
reward / lift / contacts / tilt step by step. usage: check_gpu_env.py [K] [TORSION] [CKPT]
  K: servo stiffness scale (1 = nominal), TORSION: torsional friction scale (1 = nominal), both envs alike."""
import os, sys, pickle
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import torch, numpy as np
from stable_baselines3 import PPO
from ts_rl.cup_env import CupLiftEnv
from ts_rl.gpu_cup_env import GpuCupEnv
ck = sys.argv[3] if len(sys.argv) > 3 else 'runs/cup_grip/ckpt/08000000'
pol = PPO.load(ck + '/model.zip', device='cpu'); vn = pickle.load(open(ck + '/vecnorm.pkl', 'rb'))
G = GpuCupEnv(8, bank=64, dr=False, torsion_dr=False, grip_z=1.0)
K = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0
TORS = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
for ep, pyr in enumerate([True, False, True]):
    C = CupLiftEnv(pyramid=1.0 if pyr else 0.0, grip_z=1.0)
    o, _ = C.reset(seed=500 + ep)
    C.m.actuator_gainprm[:7, 0] = C.kp0 * K; C.m.actuator_biasprm[:7, 1] = -C.kp0 * K; C.m.actuator_biasprm[:7, 2] = C.kv0 * np.sqrt(K)
    C.m.geom_friction[:, 1] *= TORS
    w = 0
    G.qpos[w] = torch.tensor(C.d.qpos, dtype=torch.float32, device='cuda'); G.qvel[w] = torch.tensor(C.d.qvel, dtype=torch.float32, device='cuda')
    G.qacc_ws[w] = 0; G.mocap[w, 0] = torch.tensor(C.m.body('stand').pos, dtype=torch.float32, device='cuda')
    G.cmd[w] = torch.tensor(C.cmd, dtype=torch.float32, device='cuda'); G.g[w] = 0.7
    G.pyr[w] = C.pyr; G.z0[w] = C.z0; G.bot0[w] = torch.tensor(np.stack(C.bot0), dtype=torch.float32, device='cuda')
    G.gain[w, :7, 0] = G.kp0 * K; G.bias[w, :7, 1] = -G.kp0 * K; G.bias[w, :7, 2] = G.kv0 * np.sqrt(K)
    G.fric[w, :, 1] = G.tors0 * TORS
    G.t[w] = 0; G.held[w] = 0; G.up_n[w] = 0; G.success[w] = False; G.a_prev[w] = 0
    og = G._bank_obs(torch.tensor([w], device='cuda'))[0].cpu().numpy()
    print('ep', ep, 'pyr', pyr, 'start obs max diff %.2e' % np.abs(og - o).max())
    rc, rg, done, k = [], [], False, 0
    while not done:
        a = pol.predict(vn.normalize_obs(o), deterministic=True)[0]
        o, r, te, tr, info = C.step(a); done = te or tr
        A = torch.zeros(G.n, 5, device='cuda'); A[w] = torch.tensor(a, device='cuda')
        og, r2, te2, tr2, info2 = G.step(A)
        rc.append(r); rg.append(r2[w].item()); k += 1
        if k in (1, 5, 20, 60) or done:
            print('  step %3d  r cpu %.3f gpu %.3f | dz cpu %.4f gpu %.4f | both %d %d | tilt %.1f %.1f | term %s %s' % (
                k, r, rg[-1], info['dz'], info2['dz'][w].item(), info['both'], info2['both'][w].item(), info['tilt'], info2['tilt'][w].item(), te, te2[w].item()))
        if te2[w] or tr2[w]:
            if not done: print('  GPU ended early at', k)
            break
    print('  return cpu %.1f gpu %.1f, success cpu %s gpu %s' % (sum(rc), sum(rg), info['is_success'], info2['success'][w].item()))
