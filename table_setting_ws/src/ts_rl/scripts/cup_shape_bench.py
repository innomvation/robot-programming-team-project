"""종이컵 충돌 모양별 속도 비교 (보고서 4-8절). 창을 띄우지 않는다.

학습된 정책으로 데모 탑 맨 위 컵 집기 1회를 CPU로 돌려(성공 여부·접촉 수·CPU 속도),
두 손가락이 컵에 닿은 순간의 상태를 GPU(MuJoCo Warp) 환경 N개에 복사해 물리 속도를 잰다.

    cd table_setting_ws/src/ts_rl
    systemd-run --user --scope -p MemoryMax=12G python scripts/cup_shape_bench.py mesh runs/cup_grip/ckpt/08000000 1024 4096

모양: box(기본, 상자 12장 + 바닥판) / mesh(속이 찬 48각 원뿔대) / sdf(속이 빈 곡면 껍데기)
"""
import os
import pickle
import sys
import time

if len(sys.argv) < 3:
    sys.exit(__doc__)
os.environ['TS_CUP_SHAPE'] = sys.argv[1]   # model.py reads it at import
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import mujoco  # noqa: E402
from stable_baselines3 import PPO  # noqa: E402

from ts_rl.cup_env import CupLiftEnv  # noqa: E402
from ts_rl.reach_env import SUBSTEPS  # noqa: E402

shape, ck, sizes = sys.argv[1], sys.argv[2], [int(x) for x in sys.argv[3:]]
pol = PPO.load(os.path.join(ck, 'model.zip'), device='cpu')
vn = pickle.load(open(os.path.join(ck, 'vecnorm.pkl'), 'rb'))
env = CupLiftEnv(pyramid=1.0)
obs, _ = env.reset(seed=10_000)
snap, nphys, maxcon, done, t0 = None, 0, 0, False, time.time()
while not done:
    obs, _, te, tr, info = env.step(pol.predict(vn.normalize_obs(obs), deterministic=True)[0])
    done = te or tr
    nphys += SUBSTEPS
    maxcon = max(maxcon, env.d.ncon)
    if snap is None and info['both']:
        snap = (env.d.qpos.copy(), env.d.qvel.copy(), env.d.ctrl.copy())
print('%s: 성공 %s, 최고 %.1f cm 들어 올림, 접촉 최대 %d개, CPU 1코어 물리 %.0f step/s (정책 포함)'
      % (shape, info['is_success'], 100 * info['dz'], maxcon, nphys / (time.time() - t0)), flush=True)
if not sizes or snap is None:
    sys.exit()

import warp as wp  # noqa: E402
import mujoco_warp as mjw  # noqa: E402
wp.config.quiet = True
m, d = env.m, env.d
d.qpos[:], d.qvel[:], d.ctrl[:] = snap
mujoco.mj_forward(m, d)
for n in sizes:
    try:
        mw = mjw.put_model(m)
        # 환경 하나당 미리 잡는 접촉·제약 수(전체가 아니라 하나당)
        dw = mjw.put_data(m, d, nworld=n, nconmax=160, nccdmax=160, njmax=720)
        mjw.step(mw, dw)
        wp.synchronize()
        with wp.ScopedCapture() as cap:
            mjw.step(mw, dw)
        t0 = time.time()
        for _ in range(200):
            wp.capture_launch(cap.graph)
        wp.synchronize()
        r = n * 200 / (time.time() - t0)
    except RuntimeError as e:
        print('%s GPU %d개: 실패 %s' % (shape, n, str(e)[:120]), flush=True)
        break
    print('%s GPU %d개: 물리 %.0f step/s (행동 %.0f step/s)' % (shape, n, r, r / SUBSTEPS), flush=True)
