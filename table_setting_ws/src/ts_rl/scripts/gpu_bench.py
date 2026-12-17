"""MuJoCo 물리 속도 측정: CPU 1코어 vs GPU(MuJoCo Warp) 병렬 환경.

학습을 GPU로 옮길 가치가 있는지 보려고 만들었다(보고서 4-7절).
물리 step만 잰다(정책·PPO 계산은 빠져 있다). 창을 띄우지 않는다.

    cd table_setting_ws/src/ts_rl
    systemd-run --user --scope -p MemoryMax=12G python scripts/gpu_bench.py 1024 4096

환경 4096개 이상에서 컵 모델은 GPU 메모리(16 GB)가 모자랄 수 있다.
"""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import mujoco  # noqa: E402

from ts_rl import model as M  # noqa: E402
from ts_rl.reach_env import SUBSTEPS  # noqa: E402

# 환경 하나에 미리 잡아 둘 접촉·제약 수. CPU에서 3000 step 돌려 본 최대값
# (컵: 접촉 120, 제약 480)보다 넉넉하게 잡았다.
CAP = {False: dict(nconmax=8, nccdmax=8, njmax=40),
       True: dict(nconmax=160, nccdmax=160, njmax=720)}


def cpu(cup, n=20000):
    m = M.load(cup=cup)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    t0 = time.time()
    for _ in range(n):
        mujoco.mj_step(m, d)
    return n / (time.time() - t0)


def gpu(cup, nworld, reps=200):
    import warp as wp
    import mujoco_warp as mjw
    wp.config.quiet = True
    m = M.load(cup=cup)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    mw = mjw.put_model(m)
    dw = mjw.put_data(m, d, nworld=nworld, **CAP[cup])
    mjw.step(mw, dw)
    wp.synchronize()
    with wp.ScopedCapture() as cap:
        mjw.step(mw, dw)
    t0 = time.time()
    for _ in range(reps):
        wp.capture_launch(cap.graph)
    wp.synchronize()
    return nworld * reps / (time.time() - t0)


def main():
    sizes = [int(x) for x in sys.argv[1:]] or [1024, 4096]
    for cup in (False, True):
        name = '컵 탑' if cup else '팔만'
        r = cpu(cup)
        print('%s CPU 1코어: 물리 %.0f step/s (행동 %.0f step/s)' % (name, r, r / SUBSTEPS), flush=True)
        for n in sizes:
            try:
                r = gpu(cup, n)
            except RuntimeError as e:
                print('%s GPU %d개: 실패 %s' % (name, n, str(e)[:120]), flush=True)
                break
            print('%s GPU %d개: 물리 %.0f step/s (행동 %.0f step/s)' % (name, n, r, r / SUBSTEPS), flush=True)


if __name__ == '__main__':
    main()
