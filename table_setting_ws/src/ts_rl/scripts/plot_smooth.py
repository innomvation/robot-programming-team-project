#!/usr/bin/env python3
"""Figure for the pyramid / smoothness comparison (report 4-3).
usage: plot_smooth.py OUT.png RUN_SMOOTH RUN_CAPS EVAL_JSON...
  left : training success rate (tensorboard rollout/success_rate) of the two runs
  right: mean action change per step from eval_cup.py --pyramid 1 JSONs (one bar per JSON, label = run name)"""
import glob
import json
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from tensorboard.backend.event_processing.event_accumulator import EventAccumulator  # noqa: E402

BLUE, ORANGE, GRAY = '#2a78d6', '#eb6834', '#8a8984'
INK, INK2, GRID = '#0b0b0b', '#52514e', '#e4e3df'
plt.rcParams.update({'font.size': 10, 'axes.edgecolor': INK2, 'axes.labelcolor': INK, 'xtick.color': INK2,
                     'ytick.color': INK2, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'figure.facecolor': '#fcfcfb',
                     'axes.facecolor': '#fcfcfb', 'lines.linewidth': 2})
out, runs, evals = sys.argv[1], sys.argv[2:4], sys.argv[4:]
names = {'cup_pyr': 'reward penalty (--smooth)', 'cup_pyr_caps': 'CAPS loss', 'cup_v3_drft': 'before (no smoothing)'}
cols = {'cup_pyr': ORANGE, 'cup_pyr_caps': BLUE, 'cup_v3_drft': GRAY}
fig, (a1, a2) = plt.subplots(1, 2, figsize=(9.6, 3.6), gridspec_kw={'width_ratios': [3, 2]})
for run in runs:
    key = os.path.basename(run.rstrip('/'))
    e = EventAccumulator(sorted(glob.glob(os.path.join(run, 'tb', '*')))[-1])
    e.Reload()
    s = e.Scalars('rollout/success_rate')
    a1.plot([p.step / 1e6 for p in s], [p.value for p in s], color=cols[key], label=names[key])
a1.set_xlabel('training steps (millions)')
a1.set_ylabel('success rate (training rollouts)')
a1.set_ylim(0, 1.02)
a1.legend(loc='lower right', frameon=False)
a1.set_title('Pyramid top cup + single cup (70 / 30 %), MuJoCo', loc='left', color=INK, fontsize=10)
lab, val, cc = [], [], []
for f in evals:
    d = json.load(open(f))
    key = d['ckpt'].rstrip('/').split('/')[-3]
    lab.append(names[key].split(' (')[0])
    val.append(d['action_change_mean'])
    cc.append(cols[key])
bars = a2.bar(range(len(val)), val, color=cc, width=0.6)
for b, v in zip(bars, val):
    a2.text(b.get_x() + b.get_width() / 2, v, '%.3f' % v, ha='center', va='bottom', color=INK, fontsize=9)
a2.set_xticks(range(len(val)), lab)
a2.set_ylabel('mean |a_t - a_t-1|^2 per step')
a2.set_title('Action change, pyramid, 100 episodes', loc='left', color=INK, fontsize=10)
a2.grid(axis='x', visible=False)
fig.tight_layout()
fig.savefig(out, dpi=150)
print('saved', out)
