#!/usr/bin/env python3
"""Figures for the status report. usage: plots.py OUT_DIR REACH_RUN(no DR) REACH_DR_RUN CUP_RUN ...
The error / torque figures use the DR run (the one moved to Webots); the curve shows both."""
import csv
import glob
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from tensorboard.backend.event_processing.event_accumulator import EventAccumulator  # noqa: E402

BLUE, ORANGE = '#2a78d6', '#eb6834'          # reference palette slots 1, 2 (validated pair)
INK, INK2, GRID = '#0b0b0b', '#52514e', '#e4e3df'
plt.rcParams.update({'font.size': 10, 'axes.edgecolor': INK2, 'axes.labelcolor': INK, 'xtick.color': INK2,
                     'ytick.color': INK2, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'figure.facecolor': '#fcfcfb',
                     'axes.facecolor': '#fcfcfb', 'lines.linewidth': 2})
out, reach0, reach, cups = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4:]
os.makedirs(out, exist_ok=True)

# 1) reach success (within 1 cm, 100 MuJoCo goals) vs training steps, without / with servo randomisation
fig, ax = plt.subplots(figsize=(6.4, 3.6))
for run, col, lab in ((reach0, ORANGE, 'PPO, fixed servo'), (reach, BLUE, 'PPO, randomised servo (DR)')):
    c = list(csv.DictReader(open(os.path.join(run, 'ckpt_curve.csv'))))
    x = [int(r['steps']) / 1e6 for r in c]
    y = [100 * float(r['success_1cm']) for r in c]
    ax.plot(x, y, color=col, marker='o', markersize=4, label=lab)
    ax.annotate('%.0f%%' % y[-1], (x[-1], y[-1]), xytext=(6, -4 if col == BLUE else 4), textcoords='offset points',
                color=INK, fontsize=9)
ax.axhline(100, color=INK2, linestyle='--', linewidth=1)
ax.text(0.2, 101.5, 'IK baseline: 100%', color=INK2, fontsize=9)
ax.set_xlabel('training steps (millions)')
ax.set_ylabel('within 1 cm (%), MuJoCo, 100 goals')
ax.set_ylim(0, 108)
ax.legend(loc='lower right', frameon=False)
ax.set_title('Reach: PPO success rate vs training (MuJoCo)', loc='left', color=INK)
fig.tight_layout()
fig.savefig(os.path.join(out, 'reach_success_vs_steps.png'), dpi=150)

# 1b) sim-to-sim: mean final error in MuJoCo vs Webots on the same 10 goals
import json  # noqa: E402
rows = []
for lab, run, sub in (('IK baseline', reach, 'webots_ik'), ('PPO, fixed servo', reach0, 'webots'), ('PPO, DR', reach, 'webots')):
    j = json.load(open(os.path.join(run, sub, 'summary.json')))
    rows.append((lab, j['mujoco_err_mean_mm_same_goals'], j['webots_err_mean_mm']))
fig, ax = plt.subplots(figsize=(6.4, 3.4))
yy = np.arange(len(rows))
h = 0.36
ax.barh(yy - h / 2 - 0.01, [r[1] for r in rows], height=h, color=ORANGE, label='MuJoCo')
ax.barh(yy + h / 2 + 0.01, [r[2] for r in rows], height=h, color=BLUE, label='Webots')
for i, r in enumerate(rows):
    ax.text(r[1] + 1, i - h / 2, '%.1f' % r[1], va='center', fontsize=9, color=INK)
    ax.text(r[2] + 1, i + h / 2, '%.1f' % r[2], va='center', fontsize=9, color=INK)
ax.set_yticks(yy, [r[0] for r in rows])
ax.invert_yaxis()
ax.axvline(10, color=INK2, linestyle=':', linewidth=1)
ax.set_xlabel('mean final error (mm), same 10 goals  (dotted: 1 cm)')
ax.legend(loc='lower right', frameon=False)
ax.grid(axis='y', visible=False)
ax.set_title('Reach: MuJoCo vs Webots', loc='left', color=INK)
fig.tight_layout()
fig.savefig(os.path.join(out, 'reach_mujoco_vs_webots.png'), dpi=150)

# 2) final error distribution (ECDF) RL vs IK, 3) shoulder torque per goal
g = list(csv.DictReader(open(os.path.join(reach, 'eval_goals.csv'))))
rl = np.sort([float(r['rl_err_mm']) for r in g])
ik = np.sort([float(r['ik_err_mm']) for r in g])
fig, ax = plt.subplots(figsize=(6.4, 3.6))
yy = np.arange(1, len(rl) + 1) / len(rl) * 100
ax.step(rl, yy, where='post', color=BLUE, label='PPO (deterministic)')
ax.step(ik, yy, where='post', color=ORANGE, label='IK baseline')
for v in (10, 20):
    ax.axvline(v, color=INK2, linestyle=':', linewidth=1)
ax.set_xscale('log')
ax.set_xlabel('final tool-point error (mm, log scale)')
ax.set_ylabel('goals with error ≤ x (%)')
ax.legend(loc='lower right', frameon=False)
ax.set_title('Reach (MuJoCo): final error, 100 goals', loc='left', color=INK)
fig.tight_layout()
fig.savefig(os.path.join(out, 'reach_error_ecdf.png'), dpi=150)

fig, ax = plt.subplots(figsize=(4.6, 4.2))
ti = np.array([float(r['ik_tau2_hold']) for r in g])
tr = np.array([float(r['rl_tau2_hold']) for r in g])
ax.scatter(ti, tr, s=22, color=BLUE, edgecolor='#fcfcfb', linewidth=1)
m = max(ti.max(), tr.max()) * 1.05
ax.plot([0, m], [0, m], color=INK2, linestyle='--', linewidth=1)
ax.text(m * 0.55, m * 0.6, 'same torque', color=INK2, fontsize=9, rotation=40)
ax.set_xlim(0, m)
ax.set_ylim(0, m)
ax.set_xlabel('IK baseline: joint2 holding torque (Nm)')
ax.set_ylabel('PPO: joint2 holding torque (Nm)')
ax.set_title('Shoulder (joint2, ID12) torque per goal', loc='left', color=INK, fontsize=10)
fig.tight_layout()
fig.savefig(os.path.join(out, 'reach_shoulder_torque.png'), dpi=150)

# 4) training reward curves (tensorboard) for the cup runs
if cups:
    fig, ax = plt.subplots(figsize=(6.4, 3.6))
    for run, col in zip(cups, (ORANGE, '#1baf7a', BLUE)):
        f = sorted(glob.glob(os.path.join(run, 'tb', '*')))[-1]
        e = EventAccumulator(f)
        e.Reload()
        s = e.Scalars('rollout/ep_rew_mean')
        ax.plot([p.step / 1e6 for p in s], [p.value for p in s], color=col, label=os.path.basename(run.rstrip('/')))
    ax.set_xlabel('training steps (millions)')
    ax.set_ylabel('mean episode reward')
    ax.legend(loc='lower right', frameon=False)
    ax.set_title('Cup lift (MuJoCo): training reward (each version has its own reward)', loc='left', color=INK, fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'cup_training_reward.png'), dpi=150)
print('saved to', out)
