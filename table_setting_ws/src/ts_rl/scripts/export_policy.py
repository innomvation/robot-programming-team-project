#!/usr/bin/env python3
"""Export the deterministic actor (obs normalisation + MLP mean, tanh layers) to a .npz that numpy alone can run
(the Webots/ROS side uses the system Python without torch). usage: export_policy.py RUN_DIR"""
import os
import pickle
import sys

import numpy as np
from stable_baselines3 import PPO

run = sys.argv[1]
model = PPO.load(os.path.join(run, 'model.zip'), device='cpu')
vn = pickle.load(open(os.path.join(run, 'vecnorm.pkl'), 'rb'))
sd = {k: v.cpu().numpy() for k, v in model.policy.state_dict().items()}
out = {'obs_mean': vn.obs_rms.mean, 'obs_var': vn.obs_rms.var, 'clip_obs': np.array(vn.clip_obs), 'eps': np.array(vn.epsilon)}
i = 0
for k in sorted(k for k in sd if k.startswith('mlp_extractor.policy_net') and k.endswith('weight')):
    out['W%d' % i] = sd[k]
    out['b%d' % i] = sd[k[:-6] + 'bias']
    i += 1
out['W%d' % i] = sd['action_net.weight']
out['b%d' % i] = sd['action_net.bias']
out['n_layers'] = np.array(i + 1)
np.savez(os.path.join(run, 'policy_np.npz'), **out)
print('saved', os.path.join(run, 'policy_np.npz'))
