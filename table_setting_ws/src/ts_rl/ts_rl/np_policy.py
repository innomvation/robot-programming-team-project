"""Deterministic actor in plain numpy (see scripts/export_policy.py). Same output as PPO.predict(deterministic=True)."""
import numpy as np


class NpPolicy:
    def __init__(self, path):
        z = np.load(path)
        self.mean, self.var = z['obs_mean'], z['obs_var']
        self.clip, self.eps = float(z['clip_obs']), float(z['eps'])
        n = int(z['n_layers'])
        self.layers = [(z['W%d' % i], z['b%d' % i]) for i in range(n)]

    def __call__(self, obs):
        x = np.clip((np.asarray(obs, dtype=np.float64) - self.mean) / np.sqrt(self.var + self.eps), -self.clip, self.clip)
        for W, b in self.layers[:-1]:
            x = np.tanh(W @ x + b)
        W, b = self.layers[-1]
        return np.clip(W @ x + b, -1.0, 1.0)
