"""ISAAC PORT: compare two runs saved by coordination_with_mpc(_isaac).py (plots/<timestamp>/plot_data.npz).

    python3 tools/compare_runs.py <rotorpy_run_dir> <isaac_run_dir>
"""
import sys

import numpy as np


def load(d):
    z = np.load(f"{d}/plot_data.npz", allow_pickle=True)
    t = int(z['t'])
    n = int(z['num_agents'])
    pos = z['all_pos'][:t]                                   # (t, n, 3)
    des = np.array([[np.ravel(p) for p in z['desired_trajectories'][i][:t]] for i in range(n)]).transpose(1, 0, 2)
    return dict(t=t, n=n, gamma=z['x'][:t, 0, :], gamma_dot=z['x'][:t, 1, :], u=z['u'][:t, 0, :], pos=pos,
                min_dist=np.array(z['min_distances'][:t]), cons=float(z['consensus_time']),
                mean_exec=float(z['mean_execution_time']))


a, b = load(sys.argv[1]), load(sys.argv[2])
t = min(a['t'], b['t'])
print(f"ticks: rotorpy {a['t']}, isaac {b['t']}  (compared over {t} ticks = {t * 0.05:.2f} s)")
print(f"consensus time: rotorpy {a['cons']:.2f} s, isaac {b['cons']:.2f} s")
for name in ('gamma', 'gamma_dot', 'u'):
    d = np.abs(a[name][:t] - b[name][:t])
    print(f"{name:9s}: max |diff| {d.max():.3e}, mean {d.mean():.3e}  "
          f"| final rotorpy {np.round(a[name][t - 1], 3)}, isaac {np.round(b[name][t - 1], 3)}")
dp = np.linalg.norm(a['pos'][:t] - b['pos'][:t], axis=2)
print(f"position : max |diff| {dp.max():.3e} m, mean {dp.mean():.3e} m")
print(f"min dist : rotorpy {a['min_dist'][:t].min():.3f} m, isaac {b['min_dist'][:t].min():.3f} m")
print(f"MPC solve: mean {a['mean_exec'] * 1e3:.1f} ms (rotorpy run), {b['mean_exec'] * 1e3:.1f} ms (isaac run)")
