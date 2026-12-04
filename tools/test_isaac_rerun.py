"""ISAAC PORT: several runs in ONE process (as run_simulations_isaac.py does) must not affect each other.

    cd rotorpy/examples && ~/isaacsim-env/bin/python -u ../../tools/test_isaac_rerun.py

Runs run_simulation() of coordination_with_mpc_automated_isaac.py three times: A (3 drones), B (5 drones), A again,
each with np.random.seed(0). A and the repeat of A must be bit-identical.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
EX = os.path.join(HERE, "..", "rotorpy", "examples")
sys.path.insert(0, os.path.join(HERE, "..", "rotorpy"))
sys.path.insert(0, EX)
os.chdir(EX)

import numpy as np  # noqa: E402
import rotorpy.config as cfg  # noqa: E402
cfg.t_final = 8.0                       # short runs; set before the scripts import config values
cfg.T = int(cfg.t_final / cfg.time_step)

import coordination_with_mpc_automated_isaac as auto  # noqa: E402  (starts the SimulationApp)

results = []
for n in (3, 5, 3):
    np.random.seed(0)
    before = set(os.listdir("plots"))
    auto.run_simulation({"num_agents": n, "traj_type": "circular", "delays": [0.0, 1.0, 2.0, 3.0, 4.0]})
    new = sorted(set(os.listdir("plots")) - before)
    z = np.load(os.path.join("plots", new[-1], "plot_data.npz"), allow_pickle=True)
    results.append(z["all_pos"][: int(z["t"])].copy())
    print(f"[rerun test] run with {n} drones -> plots/{new[-1]}, positions {results[-1].shape}", flush=True)

a, b = results[0], results[2]
same = a.shape == b.shape and np.array_equal(a, b)
print(f"[rerun test] first vs third run (same settings): shapes {a.shape} {b.shape}, "
      f"max |diff| {np.abs(a - b).max() if a.shape == b.shape else 'n/a'} -> {'PASS' if same else 'FAIL'}", flush=True)
auto.simulation_app.close()
