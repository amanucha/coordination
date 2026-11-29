"""ISAAC PORT: run an UNMODIFIED example script with a scenario preset.

    python run_scenario.py circles coordination_with_mpc.py                       # original, rotorpy simulator
    ~/isaacsim-env/bin/python run_scenario.py circles coordination_with_mpc_isaac.py [--gui]   # Isaac Sim

Options: --vehicle crazyflie|hummingbird (default crazyflie, as in the original)
         --t_final SECONDS (overrides the scenario)
         --seed N (numpy seed; the original does not seed, so the default is no seed)

How it works: it imports rotorpy.config, sets the scenario values on it (and the values that
config.py derives from them: T), then runs the script as __main__. Every module that does
`from rotorpy.config import *` afterwards (the script, rotorpy.mpc, the trajectories) sees them.
No file is changed on disk.
"""
import argparse
import importlib
import os
import runpy
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROTORPY = os.path.dirname(HERE)
# Use this repo's rotorpy, not the one on PYTHONPATH (~/.bashrc points at rotorpy_coordination).
sys.path.insert(0, REPO_ROTORPY)
sys.path.insert(0, HERE)

ap = argparse.ArgumentParser()
ap.add_argument("scenario")
ap.add_argument("script")
ap.add_argument("--vehicle", default="crazyflie", choices=["crazyflie", "hummingbird"])
ap.add_argument("--t_final", type=float, default=None)
ap.add_argument("--seed", type=int, default=None)
args, rest = ap.parse_known_args()

import numpy as np  # noqa: E402
import rotorpy  # noqa: E402
import rotorpy.config as cfg  # noqa: E402

assert os.path.dirname(os.path.abspath(rotorpy.__file__)) == os.path.join(REPO_ROTORPY, "rotorpy"), rotorpy.__file__
assert "rotorpy.mpc" not in sys.modules

values = dict(importlib.import_module(f"scenarios.{args.scenario}").VALUES)
# config.py derives A, B, time_step, wind_duration (and default_winds.py binds time_step) from h at import time.
# Changing these in memory would leave stale copies, so a scenario may not set them.
_FORBIDDEN = {'h', 'time_step', 'A', 'B', 'T', 'wind_duration', 'nx', 'nu'}
if _FORBIDDEN & set(values):
    raise ValueError(f"scenario may not set {sorted(_FORBIDDEN & set(values))}: edit them in a separate config copy instead")
if args.t_final is not None:
    values["t_final"] = args.t_final
for k, v in values.items():
    if not hasattr(cfg, k):
        raise KeyError(f"scenario sets '{k}', which config.py does not define")
    setattr(cfg, k, v)
cfg.T = int(cfg.t_final / cfg.time_step)          # same formula as config.py

if args.vehicle == "hummingbird":
    # The scripts do `from rotorpy.vehicles.crazyflie_params import quad_params`; point that name at the
    # Hummingbird parameters so the scripts stay byte-identical. Applies to rotorpy and Isaac runs alike.
    import rotorpy.vehicles.crazyflie_params as cf
    import rotorpy.vehicles.hummingbird_params as hb
    cf.quad_params = hb.quad_params

if args.seed is not None:
    np.random.seed(args.seed)

print(f"[run_scenario] scenario={args.scenario} vehicle={args.vehicle} script={args.script} "
      f"rotorpy={rotorpy.__file__} T={cfg.T} values={values}", flush=True)
os.chdir(HERE)                                     # the scripts write to ./log and ./plots
os.makedirs("log", exist_ok=True)
sys.argv = [args.script] + rest
runpy.run_path(os.path.join(HERE, args.script), run_name="__main__")
