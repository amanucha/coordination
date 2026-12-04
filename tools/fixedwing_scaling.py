"""ISAAC PORT, FIXED-WING VARIANT: choose the similarity scaling (length scale k, time scale tau) for a scenario.

    python3 tools/fixedwing_scaling.py circles lissajous

Rules (all speeds at gamma_dot = 1, i.e. the nominal mission timing):
  * speed factor s = k / tau is set so the FASTEST point of all paths is flown at V_fast = 27 m/s (Aerosonde
    Va_max is 30 m/s). Slower paths then ask for less than Va_min = 21 m/s, and those aircraft must loiter
    (loop around their reference, at Va_min = 21 m/s); that is a real limit of a fixed-wing, not hidden.
  * k is set so a loiter loop (turn radius at Va_min with 30 deg bank, ~78 m) is at most 20 % of the smallest
    path size (circle radius, or Lissajous half-width), and so the fastest path's lateral acceleration is at
    most g*tan(30 deg).
  * tau = k / s, rounded so that one mission tick (0.05 s) is a whole number of 1 ms physics steps.
"""
import importlib
import os
import sys
import types

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
EX = os.path.join(HERE, "..", "rotorpy", "examples")
sys.path.insert(0, os.path.join(HERE, "..", "rotorpy"))
sys.path.insert(0, EX)

V_FAST, VA_MIN, A_LAT = 27.0, 21.0, 9.81 * np.tan(np.radians(30.0))
R_LOITER = VA_MIN ** 2 / A_LAT
SIZE = {"circular": lambda cfg: cfg.radius * 1.5, "lissajous": lambda cfg: cfg.width}


def stats(scenario):
    import rotorpy.config as cfg
    for k, v in importlib.import_module(f"scenarios.{scenario}").VALUES.items():
        setattr(cfg, k, v)
    cfg.T = int(cfg.t_final / cfg.time_step)
    src = open(os.path.join(EX, "coordination_with_mpc.py")).read()
    mod = types.ModuleType("cwm")
    exec(compile(src.replace("if __name__ == \"__main__\":", "if False:"), "cwm", "exec"), mod.__dict__)
    trajs = mod.generate_trajectories()
    ts = np.arange(0, cfg.t_final + 40, 0.05)
    vmax, amax = 0.0, 0.0
    for tr in trajs:
        v = np.array([np.ravel(tr.update(t)['x_dot']) for t in ts])
        a = np.array([np.ravel(tr.update(t)['x_ddot']) for t in ts])
        sp = np.linalg.norm(v, axis=1)
        alat = np.linalg.norm(np.cross(v, a), axis=1) / np.maximum(sp, 1e-6)
        vmax, amax = max(vmax, sp.max()), max(amax, alat.max())
    return cfg.traj_type, vmax, amax, SIZE[cfg.traj_type](cfg)


if __name__ == "__main__":
    for sc in sys.argv[1:]:
        traj_type, vmax, amax, size = stats(sc)
        s = V_FAST / vmax
        k = max(R_LOITER / (0.2 * size), s ** 2 * amax / A_LAT)
        tau = np.ceil(k / s * 50) / 50
        print(f"{sc} ({traj_type}): max path speed {vmax:.3f} m/s, max lateral acc {amax:.3f} m/s2, size {size:.2f} m "
              f"-> scale k = {k:.1f}, time tau = {tau:.2f} (speed factor {k / tau:.2f}, loiter loop {R_LOITER:.0f} m "
              f"= {R_LOITER / k:.3f} mission m)")
