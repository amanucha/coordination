"""ISAAC PORT: compare the 2026-03-18 batch (run_simulations.py) across: the original's saved runs (rotorpy, March),
the re-run in rotorpy, and the Isaac run. Runs are matched by (traj_type, num_agents, K) from simulation_results.json.

    python3 tools/compare_batch0318.py <original plots dir> <rotorpy plots dir> <isaac plots dir> [--since YYYY-MM-DD_HH-MM-SS]
"""
import glob
import json
import os
import sys

import numpy as np


def index(root, since=None):
    out = {}
    for f in sorted(glob.glob(os.path.join(root, "*", "simulation_results.json"))):
        d = os.path.dirname(f)
        if since and os.path.basename(d)[:19] < since:
            continue
        r = json.load(open(f))
        out[(r.get("traj_type", r.get("trajectory_type")), int(r["num_agents"]), int(r["K"]))] = d
    return out


def load(d):
    z = np.load(os.path.join(d, "plot_data.npz"), allow_pickle=True)
    t = int(z["t"])
    return dict(t=t, gamma=z["x"][:t, 0, :], gamma_dot=z["x"][:t, 1, :], pos=z["all_pos"][:t],
                cons=float(z["consensus_time"]), md=np.array(z["min_distances"][:t]))


args = [a for a in sys.argv[1:] if not a.startswith("--")]
since = sys.argv[sys.argv.index("--since") + 1] if "--since" in sys.argv else None
if since in args:
    args.remove(since)
orig, rot, isa = index(args[0]), index(args[1], since), index(args[2], since)
print("| traj | drones | K | ticks orig / rotorpy / Isaac | consensus [s] orig / rotorpy / Isaac | gamma max diff: orig-rotorpy, rotorpy-Isaac, orig-Isaac "
      "| position diff rotorpy-Isaac [m] max / mean (before any drone < -0.5 m) |")
print("|---|---|---|---|---|---|---|")
for key in sorted(set(orig) | set(rot) | set(isa)):
    runs = [load(s[key]) if key in s else None for s in (orig, rot, isa)]
    fmt = lambda f: " / ".join("-" if r is None else f(r) for r in runs)
    def gdiff(a, b):
        if a is None or b is None:
            return "-"
        t = min(a["t"], b["t"])
        return f"{np.abs(a['gamma'][:t] - b['gamma'][:t]).max():.1e}"
    a, b = runs[1], runs[2]
    if a is not None and b is not None:
        t = min(a["t"], b["t"])
        low = np.minimum(a["pos"][:t, :, 2].min(axis=1), b["pos"][:t, :, 2].min(axis=1)) < -0.5
        tt = int(np.argmax(low)) if low.any() else t
        dp = np.linalg.norm(a["pos"][:tt] - b["pos"][:tt], axis=2)
        pos = f"{dp.max():.3f} / {dp.mean():.4f}" + (f" (until t = {tt * 0.05:.2f} s)" if low.any() else "")
    else:
        pos = "-"
    print(f"| {key[0]} | {key[1]} | {key[2]} | {fmt(lambda r: str(r['t']))} | {fmt(lambda r: format(r['cons'], '.2f'))} "
          f"| {gdiff(runs[0], runs[1])}, {gdiff(runs[1], runs[2])}, {gdiff(runs[0], runs[2])} | {pos} |")
