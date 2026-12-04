"""ISAAC PORT: compare every rotorpy/Isaac pair listed in tools/logs/overnight/index.tsv and print a markdown table.

    python3 tools/summarize_batch.py
"""
import csv
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.argv = [sys.argv[0], "x", "y"]          # compare_runs.load is reused; its top-level code needs two args
import importlib.util  # noqa: E402
spec = importlib.util.spec_from_file_location("compare_runs_mod", os.path.join(HERE, "compare_runs.py"))
src = open(os.path.join(HERE, "compare_runs.py")).read().split("\na, b = load(")[0]
ns = {}
exec(compile(src, "compare_runs", "exec"), ns)
load = ns["load"]

rows = list(csv.DictReader(open(os.path.join(HERE, "logs", "overnight", "index.tsv")), delimiter="\t"))
runs = {(r["scenario"], r["seed"], r["sim"]): r for r in rows if r["exit"] == "0"}
print("| scenario | seed | ticks rotorpy / Isaac | consensus [s] rotorpy / Isaac | gamma max diff | gamma_dot max diff "
      "| position diff [m] max / mean | min dist [m] rotorpy / Isaac |")
print("|---|---|---|---|---|---|---|---|")
for sc in dict.fromkeys(r["scenario"] for r in rows):
    for seed in sorted({r["seed"] for r in rows}):
        if (sc, seed, "rotorpy") not in runs or (sc, seed, "isaac") not in runs:
            print(f"| {sc} | {seed} | missing | | | | | |")
            continue
        a, b = load(runs[(sc, seed, "rotorpy")]["plots_dir"]), load(runs[(sc, seed, "isaac")]["plots_dir"])
        t = min(a["t"], b["t"])
        dg = np.abs(a["gamma"][:t] - b["gamma"][:t]).max()
        dgd = np.abs(a["gamma_dot"][:t] - b["gamma_dot"][:t]).max()
        dp = np.linalg.norm(a["pos"][:t] - b["pos"][:t], axis=2)
        print(f"| {sc} | {seed} | {a['t']} / {b['t']} | {a['cons']:.2f} / {b['cons']:.2f} | {dg:.1e} | {dgd:.1e} "
              f"| {dp.max():.3f} / {dp.mean():.4f} | {a['min_dist'][:t].min():.3f} / {b['min_dist'][:t].min():.3f} |")
