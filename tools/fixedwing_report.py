"""ISAAC PORT, FIXED-WING VARIANT: plots and numbers for one fixed-wing run.

    python3 tools/fixedwing_report.py rotorpy/examples/plots/<run>

Writes <run>/fixedwing_tracks.png (flown path vs reference, physical metres, top view) and
<run>/fixedwing_errors.png (tracking error in mission metres, speed vs reference speed), and prints a summary.
"""
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import os  # noqa: E402
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "rotorpy"))
from rotorpy.vehicles.fixedwing_aerosonde import AEROSONDE  # noqa: E402
VMIN, VMAX = AEROSONDE["Va_min"], AEROSONDE["Va_max"]

d = sys.argv[1].rstrip("/")
L = np.load(f"{d}/fixedwing_log.npz")
z = np.load(f"{d}/plot_data.npz", allow_pickle=True)
pos, pref, vel, vref = L["pos"], L["p_ref"], L["vel"], L["v_ref"]
k, ts, tp = float(L["scale"]), float(L["time_scale"]), float(L["t_phys"])
n_t, n = pos.shape[:2]
t_mission = np.arange(1, n_t + 1) * 0.05
err = np.linalg.norm(pos - pref, axis=2) / k
sp, sr = np.linalg.norm(vel, axis=2), np.linalg.norm(vref, axis=2)
colors = plt.rcParams["axes.prop_cycle"].by_key()["color"]

fig, ax = plt.subplots(figsize=(7, 7))
for i in range(n):
    ax.plot(pref[:, i, 0], pref[:, i, 1], "--", color=colors[i], lw=1, label=f"reference {i}")
    ax.plot(pos[:, i, 0], pos[:, i, 1], color=colors[i], lw=1.5, label=f"aircraft {i}")
    ax.plot(pos[0, i, 0], pos[0, i, 1], "o", color=colors[i])
ax.set_aspect("equal")
ax.set_xlabel("x [m, physical]")
ax.set_ylabel("y [m, physical]")
ax.set_title(f"Fixed-wing (Aerosonde) in Isaac Sim, top view\nscale {k:g}x, time {ts:g}x")
ax.legend(fontsize=8)
fig.tight_layout()
fig.savefig(f"{d}/fixedwing_tracks.png", dpi=120)

fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
for i in range(n):
    a1.plot(t_mission, err[:, i], color=colors[i], label=f"aircraft {i}")
    a2.plot(t_mission, sp[:, i], color=colors[i], label=f"aircraft {i}")
    a2.plot(t_mission, sr[:, i], "--", color=colors[i], lw=1)
a2.axhspan(VMIN, VMAX, color="0.9", zorder=0, label="Aerosonde speed range")
a1.set_ylabel("tracking error\n[mission m]")
a2.set_ylabel("speed [m/s, physical]\n(dashed: reference)")
a2.set_xlabel("mission time [s]")
a1.legend(fontsize=8)
a2.legend(fontsize=8)
fig.tight_layout()
fig.savefig(f"{d}/fixedwing_errors.png", dpi=120)

half = n_t // 2
print(f"{d}: {n_t} ticks, mission {n_t * 0.05:.1f} s = physical {n_t * tp:.0f} s, scale {k:g}, time {ts:g}, "
      f"consensus {float(z['consensus_time']):.2f} s")
for i in range(n):
    slow = np.mean(sr[:, i] < VMIN) * 100
    fast = np.mean(sr[:, i] > VMAX) * 100
    print(f"  aircraft {i}: tracking error [mission m] max {err[:, i].max():.3f}, mean of 2nd half {err[half:, i].mean():.3f}; "
          f"reference below {VMIN:g} m/s {slow:.0f}% / above {VMAX:g} m/s {fast:.0f}% of the time; "
          f"altitude {pos[:, i, 2].min():.0f}..{pos[:, i, 2].max():.0f} m")
print(f"  min distance between aircraft: {np.min(z['min_distances']):.3f} mission m")
