"""ISAAC PORT: render a run as a video (top view of the vehicles + gamma with a time cursor).

    python3 tools/make_videos.py <run dir>=<label> [...]      # writes <run>/animation.mp4
    e.g. rotorpy/examples/plots/2026-12-04_15-01-25="rotorpy"

Positions are in mission units (for fixed-wing runs too: the fleet reports them scaled back). Reference paths are drawn
from the trajectories the run followed (desired_trajectories: path at mission time); the moving dot is the vehicle.
"""
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.animation import FFMpegWriter  # noqa: E402

FPS, EVERY = 20, 2          # one frame per 2 ticks (0.1 s of mission time), 20 frames per second -> 2x real time


def render(d, kind):
    d = d.rstrip("/")
    z = np.load(f"{d}/plot_data.npz", allow_pickle=True)
    cfg = json.load(open(f"{d}/config.json"))
    t = int(z["t"])
    pos = z["all_pos"][:t]
    n = pos.shape[1]
    gamma = z["x"][:t, 0, :]
    time = np.arange(t) * 0.05
    des = [np.array([np.ravel(p) for p in z["desired_trajectories"][i][:t]]) for i in range(n)]
    fw = os.path.exists(f"{d}/fixedwing_log.npz")
    colors = plt.rcParams["axes.prop_cycle"].by_key()["color"]

    fig, (ax, ag) = plt.subplots(1, 2, figsize=(12, 5.5), gridspec_kw=dict(width_ratios=[1.1, 1]))
    title = fig.suptitle("")
    for i in range(n):
        ax.plot(des[i][:, 0], des[i][:, 1], "--", color=colors[i % 10], lw=0.8, alpha=0.6)
        ag.plot(time, gamma[:, i], color=colors[i % 10], lw=1.2, label=f"{'aircraft' if fw else 'drone'} {i}")
    trails = [ax.plot([], [], color=colors[i % 10], lw=1.5)[0] for i in range(n)]
    dots = [ax.plot([], [], "o", color=colors[i % 10], ms=7, mec="k")[0] for i in range(n)]
    lo, hi = np.min(np.r_[pos[:, :, :2].reshape(-1, 2), np.vstack(des)[:, :2]], axis=0), \
        np.max(np.r_[pos[:, :, :2].reshape(-1, 2), np.vstack(des)[:, :2]], axis=0)
    if cfg.get("traj_type") == "mixed":                  # the drones fall far away after ~33 s: keep the paths in view
        lo, hi = np.min(np.vstack(des)[:, :2], axis=0) - 1, np.max(np.vstack(des)[:, :2], axis=0) + 1
    pad = 0.08 * max(hi - lo)
    ax.set_xlim(lo[0] - pad, hi[0] + pad)
    ax.set_ylim(lo[1] - pad, hi[1] + pad)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m, mission]")
    ax.set_ylabel("y [m, mission]")
    ax.set_title("top view (dashed: paths)")
    cursor = ag.axvline(0, color="k", lw=1)
    ag.set_xlabel("time [s]")
    ag.set_ylabel("gamma")
    ag.set_title(f"gamma (consensus at {float(z['consensus_time']):.2f} s)")
    ag.legend(fontsize=8, loc="upper left")
    fig.tight_layout(rect=(0, 0, 1, 0.94))

    out = f"{d}/animation.mp4"
    writer = FFMpegWriter(fps=FPS, bitrate=2400)
    with writer.saving(fig, out, dpi=90):
        for k in range(0, t, EVERY):
            for i in range(n):
                s = max(0, k - 200)
                trails[i].set_data(pos[s:k + 1, i, 0], pos[s:k + 1, i, 1])
                dots[i].set_data([pos[k, i, 0]], [pos[k, i, 1]])
            cursor.set_xdata([time[k], time[k]])
            title.set_text(f"{cfg.get('traj_type')}  |  {kind}  |  t = {time[k]:5.2f} s  |  {os.path.basename(d)}")
            writer.grab_frame()
    plt.close(fig)
    return out, kind


if __name__ == "__main__":
    for arg in sys.argv[1:]:
        d, kind = arg.split("=", 1)
        out, kind = render(d, kind)
        print(f"{out}  ({kind})", flush=True)
