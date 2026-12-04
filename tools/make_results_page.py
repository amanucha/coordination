"""ISAAC PORT: build rotorpy/examples/plots/index.html, a side-by-side gallery of the result plots (seed 0).

    python3 tools/make_results_page.py      # then open rotorpy/examples/plots/index.html in a browser
"""
import html
import os

P = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "rotorpy", "examples", "plots")
# (title, rotorpy run, Isaac quadrotor run, Isaac fixed-wing run): all seed 0, folders checked 2026-12-04
ROWS = [
    ("Circles (3 drones)", "2026-12-04_15-01-25", "2026-12-04_15-01-53", "2026-12-04_13-07-00"),
    ("Tunnel, sequential cost", "2026-12-04_01-27-42", "2026-12-04_01-30-27", None),
    ("Tunnel, competing cost", "2026-12-04_11-07-57", "2026-12-04_11-18-23", None),
    ("Mixed (the drones fall after ~33 s in both simulators, as in the original)", "2026-12-04_11-19-56", "2026-12-04_11-21-24", None),
    ("Lissajous", "2026-12-04_11-23-04", "2026-12-04_11-24-47", "2026-12-04_14-35-32"),
]
IMAGES = ["Gammas.png", "Gamma_Dots.png", "trajectories_2d_with_desired.jpg", "trajectories.jpg", "Distances.png"]
FW_IMAGES = ["fixedwing_tracks.png", "fixedwing_errors.png"]

h = ['<!DOCTYPE html><html><head><meta charset="utf-8"><title>Isaac Sim port: results</title><style>'
     'body{font-family:sans-serif;margin:20px;background:#fafafa}h2{margin-top:40px;border-bottom:1px solid #ccc}'
     'table{border-collapse:collapse}td{vertical-align:top;padding:4px;text-align:center;font-size:13px}'
     'img{width:360px;border:1px solid #ddd;background:#fff}th{padding:4px}</style></head><body>',
     '<h1>rotorpy vs Isaac Sim (quadrotor), and the fixed-wing variant: seed 0</h1>',
     '<p>Click an image to open it full size. One column per simulator; the run folder is under each heading. '
     'In every pair, gamma and gamma_dot are identical in rotorpy and Isaac (see PORTING.md). '
     'Fixed-wing plots are in physical metres (the paths are scaled up), the gamma plots in mission units.</p>']
for title, r, i, fw in ROWS:
    cols = [(n, d) for n, d in (("rotorpy", r), ("Isaac Sim, quadrotor", i), ("Isaac Sim, fixed-wing", fw)) if d]
    h.append(f"<h2>{html.escape(title)}</h2><table><tr><th></th>")
    h += [f"<th>{n}<br><small>{d}</small></th>" for n, d in cols] + ["</tr>"]
    h.append("<tr><td><b>video</b><br><small>2x real time</small></td>")
    for _, d in cols:
        p = f"{d}/animation.mp4"
        h.append(f'<td><video controls preload="metadata" width="360" src="{p}"></video></td>'
                 if os.path.exists(os.path.join(P, p)) else "<td>(no video: python3 tools/make_videos.py)</td>")
    h.append("</tr>")
    for im in IMAGES + (FW_IMAGES if fw else []):
        h.append(f"<tr><td><b>{im.split('.')[0]}</b></td>")
        for _, d in cols:
            p = f"{d}/{im}"
            h.append(f'<td><a href="{p}"><img src="{p}"></a></td>' if os.path.exists(os.path.join(P, p)) else "<td>-</td>")
        h.append("</tr>")
    h.append("</table>")
h.append("<h2>The original's March batch (16 runs per simulator)</h2><p>Run folders: the \"Results saved in\" lines of "
         "tools/logs/batch0318_rotorpy.log and tools/logs/batch0318_isaac.log. Comparison table: PORTING.md.</p></body></html>")
open(os.path.join(P, "index.html"), "w").write("\n".join(h))
print(os.path.abspath(os.path.join(P, "index.html")))
