"""ISAAC PORT: export the result gallery to results/ (tracked by git), so it can be viewed on GitHub.

    python3 tools/export_results.py

Copies the plots and videos of the runs in tools/make_results_page.py ROWS to results/<run>/, makes a small GIF preview of
each video (GitHub shows GIFs inline in Markdown, but does not play videos embedded from the repository), and writes
results/README.md (the gallery GitHub shows) and results/index.html (the same, with playable videos, for a local copy).
"""
import importlib.util
import os
import shutil
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "rotorpy", "examples", "plots")
OUT = os.path.join(HERE, "..", "results")
spec = importlib.util.spec_from_file_location("page", os.path.join(HERE, "make_results_page.py"))
page = importlib.util.module_from_spec(spec)
spec.loader.exec_module(page)                 # also rebuilds plots/index.html
ROWS, IMAGES, FW_IMAGES = page.ROWS, page.IMAGES, page.FW_IMAGES
SHOWN = ["Gammas.png", "Gamma_Dots.png", "trajectories_2d_with_desired.jpg"]   # in README; all IMAGES are copied

os.makedirs(OUT, exist_ok=True)
md = ["# Results: rotorpy vs Isaac Sim (quadrotor), and the fixed-wing variant",
      "",
      "Seed 0, Crazyflie quadrotors; fixed-wing = Aerosonde UAV. **In every pair, gamma and gamma_dot are identical in rotorpy and "
      "Isaac** (max difference 0); positions agree within 2-3 cm. Details, all numbers and the 16-run March batch: "
      "[PORTING.md](../PORTING.md).",
      "",
      "The animations are previews (click for the full MP4): top view of the vehicles on their paths (dashed) and gamma with a "
      "time cursor, 2x real time. Fixed-wing positions are shown in mission units (the aircraft fly a copy scaled up in size and "
      "time, see PORTING.md). Download the folder and open `index.html` for the full-size page with playable videos.",
      ""]
for title, r, i, fw in ROWS:
    cols = [(n, d) for n, d in (("rotorpy", r), ("Isaac Sim, quadrotor", i), ("Isaac Sim, fixed-wing", fw)) if d]
    for _, d in cols:
        os.makedirs(os.path.join(OUT, d), exist_ok=True)
        for f in IMAGES + FW_IMAGES + ["animation.mp4", "config.json"]:
            if os.path.exists(os.path.join(SRC, d, f)):
                shutil.copy2(os.path.join(SRC, d, f), os.path.join(OUT, d, f))
        gif = os.path.join(OUT, d, "preview.gif")
        if not os.path.exists(gif):
            subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", os.path.join(SRC, d, "animation.mp4"), "-vf",
                            "fps=8,scale=480:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=64[p];[b][p]paletteuse",
                            gif], check=True)
    md += [f"## {title}", "", "| | " + " | ".join(f"{n}<br><sub>{d}</sub>" for n, d in cols) + " |",
           "|---|" + "---|" * len(cols),
           "| animation | " + " | ".join(f"[![animation]({d}/preview.gif)]({d}/animation.mp4)" for _, d in cols) + " |"]
    for im in SHOWN + (FW_IMAGES if fw else []):
        cells = [f"[![{im}]({d}/{im})]({d}/{im})" if os.path.exists(os.path.join(OUT, d, im)) else "-" for _, d in cols]
        md.append(f"| {im.split('.')[0]} | " + " | ".join(cells) + " |")
    md.append("")
open(os.path.join(OUT, "README.md"), "w").write("\n".join(md) + "\n")
shutil.copy2(os.path.join(SRC, "index.html"), os.path.join(OUT, "index.html"))
size = sum(os.path.getsize(os.path.join(dp, f)) for dp, _, fs in os.walk(OUT) for f in fs)
print(f"{OUT}: {size / 1e6:.1f} MB")
