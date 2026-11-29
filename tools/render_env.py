"""ISAAC PORT: render pictures of an environment with the circles start positions, headless.

    ~/isaacsim-env/bin/python -u tools/render_env.py city [out_dir]

Saves <out_dir>/env_<name>_gui_view.png (the --gui camera) and env_<name>_aerial.png.
"""
import os
import sys

from isaacsim import SimulationApp

app = SimulationApp({"headless": True, "extra_args": ["--/rtx/verifyDriverVersion/enabled=false"]})

import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "rotorpy"))
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from isaacsim.sensors.camera import Camera  # noqa: E402
from rotorpy.trajectories.circular_traj import CircularTraj  # noqa: E402
from rotorpy.vehicles.crazyflie_params import quad_params  # noqa: E402
from rotorpy.vehicles.isaac_multirotor import IsaacMultirotorFleet  # noqa: E402

env = sys.argv[1] if len(sys.argv) > 1 else "city"
out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(REPO, "tools", "logs")
os.makedirs(out, exist_ok=True)
trajs = [CircularTraj(center=np.array([0, 0, 0]), radius=1 * (i * 1.2 + 1.5), z=1, freq=np.pi / 70) for i in range(3)]
starts = [{'x': t.update(g)['x'], 'v': t.update(g)['x_dot'], 'q': np.array([0, 0, 0, 1.0]), 'w': np.zeros(3),
           'wind': np.zeros(3), 'rotor_speeds': np.full(4, 1788.53)} for t, g in zip(trajs, [4.5, 6.0, 0.0])]
fleet = IsaacMultirotorFleet(quad_params, starts, 0.05, environment=env)

P = np.array([s['x'] for s in starts])
c = P.mean(axis=0)
spread = max(1.0, float(np.max(np.linalg.norm(P - c, axis=1))))
views = {"gui_view": (c + np.array([0.0, -1.6 * spread - 2, 0.4 * spread + 0.8]), c + np.array([0.0, 3.0 * spread, 0.6])),
         "aerial": (np.array([-38.0, -46.0, 42.0]), np.array([0.0, 0.0, 0.0]))}
if env.startswith("osm_"):
    views["aerial"] = (np.array([-190.0, -240.0, 210.0]), np.array([0.0, 20.0, 0.0]))
    views["street"] = (np.array([0.0, -22.0, 7.0]), np.array([0.0, 30.0, 25.0]))
cam = Camera(prim_path="/World/render_cam", resolution=(1280, 720))
cam.initialize()
from pxr import UsdGeom  # noqa: E402
_c = UsdGeom.Camera(fleet.world.stage.GetPrimAtPath("/World/render_cam"))
_c.GetFocalLengthAttr().Set(18.147)            # same lens as Isaac's default viewport camera
_c.GetHorizontalApertureAttr().Set(20.955)
_c.GetVerticalApertureAttr().Set(20.955 * 720 / 1280)
fleet.world.step(render=False)   # one 1 ms physics step so the drawn drones move to their PhysX poses
pos, *_ = fleet._read()
print(">>> drone positions (PhysX):", np.round(pos, 2).tolist(), "| gui camera target", np.round(c, 2).tolist(), flush=True)
for name, (eye, target) in views.items():
    set_camera_view(eye=eye, target=target, camera_prim_path="/World/render_cam")
    for _ in range(30):
        fleet.world.render()
    rgba = cam.get_rgba()
    path = os.path.join(out, f"env_{env}_{name}.png")
    Image.fromarray(rgba[:, :, :3].astype(np.uint8)).save(path)
    print(f">>> saved {path} (mean pixel {rgba[:, :, :3].mean():.1f})", flush=True)
app.close()
