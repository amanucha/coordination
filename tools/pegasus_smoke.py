"""ISAAC PORT: smoke test for the Pegasus Simulator (v4.5.1) Iris + its NonlinearController in pip Isaac Sim 4.5.

    ~/isaacsim-env/bin/python -u tools/pegasus_smoke.py

Loads Pegasus as a Kit extension from ~/PegasusSimulator/extensions (no setup.py, no .kit patching),
spawns one Iris, asks it to hold (0, 0, 1) and then step to (1, 0, 1.5), and prints what PhysX reports.
"""
import os
import sys

from isaacsim import SimulationApp

app = SimulationApp({"headless": True, "extra_args": ["--/rtx/verifyDriverVersion/enabled=false"]})

PEGASUS = os.path.expanduser("~/PegasusSimulator")
import omni.kit.app  # noqa: E402

mgr = omni.kit.app.get_app().get_extension_manager()
mgr.add_path(os.path.join(PEGASUS, "extensions"))
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

for ext in ("omni.isaac.dynamic_control", "pegasus.simulator"):
    ok = enable_extension(ext)
    print(f">>> enable_extension({ext}) -> {ok}", flush=True)
app.update()

import numpy as np  # noqa: E402
from omni.isaac.core.world import World  # noqa: E402
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface  # noqa: E402
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig  # noqa: E402
from pegasus.simulator.params import ROBOTS  # noqa: E402

sys.path.insert(0, os.path.join(PEGASUS, "examples", "utils"))
from nonlinear_controller import NonlinearController  # noqa: E402


class ReferenceNonlinearController(NonlinearController):
    """Pegasus's NonlinearController, unchanged. The reference is given as a one-row 'trajectory'."""

    def set_reference(self, p, v, a, j, yaw, yaw_rate):
        self.trajectory = np.array([[0.0, *p, *v, *a, *j, yaw, yaw_rate]])
        self.max_index = 1
        self.index = 0


pg = PegasusInterface()
pg.set_world_settings(physics_dt=1.0 / 500.0, rendering_dt=0.05)
pg._world = World(**pg._world_settings)
world = pg.world
ctrl = ReferenceNonlinearController()
ctrl.set_reference([0, 0, 1], [0, 0, 0], [0, 0, 0], [0, 0, 0], 0.0, 0.0)
cfg = MultirotorConfig()
cfg.backends = [ctrl]
veh = Multirotor("/World/quadrotor0", ROBOTS['Iris'], 0, [0.0, 0.0, 1.0], [0.0, 0.0, 0.0, 1.0], config=cfg)
world.reset()
import omni.timeline  # noqa: E402

omni.timeline.get_timeline_interface().play()

from isaacsim.core.prims import RigidPrim  # noqa: E402

body = RigidPrim("/World/quadrotor0/body")
print(f">>> Iris body mass from USD/PhysX: {np.asarray(body.get_masses())} kg; controller assumes m = {ctrl.m}", flush=True)
for n in range(int(6.0 / 0.002)):
    if n == int(3.0 / 0.002):
        ctrl.set_reference([1, 0, 1.5], [0, 0, 0], [0, 0, 0], [0, 0, 0], 0.0, 0.0)
    world.step(render=False)
    if n % 500 == 499:
        s = veh.state
        print(f">>> t={(n + 1) * 0.002:4.1f}s p={np.round(s.position, 3)} v={np.round(s.linear_velocity, 3)} "
              f"rotors={np.round(ctrl.input_ref, 0)}", flush=True)
app.close()
