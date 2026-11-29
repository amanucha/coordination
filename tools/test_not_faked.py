"""ISAAC PORT: prove that the Isaac run really uses PhysX (and not rotorpy's integrator or the reference).

    ~/isaacsim-env/bin/python -u tools/test_not_faked.py MODE [run_scenario args...]

MODE:
  no_rotorpy_step  rotorpy's Multirotor.step (and statedot) raise an error if called. The run must still complete.
  zero_gravity     after the fleet is built, PhysX gravity is set to 0 (the rotorpy force model is unchanged).
                   If the states come from PhysX, the drones must climb.
  heavy            the PhysX mass of every drone is set to 1.5x (the controller still assumes the real mass).
                   If the states come from PhysX, the drones must sag below the reference.
The test changes nothing on disk. It patches classes in memory and then runs examples/run_scenario.py.
"""
import os
import runpy
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EX = os.path.join(REPO, "rotorpy", "examples")
sys.path.insert(0, os.path.join(REPO, "rotorpy"))

mode = sys.argv[1]

# The patches are installed right after the script starts Isaac Sim (SimulationApp), because importing rotorpy
# (scipy) before that clashes with Isaac's bundled scipy. The script itself is unchanged.
import isaacsim  # noqa: E402

_OrigApp = isaacsim.SimulationApp


class PatchedApp(_OrigApp):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        install_patches()


isaacsim.SimulationApp = PatchedApp


def install_patches():
    import numpy as np
    import rotorpy.vehicles.multirotor as mr
    import rotorpy.vehicles.isaac_multirotor as im

    def banned(*a, **k):
        raise RuntimeError("rotorpy Multirotor.step/statedot was called during an Isaac run")

    mr.Multirotor.step = banned
    mr.Multirotor.statedot = banned
    orig_init = im.IsaacMultirotorFleet.__init__

    def patched_init(self, *a, **k):
        orig_init(self, *a, **k)
        if mode == "zero_gravity":
            self.world.get_physics_context().set_gravity(0.0)
            print(f"[test_not_faked] PhysX gravity set to {self.world.get_physics_context().get_gravity()}", flush=True)
        elif mode == "heavy":
            m = np.asarray(self.drones.get_masses(), dtype=float)
            self.drones.set_masses(1.5 * m)
            print(f"[test_not_faked] PhysX masses {m} -> {np.asarray(self.drones.get_masses())}", flush=True)

    im.IsaacMultirotorFleet.__init__ = patched_init
    import scipy, casadi
    print(f"[test_not_faked] mode={mode}: Multirotor.step is banned | numpy {np.__version__} {np.__file__} | "
          f"scipy {scipy.__version__} {scipy.__file__} | casadi {casadi.__version__}", flush=True)


sys.argv = [os.path.join(EX, "run_scenario.py")] + sys.argv[2:]
runpy.run_path(sys.argv[0], run_name="__main__")
