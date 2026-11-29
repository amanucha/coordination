"""
Isaac-native variant: Pegasus Simulator (v4.5.1) multirotors, flown by Pegasus's own NonlinearController.

ISAAC PORT, VARIANT (not the faithful port). Here BOTH the vehicle model and the low-level controller are
Pegasus's, not rotorpy's:
  * Vehicle: Pegasus `Multirotor` with the 3DR Iris USD (`ROBOTS['Iris']`). It is a PhysX articulation (body + 4 rotors).
    Pegasus applies thrust k*w^2 at each rotor, a yaw moment and linear drag at every physics step.
  * Controller: Pegasus `examples/utils/nonlinear_controller.py` NonlinearController (geometric tracking with an
    integral term), with its own default gains and mass. It runs at every physics step, inside Pegasus's callbacks.
  * The coordination MPC, the trajectories and the loop are unchanged. The only input from the loop is the reference
    (rotorpy flat output at the drone's current gamma), held for one tick like the SE3 command in the original.
Results are NOT directly comparable with rotorpy (different vehicle and controller).

The Pegasus code is used unmodified, from ~/PegasusSimulator (git tag v4.5.1), loaded as a Kit extension.
"""
import os
import sys

import numpy as np

PEGASUS_ROOT = os.environ.get("PEGASUS_ROOT", os.path.expanduser("~/PegasusSimulator"))


def _load_pegasus():
    import omni.kit.app
    from isaacsim.core.utils.extensions import enable_extension
    mgr = omni.kit.app.get_app().get_extension_manager()
    mgr.add_path(os.path.join(PEGASUS_ROOT, "extensions"))
    for ext in ("omni.isaac.dynamic_control", "pegasus.simulator"):
        if not enable_extension(ext):
            raise RuntimeError(f"could not enable Isaac extension {ext} (PEGASUS_ROOT={PEGASUS_ROOT})")
    omni.kit.app.get_app().update()
    utils = os.path.join(PEGASUS_ROOT, "examples", "utils")
    if utils not in sys.path:
        sys.path.insert(0, utils)


class PegasusFleet(object):
    """N Pegasus Iris multirotors in one Isaac Sim stage. A SimulationApp must already be running."""

    def __init__(self, initial_states, t_step, physics_dt=1.0 / 500.0, gui=False, floor=True, environment=None):
        _load_pegasus()
        import omni.timeline
        import omni.usd
        from isaacsim.core.api.objects import FixedCuboid
        from isaacsim.core.prims import RigidPrim, SingleArticulation
        from omni.isaac.core.world import World
        from pxr import UsdLux
        from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
        from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig
        from pegasus.simulator.params import ROBOTS
        from nonlinear_controller import NonlinearController

        class ReferenceNonlinearController(NonlinearController):
            """Pegasus's NonlinearController, unchanged. The reference is given to it as a one-row 'trajectory'
            (its CSV format: t, p, v, a, j, yaw, yaw_rate), so its own update() runs exactly as written."""

            def set_reference(self, p, v, a, j, yaw, yaw_rate):
                self.trajectory = np.array([[0.0, *p, *v, *a, *j, yaw, yaw_rate]], dtype=float)
                self.max_index = 1
                self.index = 0

        self.n = len(initial_states)
        self.t_step = t_step
        self.substeps = int(round(t_step / physics_dt))
        if abs(self.substeps * physics_dt - t_step) > 1e-9:
            raise ValueError(f"t_step={t_step} is not a whole multiple of physics_dt={physics_dt}")
        self.gui = gui

        self.pg = PegasusInterface()
        self.pg.set_world_settings(physics_dt=physics_dt, rendering_dt=t_step)
        self.pg._world = World(**self.pg._world_settings)
        self.world = self.pg.world
        stage = omni.usd.get_context().get_stage()
        UsdLux.DistantLight.Define(stage, "/World/sun").CreateIntensityAttr(1500)
        UsdLux.DomeLight.Define(stage, "/World/sky").CreateIntensityAttr(400)
        if environment not in (None, "", "none"):
            from rotorpy.isaac_envs.city import build_environment
            build_environment(environment, stage, keep_clear=[(float(np.ravel(s['x'])[0]), float(np.ravel(s['x'])[1]), 1.5)
                                                              for s in initial_states])
        elif floor:
            self.world.scene.add(FixedCuboid(prim_path="/World/floor", name="floor", position=np.array([0, 0, -0.55]),
                                             scale=np.array([200.0, 200.0, 0.1]), color=np.array([0.5, 0.52, 0.55])))

        self.ctrls, self.vehicles, self.paths = [], [], []
        for i, s in enumerate(initial_states):
            ctrl = ReferenceNonlinearController()
            p0 = np.asarray(s['x'], dtype=float).ravel()
            ctrl.set_reference(p0, np.zeros(3), np.zeros(3), np.zeros(3), 0.0, 0.0)
            cfg = MultirotorConfig()
            cfg.backends = [ctrl]
            path = f"/World/quadrotor{i}"
            veh = Multirotor(path, ROBOTS['Iris'], i, p0.tolist(), np.asarray(s['q'], dtype=float).ravel().tolist(),
                             config=cfg)
            self.ctrls.append(ctrl)
            self.vehicles.append(veh)
            self.paths.append(path)
        self.world.reset()
        omni.timeline.get_timeline_interface().play()

        # Start with the same initial velocity as the original (on the path, at path speed).
        self.arts = [SingleArticulation(p) for p in self.paths]
        for art in self.arts:
            art.initialize()
        for art, s in zip(self.arts, initial_states):
            art.set_linear_velocity(np.asarray(s['v'], dtype=float).ravel())
            art.set_angular_velocity(np.zeros(3))
        bodies = [RigidPrim(f"{p}/*") for p in self.paths]
        self.total_mass = [float(np.sum(np.asarray(b.get_masses()))) for b in bodies]
        self.body_mass = [float(np.asarray(RigidPrim(f"{p}/body").get_masses())[0]) for p in self.paths]
        print(f"[PegasusFleet] {self.n} x Iris; PhysX mass body {self.body_mass[0]:.3f} kg, total (body+rotors) "
              f"{self.total_mass[0]:.3f} kg; NonlinearController assumes m = {self.ctrls[0].m} kg; "
              f"physics_dt {physics_dt}", flush=True)
        if gui:
            from isaacsim.core.utils.viewports import set_camera_view
            P = np.array([np.asarray(s['x'], dtype=float).ravel() for s in initial_states])
            c = P.mean(axis=0)
            spread = max(1.0, float(np.max(np.linalg.norm(P - c, axis=1))))
            set_camera_view(eye=c + np.array([0.0, -1.6 * spread - 2, 0.4 * spread + 0.8]), target=c + np.array([0.0, 3.0 * spread, 0.6]))
            for _ in range(3):
                self.world.render()

    def keep_window_open(self):
        import omni.kit.app
        app = omni.kit.app.get_app()
        while app.is_running():
            self.world.render()

    def _state(self, i, wind):
        s = self.vehicles[i].state
        return {'x': np.array(s.position, dtype=float), 'v': np.array(s.linear_velocity, dtype=float),
                'q': np.array(s.attitude, dtype=float),                 # [qx, qy, qz, qw], same order as rotorpy
                'w': np.array(s.angular_velocity, dtype=float),          # body frame (FLU), like rotorpy
                'wind': np.asarray(wind, dtype=float).copy(),
                'rotor_speeds': np.array(self.ctrls[i].input_ref, dtype=float)}

    def step(self, states, flats, t_step):
        """Hold each drone's reference (rotorpy flat output) for t_step and simulate. Returns the new state dicts.
        Wind is not modelled by Pegasus here; the 'wind' field is passed through unchanged."""
        if abs(t_step - self.t_step) > 1e-12:
            raise ValueError(f"fleet was built for t_step={self.t_step}, got {t_step}")
        for i in range(self.n):
            f = flats[i]
            self.ctrls[i].set_reference(np.ravel(f['x']), np.ravel(f['x_dot']), np.ravel(f['x_ddot']),
                                        np.ravel(f['x_dddot']), float(np.ravel(f['yaw'])[0]),
                                        float(np.ravel(f['yaw_dot'])[0]))
        t0 = self.world.current_time
        for _ in range(self.substeps):
            self.world.step(render=False)          # Pegasus applies rotor forces + runs the controller in its callbacks
        if self.gui:
            self.world.render()
        if abs(self.world.current_time - t0 - t_step) > 1e-6:
            raise RuntimeError(f"physics advanced {self.world.current_time - t0:.6f} s instead of {t_step} s")
        return [self._state(i, states[i]['wind']) for i in range(self.n)]
