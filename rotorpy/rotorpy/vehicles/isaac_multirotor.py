"""
Isaac Sim (PhysX) replacement for rotorpy's Multirotor simulator.

ISAAC PORT: this is the only part of the pipeline that differs from rotorpy_coordination.

What is the same as rotorpy's Multirotor.step(state, control, t_step):
  * Input/output: the same state dict {'x', 'v', 'q' [i,j,k,w], 'w' (body rates), 'wind', 'rotor_speeds'}.
  * The control is held for t_step (zero-order hold), as in rotorpy.
  * The commanded motor speeds come from rotorpy's own Multirotor.get_cmd_motor_speeds(), clipped to
    [rotor_speed_min, rotor_speed_max] like rotorpy.
  * Rotor speeds follow rotorpy's first-order motor model (tau_m), solved exactly over each physics sub-step.
  * Forces and moments come from rotorpy's own Multirotor.compute_body_wrench() (thrust, yaw moment, parasitic
    drag, rotor drag, flapping), with the same airspeed definition (v - wind in the body frame).
  * The motor-speed noise (motor_noise_std) is added after each step, like rotorpy.

What is different (the simulator itself):
  * PhysX integrates the rigid-body motion (gravity, the wrench, the rotation), not scipy's RK45.
  * The wrench is computed again at every physics sub-step (physics_dt), from the PhysX state at that moment.
  * PhysX steps all drones together, so the fleet steps all of them in one call (see step()).
"""
import numpy as np
from scipy.spatial.transform import Rotation

from rotorpy.vehicles.multirotor import Multirotor


class IsaacMultirotorFleet(object):
    """
    N multirotors simulated as PhysX rigid bodies in one Isaac Sim stage.

    A SimulationApp must already be running before this class is constructed.
    """

    def __init__(self, quad_params, initial_states, t_step, physics_dt=0.001, gui=False,
                 root_path="/World/drones", floor=True, gyroscopic_correction=True, visual_scale=None,
                 colors=None, environment=None):
        from isaacsim.core.api import World
        from isaacsim.core.api.objects import FixedCuboid
        from isaacsim.core.prims import RigidPrim
        import omni.usd
        from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade

        self.n = len(initial_states)
        self.quad_params = quad_params
        # rotorpy's own vehicle model, used ONLY for its parameters and its force functions
        # (get_cmd_motor_speeds, compute_body_wrench). Its step() integrator is never called.
        self.model = Multirotor(quad_params)
        self.t_step = t_step
        self.substeps = int(round(t_step / physics_dt))
        if abs(self.substeps * physics_dt - t_step) > 1e-9:
            raise ValueError(f"t_step={t_step} is not a whole multiple of physics_dt={physics_dt}")
        self.physics_dt = physics_dt
        self.gui = gui
        self.gyroscopic_correction = gyroscopic_correction
        self.inertia = self.model.inertia
        self.motor_alpha = np.exp(-physics_dt / self.model.tau_m)   # exact solution of rotorpy's motor ODE

        old = World.instance()
        if old is not None:
            # a second run in the same process (run_simulations_isaac.py): start from a fresh, empty stage
            old.stop()
            old.clear_instance()
            omni.usd.get_context().new_stage()
        self.world = World(physics_dt=physics_dt, rendering_dt=t_step, stage_units_in_meters=1.0)
        self.world.get_physics_context().set_gravity(-self.model.g)
        stage = omni.usd.get_context().get_stage()
        self.stage = stage
        UsdLux.DistantLight.Define(stage, "/World/sun").CreateIntensityAttr(1500)
        UsdLux.DomeLight.Define(stage, "/World/sky").CreateIntensityAttr(400)
        if environment not in (None, "", "none"):
            # static scenery (ISAAC PORT): keep 1.5 m around every start position clear of buildings
            from rotorpy.isaac_envs.city import build_environment
            build_environment(environment, stage, keep_clear=[(float(np.ravel(s['x'])[0]), float(np.ravel(s['x'])[1]), 1.5)
                                                              for s in initial_states])
        elif floor:
            self.world.scene.add(FixedCuboid(prim_path="/World/floor", name="floor",
                                             position=np.array([0, 0, -0.55]), scale=np.array([200.0, 200.0, 0.1]),
                                             color=np.array([0.5, 0.52, 0.55])))

        if colors is None:
            colors = [(0.12, 0.47, 0.71), (1.0, 0.5, 0.05), (0.17, 0.63, 0.17), (0.84, 0.15, 0.16),
                      (0.58, 0.40, 0.74), (0.55, 0.34, 0.29), (0.89, 0.47, 0.76), (0.5, 0.5, 0.5),
                      (0.74, 0.74, 0.13), (0.09, 0.75, 0.81)]                     # matplotlib tab10

        def material(path, rgb):
            mat = UsdShade.Material.Define(stage, path)
            sh = UsdShade.Shader.Define(stage, path + "/shader")
            sh.CreateIdAttr("UsdPreviewSurface")
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
            mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
            return mat

        paths = []
        arm = np.linalg.norm(quad_params['rotor_pos']['r1'])
        if visual_scale is None:
            visual_scale = max(1.0, 0.17 / arm)     # draw small drones (Crazyflie) as big as a Hummingbird; visual only
        for i in range(self.n):
            path = f"{root_path}/drone_{i}"
            paths.append(path)
            prim = UsdGeom.Xform.Define(stage, path).GetPrim()
            UsdPhysics.RigidBodyAPI.Apply(prim)
            mass_api = UsdPhysics.MassAPI.Apply(prim)
            mass_api.CreateMassAttr(quad_params['mass'])
            if abs(quad_params['Ixy']) + abs(quad_params['Ixz']) + abs(quad_params['Iyz']) > 0:
                raise NotImplementedError("non-diagonal inertia is not supported by this port yet")
            mass_api.CreateDiagonalInertiaAttr(Gf.Vec3f(quad_params['Ixx'], quad_params['Iyy'], quad_params['Izz']))
            mass_api.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0))
            mass_api.CreatePrincipalAxesAttr(Gf.Quatf(1, 0, 0, 0))
            px = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
            px.CreateLinearDampingAttr(0.0)                 # no hidden damping: drag comes from rotorpy's model
            px.CreateAngularDampingAttr(0.0)
            px.CreateMaxAngularVelocityAttr(1.0e7)
            px.CreateMaxLinearVelocityAttr(1.0e7)
            px.CreateSleepThresholdAttr(0.0)                # never put a drone to sleep
            px.CreateStabilizationThresholdAttr(0.0)
            px.CreateEnableGyroscopicForcesAttr(False)      # the gyroscopic term is added explicitly (see step)
            # Visual only: no collision shapes, no effect on the physics (mass/inertia are set above).
            col = material(f"/World/Looks/drone_{i}", colors[i % len(colors)])
            s = visual_scale
            body = UsdGeom.Cube.Define(stage, path + "/body")
            body.CreateSizeAttr(1.0)
            body.AddScaleOp().Set(Gf.Vec3f(0.9 * arm * s, 0.9 * arm * s, 0.28 * arm * s))
            UsdShade.MaterialBindingAPI.Apply(body.GetPrim()).Bind(col)
            for k, key in enumerate(quad_params['rotor_pos']):
                r = np.asarray(quad_params['rotor_pos'][key]) * s
                disc = UsdGeom.Cylinder.Define(stage, f"{path}/rotor{k}")
                disc.CreateRadiusAttr(0.5 * arm * s)
                disc.CreateHeightAttr(0.05 * arm * s)
                disc.CreateAxisAttr("Z")
                disc.AddTranslateOp().Set(Gf.Vec3d(float(r[0]), float(r[1]), 0.15 * arm * s))
                UsdShade.MaterialBindingAPI.Apply(disc.GetPrim()).Bind(col)

        self.drones = self.world.scene.add(RigidPrim(prim_paths_expr=paths, name="drones"))
        self.world.reset()
        self.rotor_speeds = np.zeros((self.n, self.model.num_rotors))
        self._set_states(initial_states)
        self._last_out = None
        if gui:
            from isaacsim.core.utils.viewports import set_camera_view
            p0 = np.array([np.asarray(s['x'], dtype=float).ravel() for s in initial_states])
            c = p0.mean(axis=0)
            spread = max(1.0, float(np.max(np.linalg.norm(p0 - c, axis=1))))
            set_camera_view(eye=c + np.array([0.0, -1.6 * spread - 2, 0.4 * spread + 0.8]), target=c + np.array([0.0, 3.0 * spread, 0.6]))
            for _ in range(3):
                self.world.render()

    def keep_window_open(self):
        """GUI only: keep rendering until the user closes the Isaac Sim window."""
        from isaacsim import SimulationApp  # noqa: F401  (the app is already running)
        import omni.kit.app
        app = omni.kit.app.get_app()
        while app.is_running():
            self.world.render()

    # ------------------------------------------------------------------ helpers
    def _set_states(self, states):
        pos = np.array([np.asarray(s['x'], dtype=float).ravel() for s in states])
        q_xyzw = np.array([np.asarray(s['q'], dtype=float).ravel() for s in states])
        q_wxyz = np.hstack([q_xyzw[:, 3:4], q_xyzw[:, :3]])
        v = np.array([np.asarray(s['v'], dtype=float).ravel() for s in states])
        w_world = np.array([Rotation.from_quat(q_xyzw[i]).apply(np.asarray(states[i]['w'], dtype=float).ravel())
                            for i in range(self.n)])
        self.drones.set_world_poses(positions=pos, orientations=q_wxyz)
        self.drones.set_velocities(np.hstack([v, w_world]))
        for i, s in enumerate(states):
            self.rotor_speeds[i] = np.asarray(s['rotor_speeds'], dtype=float).ravel()

    def _read(self):
        pos, q_wxyz = self.drones.get_world_poses()
        vel = self.drones.get_velocities()
        pos, q_wxyz, vel = np.asarray(pos, dtype=float), np.asarray(q_wxyz, dtype=float), np.asarray(vel, dtype=float)
        q_xyzw = np.hstack([q_wxyz[:, 1:], q_wxyz[:, :1]])
        rot = Rotation.from_quat(q_xyzw)
        w_body = rot.inv().apply(vel[:, 3:])
        return pos, vel[:, :3], q_xyzw, w_body, rot

    # ------------------------------------------------------------------ main API
    def step(self, states, controls, t_step):
        """
        Same contract as calling rotorpy's Multirotor.step(states[i], controls[i], t_step) for every drone i,
        but all drones move together in PhysX. Returns the list of new state dicts.
        """
        if abs(t_step - self.t_step) > 1e-12:
            raise ValueError(f"fleet was built for t_step={self.t_step}, got {t_step}")
        if self._last_out is not None:
            # PhysX keeps its own state. The states passed in must be the ones returned last time.
            # 'wind' may be changed by the caller (rotorpy's wind models do that); it is read from the input.
            for i in range(self.n):
                for key in ('x', 'v', 'q', 'w', 'rotor_speeds'):
                    if not np.allclose(states[i][key], self._last_out[i][key], atol=1e-9):
                        raise RuntimeError(f"drone {i}: state['{key}'] differs from the state Isaac returned last step")
        winds = [np.asarray(s['wind'], dtype=float).ravel() for s in states]
        cmd = np.array([np.clip(self.model.get_cmd_motor_speeds(states[i], controls[i]),
                                self.model.rotor_speed_min, self.model.rotor_speed_max) for i in range(self.n)])

        t_start = self.world.current_time
        for k in range(self.substeps):
            pos, v, q, w_body, rot = self._read()
            R = rot.as_matrix()
            forces = np.zeros((self.n, 3))
            torques = np.zeros((self.n, 3))
            for i in range(self.n):
                airspeed_b = R[i].T @ (v[i] - winds[i])
                FtotB, MtotB = self.model.compute_body_wrench(w_body[i], self.rotor_speeds[i], airspeed_b)
                if self.gyroscopic_correction:
                    # rotorpy: w_dot = I^-1 (M - w x I w). PhysX gyroscopic forces are disabled above, and the
                    # same term is applied here as an extra body moment so the equations match.
                    MtotB = MtotB - np.cross(w_body[i], self.inertia @ w_body[i])
                forces[i] = R[i] @ FtotB
                torques[i] = R[i] @ MtotB
            self.drones.apply_forces_and_torques_at_pos(forces=forces, torques=torques, is_global=True)
            # Physics only. NOTE: world.step(render=True) must NOT be used: it calls app.update(), which advances
            # physics by another rendering_dt/physics_dt steps without the rotor forces (the drones fall).
            self.world.step(render=False)
            # motor lag over this sub-step (exact for a constant command)
            self.rotor_speeds = cmd + (self.rotor_speeds - cmd) * self.motor_alpha
        if self.gui:
            self.world.render()     # draws the frame; SimulationContext.render() turns physics off while it updates the app
        advanced = self.world.current_time - t_start
        if abs(advanced - t_step) > 1e-6:
            raise RuntimeError(f"physics advanced {advanced:.6f} s in one step instead of {t_step} s")

        pos, v, q, w_body, _ = self._read()
        # rotorpy adds measurement noise to the motor speeds after each step (and it carries into the next step)
        self.rotor_speeds = self.rotor_speeds + np.random.normal(scale=np.abs(self.model.motor_noise),
                                                                 size=self.rotor_speeds.shape)
        out = []
        for i in range(self.n):
            out.append({'x': pos[i].copy(), 'v': v[i].copy(), 'q': q[i] / np.linalg.norm(q[i]), 'w': w_body[i].copy(),
                        'wind': winds[i].copy(), 'rotor_speeds': self.rotor_speeds[i].copy()})
        self._last_out = out
        return out
