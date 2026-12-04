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
        self._setup_recorder()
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

    # ------------------------------------------------------------------ video recording (optional, visual only)
    def _setup_recorder(self):
        """If the environment variable ISAAC_RECORD_DIR is set, save the rendered viewport image after every tick
        (PNG frames, 1 frame per t_step) with a camera that follows the drones. Visual only: no effect on the physics.
        In GUI mode this is the GUI viewport itself; headless, an offscreen render product of the same camera."""
        import os
        self._rec_dir = os.environ.get("ISAAC_RECORD_DIR")
        if not self._rec_dir:
            return
        import omni.replicator.core as rep
        os.makedirs(self._rec_dir, exist_ok=True)
        self._rec_frame = 0
        self._cam_c = None
        self._cam_r = None
        res = (1280, 720)
        if self.gui:
            from omni.kit.viewport.utility import get_active_viewport
            vp = get_active_viewport()
            vp.resolution = res
            rp = vp.render_product_path
            self._cam_path = vp.camera_path.pathString
        else:
            self._cam_path = "/OmniverseKit_Persp"
            rp = rep.create.render_product(self._cam_path, res)
        self._rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        self._rgb.attach([rp])
        self._setup_video_look()
        self._move_camera(snap=True)
        for _ in range(3):
            self.world.render()

    def _setup_video_look(self):
        """Recording only (visual, no physics): softer light, a dark ground with a 1 m grid, and a trail per drone."""
        import omni.usd
        from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdShade, Vt
        stage = omni.usd.get_context().get_stage()
        UsdLux.DistantLight(stage.GetPrimAtPath("/World/sun")).GetIntensityAttr().Set(700.0)
        UsdLux.DomeLight(stage.GetPrimAtPath("/World/sky")).GetIntensityAttr().Set(180.0)

        def material(path, rgb, emissive=False):
            mat = UsdShade.Material.Define(stage, path)
            sh = UsdShade.Shader.Define(stage, path + "/shader")
            sh.CreateIdAttr("UsdPreviewSurface")
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
            if emissive:
                sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
            mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
            return mat
        ground = UsdGeom.Cube.Define(stage, "/World/video/ground")
        ground.CreateSizeAttr(1.0)
        ground.AddTranslateOp().Set(Gf.Vec3d(25.0, 0.0, -0.497))      # just above the floor's top (-0.5)
        ground.AddScaleOp().Set(Gf.Vec3f(200.0, 200.0, 0.002))
        UsdShade.MaterialBindingAPI.Apply(ground.GetPrim()).Bind(material("/World/video/ground_mat", (0.16, 0.17, 0.19)))
        pts, counts = [], []
        for x in range(-75, 126):
            pts += [Gf.Vec3f(x, -100, -0.493), Gf.Vec3f(x, 100, -0.493)]
            counts.append(2)
        for y in range(-100, 101):
            pts += [Gf.Vec3f(-75, y, -0.493), Gf.Vec3f(125, y, -0.493)]
            counts.append(2)
        grid = UsdGeom.BasisCurves.Define(stage, "/World/video/grid")
        grid.CreateTypeAttr("linear")
        grid.CreatePointsAttr(Vt.Vec3fArray(pts))
        grid.CreateCurveVertexCountsAttr(Vt.IntArray(counts))
        grid.CreateWidthsAttr(Vt.FloatArray([0.02] * len(pts)))
        grid.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(-75, -100, -0.5), Gf.Vec3f(125, 100, -0.48)]))
        UsdShade.MaterialBindingAPI.Apply(grid.GetPrim()).Bind(material("/World/video/grid_mat", (0.35, 0.37, 0.40)))
        colors = [(0.12, 0.47, 0.71), (1.0, 0.5, 0.05), (0.17, 0.63, 0.17), (0.84, 0.15, 0.16),
                  (0.58, 0.40, 0.74), (0.55, 0.34, 0.29), (0.89, 0.47, 0.76), (0.5, 0.5, 0.5),
                  (0.74, 0.74, 0.13), (0.09, 0.75, 0.81)]                    # same as the drones (tab10)
        # Trails as "breadcrumbs": small glowing spheres that are MOVED (xform), one dropped every 5 ticks, 60 per drone
        # (15 s). Curves whose points change during the run are not picked up by Isaac 4.5's renderer (tested 2026-12-04).
        self._crumb_ops, self._crumb_k, self._crumb_tick = [], [0] * self.n, 0
        far = Gf.Vec3d(0, 0, -100)                                   # unused crumbs wait below the ground
        for i in range(self.n):
            mat = material(f"/World/video/trail_mat_{i}", colors[i % 10], True)
            ops = []
            for k in range(60):
                sp = UsdGeom.Sphere.Define(stage, f"/World/video/trail_{i}/c{k}")
                sp.CreateRadiusAttr(0.035)
                op = sp.AddTranslateOp()
                op.Set(far)
                UsdShade.MaterialBindingAPI.Apply(sp.GetPrim()).Bind(mat)
                ops.append(op)
            self._crumb_ops.append(ops)

    def _update_trails(self, pos):
        from pxr import Gf
        self._crumb_tick += 1
        if self._crumb_tick % 5:
            return
        for i in range(self.n):
            k = self._crumb_k[i] % 60
            self._crumb_ops[i][k].Set(Gf.Vec3d(*[float(v) for v in pos[i]]))
            self._crumb_k[i] += 1

    def _move_camera(self, snap=False):
        from isaacsim.core.utils.viewports import set_camera_view
        pos, _, _, _, _ = self._read()
        c = pos.mean(axis=0)
        r = max(1.5, float(np.max(np.linalg.norm(pos - c, axis=1))))
        if snap or self._cam_c is None:
            self._cam_c, self._cam_r = c, r
        else:                                   # smooth follow (no jitter)
            self._cam_c = self._cam_c + 0.05 * (c - self._cam_c)
            self._cam_r = self._cam_r + (0.1 if r > self._cam_r else 0.02) * (r - self._cam_r)   # zoom out fast, in slowly
        d = 1.45 * self._cam_r + 1.5
        eye = self._cam_c + np.array([-0.45 * d, -0.85 * d, 0.85 * d])
        set_camera_view(eye=eye, target=self._cam_c, camera_prim_path=self._cam_path)

    def _record_frame(self):
        from PIL import Image
        self._update_trails(self._read()[0])
        self._move_camera()
        if not self.gui:
            self.world.render()
        data = self._rgb.get_data()
        if data is None or getattr(data, "size", 0) == 0:
            return
        Image.fromarray(np.asarray(data)[:, :, :3]).save(f"{self._rec_dir}/frame_{self._rec_frame:05d}.png")
        self._rec_frame += 1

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
        if self._rec_dir:
            self._record_frame()    # visual only; world.render() does not advance physics (checked below)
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
