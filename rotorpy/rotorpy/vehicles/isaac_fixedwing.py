"""
ISAAC PORT, FIXED-WING VARIANT: Aerosonde fixed-wing UAVs simulated as PhysX rigid bodies in Isaac Sim.

NOT a faithful replacement of rotorpy's Multirotor: it is a different vehicle (see PORTING.md, "Fixed-wing
variant"). It keeps the step contract of IsaacMultirotorFleet so that the coordination script changes only in
the vehicle lines, and the MPC, the trajectories and the coordination logic are not touched.

Mission units vs. physical units (similarity scaling).
The scenarios are drone missions: metres-sized paths flown at 0.4-2 m/s. A fixed-wing needs 18-30 m/s and turn
radii of tens of metres. The aircraft therefore fly a geometrically similar copy of the mission, `scale` times
larger and `time_scale` times slower:   p_phys = scale * p_mission,   t_phys = time_scale * t_mission,
so v_phys = (scale / time_scale) * v_mission. The fleet takes and returns everything in MISSION units
(x / scale, v * time_scale / scale, body rates * time_scale), so the script, the MPC (whose costs use distances
between the ORIGINAL paths) and all the outputs see the original units. One mission tick (t_step) is
time_scale * t_step seconds of physics.

Per tick: the "control" dict from FixedWingReference holds the reference point and velocity (mission units).
Inside the tick, at every physics sub-step (1 kHz): reference propagated at constant velocity -> guidance
(course, altitude, airspeed) -> autopilot (surfaces, throttle) -> Aerosonde wrench -> PhysX.
"""
import numpy as np
from scipy.spatial.transform import Rotation

from rotorpy.vehicles.fixedwing_aerosonde import FixedWingModel, Autopilot, guidance


class IsaacFixedWingFleet(object):

    def __init__(self, initial_states, t_step, scale, time_scale, physics_dt=0.001, autopilot_dt=0.01, gui=False,
                 root_path="/World/aircraft", k_pos=0.15, colors=None):
        from isaacsim.core.api import World
        from isaacsim.core.api.objects import FixedCuboid
        from isaacsim.core.prims import RigidPrim
        import omni.usd
        from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade

        self.n = len(initial_states)
        self.model = FixedWingModel()
        p = self.model.p
        self.scale, self.time_scale = float(scale), float(time_scale)
        self.t_step = t_step
        self.t_phys = self.time_scale * t_step
        self.substeps = int(round(self.t_phys / physics_dt))
        if abs(self.substeps * physics_dt - self.t_phys) > 1e-9:
            raise ValueError(f"time_scale*t_step={self.t_phys} is not a whole multiple of physics_dt={physics_dt}")
        self.physics_dt, self.gui, self.k_pos = physics_dt, gui, k_pos
        self.ap_every = int(round(autopilot_dt / physics_dt))          # autopilot at 100 Hz, wrench at 1 kHz
        self.autopilots = [Autopilot(self.model, self.ap_every * physics_dt) for _ in range(self.n)]
        self.delta = np.zeros((self.n, 4))
        self.inertia = self.model.inertia

        self.world = World(physics_dt=physics_dt, rendering_dt=self.t_phys, stage_units_in_meters=1.0)
        self.world.get_physics_context().set_gravity(-self.model.g)
        stage = omni.usd.get_context().get_stage()
        UsdLux.DistantLight.Define(stage, "/World/sun").CreateIntensityAttr(1500)
        UsdLux.DomeLight.Define(stage, "/World/sky").CreateIntensityAttr(400)
        self.world.scene.add(FixedCuboid(prim_path="/World/floor", name="floor", position=np.array([0, 0, -0.55]),
                                         scale=np.array([4000.0, 4000.0, 0.1]), color=np.array([0.5, 0.52, 0.55])))
        if colors is None:
            colors = [(0.12, 0.47, 0.71), (1.0, 0.5, 0.05), (0.17, 0.63, 0.17), (0.84, 0.15, 0.16),
                      (0.58, 0.40, 0.74), (0.55, 0.34, 0.29), (0.89, 0.47, 0.76), (0.5, 0.5, 0.5)]

        def material(path, rgb):
            mat = UsdShade.Material.Define(stage, path)
            sh = UsdShade.Shader.Define(stage, path + "/shader")
            sh.CreateIdAttr("UsdPreviewSurface")
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
            mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
            return mat

        # full inertia (with Jxz) -> principal moments + principal axes, as PhysX wants them
        evals, evecs = np.linalg.eigh(self.inertia)
        if np.linalg.det(evecs) < 0:
            evecs[:, 2] *= -1
        qa = Rotation.from_matrix(evecs).as_quat()            # xyzw
        b, c = p['b'], p['c']
        paths = []
        for i in range(self.n):
            path = f"{root_path}/uav_{i}"
            paths.append(path)
            prim = UsdGeom.Xform.Define(stage, path).GetPrim()
            UsdPhysics.RigidBodyAPI.Apply(prim)
            mass_api = UsdPhysics.MassAPI.Apply(prim)
            mass_api.CreateMassAttr(self.model.mass)
            mass_api.CreateDiagonalInertiaAttr(Gf.Vec3f(*[float(e) for e in evals]))
            mass_api.CreatePrincipalAxesAttr(Gf.Quatf(float(qa[3]), float(qa[0]), float(qa[1]), float(qa[2])))
            mass_api.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0))
            px = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
            px.CreateLinearDampingAttr(0.0)
            px.CreateAngularDampingAttr(0.0)
            px.CreateMaxAngularVelocityAttr(1.0e7)
            px.CreateMaxLinearVelocityAttr(1.0e7)
            px.CreateSleepThresholdAttr(0.0)
            px.CreateStabilizationThresholdAttr(0.0)
            px.CreateEnableGyroscopicForcesAttr(False)        # w x Jw is added explicitly (full J incl. Jxz)
            col = material(f"/World/Looks/uav_{i}", colors[i % len(colors)])
            # visual only (no collision shapes): fuselage, wing, tailplane, fin
            for name, size, pos in (("fuselage", (1.8, 0.18, 0.18), (0.1, 0, 0)), ("wing", (c * 1.6, b, 0.04), (0.15, 0, 0.05)),
                                    ("tail", (0.25, 0.9, 0.03), (-0.75, 0, 0.05)), ("fin", (0.25, 0.03, 0.35), (-0.75, 0, 0.2))):
                g = UsdGeom.Cube.Define(stage, f"{path}/{name}")
                g.CreateSizeAttr(1.0)
                g.AddTranslateOp().Set(Gf.Vec3d(*pos))
                g.AddScaleOp().Set(Gf.Vec3f(*size))
                UsdShade.MaterialBindingAPI.Apply(g.GetPrim()).Bind(col)

        self.uavs = self.world.scene.add(RigidPrim(prim_paths_expr=paths, name="uavs"))
        self.world.reset()
        self._set_initial(initial_states)
        self.prop_speed = np.zeros(self.n)
        self.ap_tick = 0
        self._last_out = None
        self.log = []                                     # per tick: commands and surfaces (for the report)
        if gui:
            from isaacsim.core.utils.viewports import set_camera_view
            p0, _, _, _, _ = self._read()
            cpos = p0.mean(axis=0)
            spread = max(50.0, float(np.max(np.linalg.norm(p0 - cpos, axis=1))))
            set_camera_view(eye=cpos + np.array([0.0, -2.5 * spread, 1.2 * spread]), target=cpos)
            for _ in range(3):
                self.world.render()

    # ------------------------------------------------------------------ helpers
    def _set_initial(self, states):
        """Start each aircraft in trimmed level flight at its (scaled) start point, flying along the
        start direction of its path. A fixed-wing cannot start from the hover state the script builds."""
        p = self.model.p
        pos, quat, vel = [], [], []
        for s in states:
            x = self.scale * np.asarray(s['x'], dtype=float).ravel()
            v = (self.scale / self.time_scale) * np.asarray(s['v'], dtype=float).ravel()
            heading = np.arctan2(v[1], v[0]) if np.hypot(v[0], v[1]) > 1e-6 else 0.0
            Va = float(np.clip(np.hypot(v[0], v[1]), p['Va_min'], p['Va_max']))
            (alpha, _, _), _ = self.model.trim(Va)
            rot = Rotation.from_euler('ZY', [heading, -alpha])
            pos.append(x)
            quat.append(rot.as_quat())
            vel.append(Rotation.from_euler('Z', heading).apply([Va, 0.0, 0.0]))
        q = np.array(quat)
        self.uavs.set_world_poses(positions=np.array(pos), orientations=np.hstack([q[:, 3:4], q[:, :3]]))
        self.uavs.set_velocities(np.hstack([np.array(vel), np.zeros((self.n, 3))]))

    def _read(self):
        pos, q_wxyz = self.uavs.get_world_poses()
        vel = self.uavs.get_velocities()
        pos, q_wxyz, vel = np.asarray(pos, dtype=float), np.asarray(q_wxyz, dtype=float), np.asarray(vel, dtype=float)
        q_xyzw = np.hstack([q_wxyz[:, 1:], q_wxyz[:, :1]])
        rot = Rotation.from_quat(q_xyzw)
        w_body = rot.inv().apply(vel[:, 3:])
        return pos, vel[:, :3], q_xyzw, w_body, rot

    def keep_window_open(self):
        import omni.kit.app
        app = omni.kit.app.get_app()
        while app.is_running():
            self.world.render()

    # ------------------------------------------------------------------ main API
    def step(self, states, controls, t_step):
        """Advance all aircraft by one mission tick. states/controls/returned states are in mission units."""
        if abs(t_step - self.t_step) > 1e-12:
            raise ValueError(f"fleet was built for t_step={self.t_step}, got {t_step}")
        if self._last_out is not None:
            for i in range(self.n):
                for key in ('x', 'v', 'q', 'w'):
                    if not np.allclose(states[i][key], self._last_out[i][key], atol=1e-9):
                        raise RuntimeError(f"uav {i}: state['{key}'] differs from the state Isaac returned last step")
        p = self.model.p
        k, ts = self.scale, self.time_scale
        p_ref = np.array([k * np.asarray(c['p_ref'], dtype=float).ravel() for c in controls])
        v_ref = np.array([(k / ts) * np.asarray(c['v_ref'], dtype=float).ravel() for c in controls])
        t_start = self.world.current_time
        cmd_log = np.zeros((self.n, 3))
        for sub in range(self.substeps):
            pos, v, q, w_body, rot = self._read()
            R = rot.as_matrix()
            forces = np.zeros((self.n, 3))
            torques = np.zeros((self.n, 3))
            tau = sub * self.physics_dt
            for i in range(self.n):
                chi_c, h_c, Va_c = guidance(p_ref[i] + tau * v_ref[i], v_ref[i], pos[i], self.k_pos,
                                            p['Va_min'], p['Va_max'])
                if sub == 0:
                    cmd_log[i] = (chi_c, h_c, Va_c)
                v_rel_b = R[i].T @ v[i]                                   # no wind
                if self.ap_tick % self.ap_every == 0:                     # autopilot output held between its updates
                    self.delta[i] = self.autopilots[i].update(rot[i], w_body[i], v_rel_b, pos[i][2], v[i], chi_c, h_c, Va_c)
                delta = self.delta[i]
                F, M = self.model.wrench(v_rel_b, w_body[i], delta)
                M = M - np.cross(w_body[i], self.inertia @ w_body[i])     # gyroscopic term (PhysX's is off)
                forces[i] = R[i] @ F
                torques[i] = R[i] @ M
                if sub == self.substeps - 1:
                    self.prop_speed[i] = self.model.propeller(np.linalg.norm(v_rel_b), delta[3])[2]
            self.uavs.apply_forces_and_torques_at_pos(forces=forces, torques=torques, is_global=True)
            self.world.step(render=False)
            self.ap_tick += 1
        if self.gui:
            self.world.render()
        advanced = self.world.current_time - t_start
        if abs(advanced - self.t_phys) > 1e-6:
            raise RuntimeError(f"physics advanced {advanced:.6f} s in one tick instead of {self.t_phys} s")
        pos, v, q, w_body, _ = self._read()
        self.log.append(dict(pos=pos.copy(), vel=v.copy(), p_ref=p_ref.copy(), v_ref=v_ref.copy(), cmd=cmd_log.copy()))
        out = []
        for i in range(self.n):
            out.append({'x': pos[i] / k, 'v': v[i] * ts / k, 'q': q[i] / np.linalg.norm(q[i]), 'w': w_body[i] * ts,
                        'wind': np.zeros(3), 'rotor_speeds': np.full(4, self.prop_speed[i])})
        self._last_out = out
        return out
