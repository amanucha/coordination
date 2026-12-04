"""ISAAC PORT, FIXED-WING VARIANT: check the Aerosonde model and autopilot without Isaac Sim.

    python3 tools/validate_fixedwing.py            # trim + autopilot step responses (reference RK4 integrator)

The reference integrator (rk4_step) is also used by tools/validate_fixedwing_isaac.py to check PhysX.
"""
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "rotorpy"))
from rotorpy.vehicles.fixedwing_aerosonde import FixedWingModel, Autopilot, guidance, euler_ned  # noqa: E402

G = np.array([0.0, 0.0, -9.81])


def deriv(model, s, delta):
    """s = [x(3) ENU, v(3) ENU, q(4) xyzw body FLU->world, w(3) body FLU]."""
    x, v, q, w = s[0:3], s[3:6], s[6:10], s[10:13]
    R = Rotation.from_quat(q).as_matrix()
    F, M = model.wrench(R.T @ v, w, delta)
    a = R @ F / model.mass + G
    w_dot = model.inv_inertia @ (M - np.cross(w, model.inertia @ w))
    qx, qy, qz, qw = q
    wx, wy, wz = w
    q_dot = 0.5 * np.array([qw * wx + qy * wz - qz * wy, qw * wy + qz * wx - qx * wz,
                            qw * wz + qx * wy - qy * wx, -qx * wx - qy * wy - qz * wz])
    return np.hstack([v, a, q_dot, w_dot])


def rk4_step(model, s, delta, dt):
    k1 = deriv(model, s, delta)
    k2 = deriv(model, s + 0.5 * dt * k1, delta)
    k3 = deriv(model, s + 0.5 * dt * k2, delta)
    k4 = deriv(model, s + dt * k3, delta)
    s = s + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    s[6:10] /= np.linalg.norm(s[6:10])
    return s


def initial_state(model, Va, heading_enu=0.0, z=100.0):
    """Trimmed level flight along the ENU heading (rad from +x)."""
    (alpha, de, dt), _ = model.trim(Va)
    rot = Rotation.from_euler('ZY', [heading_enu, -alpha])        # pitch up by alpha (FLU: -y rotation is nose up)
    v = Rotation.from_euler('Z', heading_enu).apply([Va, 0, 0])
    return np.hstack([[0, 0, z], v, rot.as_quat(), [0, 0, 0]]), (de, 0.0, 0.0, dt)


if __name__ == "__main__":
    m = FixedWingModel()
    print("== trim (straight and level)")
    for Va in (18, 25, 35):
        (alpha, de, dt), res = m.trim(Va)
        T, Q, Om = m.propeller(Va, dt)
        print(f"Va {Va} m/s: alpha {np.degrees(alpha):6.2f} deg, de {np.degrees(de):6.2f} deg, throttle {dt:.3f}, "
              f"thrust {T:.1f} N, residual {res:.1e}")
    # open-loop: trimmed state must stay trimmed
    s, d = initial_state(m, 25.0)
    for _ in range(2000):
        s = rk4_step(m, s, d, 0.001)
    print(f"open loop, 2 s at trim: dz {s[2] - 100:+.3f} m, speed {np.linalg.norm(s[3:6]):.3f} m/s, "
          f"|w| {np.linalg.norm(s[10:13]):.2e} rad/s")

    print("== autopilot steps (course +90 deg, altitude +20 m, airspeed 25 -> 30 m/s), 60 s")
    ap_dt = 0.01
    ap = Autopilot(m, ap_dt)
    s, d = initial_state(m, 25.0)
    log = []
    sub = int(round(ap_dt / 0.001))
    for k in range(int(60 / ap_dt)):
        rot = Rotation.from_quat(s[6:10])
        d = ap.update(rot, s[10:13], rot.inv().apply(s[3:6]), s[2], s[3:6],
                      chi_c=np.radians(0.0), h_c=120.0, Va_c=30.0)       # ENU heading 0 = east = NED course 90 deg
        for _ in range(sub):
            s = rk4_step(m, s, d, 0.001)
        phi, th, psi = euler_ned(Rotation.from_quat(s[6:10]))
        chi = np.degrees(np.arctan2(s[3], s[4]))
        log.append((k * ap_dt, s[2], np.linalg.norm(s[3:6]), chi, np.degrees(phi), np.degrees(th), *d))
    log = np.array(log)
    for tt in (5, 10, 20, 30, 45, 59.99):
        r = log[np.argmin(abs(log[:, 0] - tt))]
        print(f"t {r[0]:5.1f}: z {r[1]:7.2f} V {r[2]:5.2f} course {r[3]:7.2f} phi {r[4]:6.2f} theta {r[5]:6.2f} "
              f"de {np.degrees(r[6]):6.2f} da {np.degrees(r[7]):6.2f} dr {np.degrees(r[8]):6.2f} dt {r[9]:.2f}")
    print(f"max |phi| {np.abs(log[:, 4]).max():.1f} deg, z range [{log[:, 1].min():.1f}, {log[:, 1].max():.1f}]")

    print("== loiter: 180 s around a fixed point at Va_min (the case of an aircraft the MPC holds back)")
    from rotorpy.vehicles.fixedwing_aerosonde import AEROSONDE
    Vmin = AEROSONDE['Va_min']
    ap = Autopilot(m, ap_dt)
    s, d = initial_state(m, Vmin, z=700.0)
    zs, sat_e = [], 0
    for k in range(int(180 / ap_dt)):
        rot = Rotation.from_quat(s[6:10])
        chi, h, Va = guidance(np.array([0, 0, 700.0]), np.zeros(3), s[0:3], 0.15, Vmin, AEROSONDE['Va_max'])
        d = ap.update(rot, s[10:13], rot.inv().apply(s[3:6]), s[2], s[3:6], chi, h, Va)
        sat_e += abs(d[0]) > AEROSONDE['delta_max'] - 1e-3
        for _ in range(sub):
            s = rk4_step(m, s, d, 0.001)
        zs.append(s[2])
    zs = np.array(zs)
    trend = (zs[-1] - zs[-6000]) / 60
    print(f"Va_min {Vmin} m/s: altitude {zs.min():.1f}..{zs.max():.1f} m (target 700), trend in the last 60 s {trend:+.3f} m/s, "
          f"elevator saturated {sat_e / len(zs) * 100:.0f}% -> {'PASS' if abs(trend) < 0.05 and zs.min() > 690 else 'FAIL'}")

