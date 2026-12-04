"""
ISAAC PORT, FIXED-WING VARIANT: Aerosonde small UAV model + autopilot.

Model: R. Beard & T. McLain, "Small Unmanned Aircraft: Theory and Practice" (Princeton, 2012), ch. 4,
with the parameter values of mavsim_public/mavsim_python/parameters/aerosonde_parameters.py
(github.com/randybeard/mavsim_public, fetched 2026-12-04): mass 11 kg, wing 0.55 m^2, span 2.90 m.
The propeller uses that file's motor/prop model (thrust and torque from C_T(J), C_Q(J)).
Autopilot: successive loop closure (ch. 6): roll -> aileron, course -> roll, pitch -> elevator,
altitude -> pitch, airspeed -> throttle, plus a sideslip loop on the rudder. Gains are computed with
the book's design formulas from this model at the nominal airspeed (see Autopilot.__init__).

Frames. Isaac/rotorpy use world ENU (z up) and body FLU (x forward, y left, z up). Beard & McLain use
NED and body FRD. The aerodynamics are evaluated in FRD and converted back:  v_FRD = P v_FLU,
P = diag(1,-1,-1) (a rotation by 180 deg about x, so it maps vectors and angular rates alike).
Gravity is NOT in the wrench: PhysX (or the reference integrator) adds it.
"""
import numpy as np
from scipy.spatial.transform import Rotation

P = np.diag([1.0, -1.0, -1.0])                  # body FLU <-> FRD
P_W = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])   # world ENU <-> NED

AEROSONDE = dict(
    mass=11.0, Jx=0.8244, Jy=1.135, Jz=1.759, Jxz=0.1204,
    S_wing=0.55, b=2.8956, c=0.18994, rho=1.2682, e=0.9, gravity=9.81,
    C_L_0=0.23, C_D_0=0.0424, C_m_0=0.0135, C_L_alpha=5.61, C_D_alpha=0.132, C_m_alpha=-2.74,
    C_L_q=7.95, C_D_q=0.0, C_m_q=-38.21, C_L_delta_e=0.13, C_D_delta_e=0.0135, C_m_delta_e=-0.99,
    M=50.0, alpha0=0.47, epsilon=0.16, C_D_p=0.043,
    C_Y_0=0.0, C_ell_0=0.0, C_n_0=0.0, C_Y_beta=-0.98, C_ell_beta=-0.13, C_n_beta=0.073,
    C_Y_p=0.0, C_ell_p=-0.51, C_n_p=0.069, C_Y_r=0.0, C_ell_r=0.25, C_n_r=-0.095,
    C_Y_delta_a=0.075, C_ell_delta_a=0.17, C_n_delta_a=-0.011,
    C_Y_delta_r=0.19, C_ell_delta_r=0.0024, C_n_delta_r=-0.069,
    D_prop=20 * 0.0254, KV_rpm_per_volt=145.0, R_motor=0.042, i0=1.5, ncells=12.0,
    C_Q2=-0.01664, C_Q1=0.004970, C_Q0=0.005230, C_T2=-0.1079, C_T1=-0.06044, C_T0=0.09357,
    # operating envelope used by the guidance (not part of the mavsim file; port-side choice)
    # Va_min 21 (not 18): at 18 m/s a 35-deg loiter turn saturates the elevator and the aircraft sinks 1.2 m/s
    # (found 2026-12-04, tools/validate_fixedwing.py loiter check); at 21 m/s it holds altitude with 10 deg margin.
    Va_min=21.0, Va_nom=25.0, Va_max=30.0, phi_max=np.radians(35.0), delta_max=np.radians(30.0),
)


class FixedWingModel(object):
    def __init__(self, params=AEROSONDE):
        self.p = dict(params)
        p = self.p
        p['AR'] = p['b'] ** 2 / p['S_wing']
        p['KV'] = (1.0 / p['KV_rpm_per_volt']) * 60.0 / (2.0 * np.pi)
        p['KQ'] = p['KV']
        p['V_max'] = 3.7 * p['ncells']
        self.mass = p['mass']
        self.g = p['gravity']
        J_frd = np.array([[p['Jx'], 0, -p['Jxz']], [0, p['Jy'], 0], [-p['Jxz'], 0, p['Jz']]])
        self.inertia = P @ J_frd @ P            # body FLU
        self.inv_inertia = np.linalg.inv(self.inertia)

    # ---------------------------------------------------------------- propeller (mavsim motor model)
    def propeller(self, Va, delta_t):
        p = self.p
        D, rho = p['D_prop'], p['rho']
        V_in = p['V_max'] * delta_t
        a = rho * D ** 5 * p['C_Q0'] / (2 * np.pi) ** 2
        b = rho * D ** 4 * p['C_Q1'] * Va / (2 * np.pi) + p['KQ'] * p['KV'] / p['R_motor']
        c = rho * D ** 3 * p['C_Q2'] * Va ** 2 - p['KQ'] * V_in / p['R_motor'] + p['KQ'] * p['i0']
        Omega = (-b + np.sqrt(max(b * b - 4 * a * c, 0.0))) / (2 * a)
        if Omega < 1e-6:
            return 0.0, 0.0, 0.0
        J = 2 * np.pi * Va / (Omega * D)
        C_T = p['C_T2'] * J ** 2 + p['C_T1'] * J + p['C_T0']
        C_Q = p['C_Q2'] * J ** 2 + p['C_Q1'] * J + p['C_Q0']
        n = Omega / (2 * np.pi)
        return rho * n ** 2 * D ** 4 * C_T, rho * n ** 2 * D ** 5 * C_Q, Omega

    # ---------------------------------------------------------------- aerodynamics
    @staticmethod
    def air_data(v_rel_flu):
        u, v, w = P @ v_rel_flu
        Va = float(np.sqrt(u * u + v * v + w * w))
        if Va < 1e-3:
            return Va, 0.0, 0.0
        return Va, float(np.arctan2(w, u)), float(np.arcsin(np.clip(v / Va, -1, 1)))

    def wrench(self, v_rel_flu, w_flu, delta):
        """Aerodynamic + propulsion force and moment in body FLU. delta = (de, da, dr, dt)."""
        p = self.p
        de, da, dr, dt = delta
        Va, alpha, beta = self.air_data(v_rel_flu)
        pr, qr, rr = P @ w_flu
        T, Q, _ = self.propeller(Va, dt)
        if Va < 1.0:                       # no meaningful aerodynamics (never reached in flight)
            return P @ np.array([T, 0.0, 0.0]), P @ np.array([-Q, 0.0, 0.0])
        qbar = 0.5 * p['rho'] * Va ** 2
        S, b, c = p['S_wing'], p['b'], p['c']
        M, a0 = p['M'], p['alpha0']
        e1, e2 = np.exp(-M * (alpha - a0)), np.exp(M * (alpha + a0))
        sigma = (1 + e1 + e2) / ((1 + e1) * (1 + e2))
        CL_lin = p['C_L_0'] + p['C_L_alpha'] * alpha
        CL = (1 - sigma) * CL_lin + sigma * 2 * np.sign(alpha) * np.sin(alpha) ** 2 * np.cos(alpha)
        CD = p['C_D_p'] + CL_lin ** 2 / (np.pi * p['e'] * p['AR'])
        ca, sa = np.cos(alpha), np.sin(alpha)
        CX = -CD * ca + CL * sa
        CXq = -p['C_D_q'] * ca + p['C_L_q'] * sa
        CXde = -p['C_D_delta_e'] * ca + p['C_L_delta_e'] * sa
        CZ = -CD * sa - CL * ca
        CZq = -p['C_D_q'] * sa - p['C_L_q'] * ca
        CZde = -p['C_D_delta_e'] * sa - p['C_L_delta_e'] * ca
        cq, bp, br = c * qr / (2 * Va), b * pr / (2 * Va), b * rr / (2 * Va)
        fx = qbar * S * (CX + CXq * cq + CXde * de) + T
        fy = qbar * S * (p['C_Y_0'] + p['C_Y_beta'] * beta + p['C_Y_p'] * bp + p['C_Y_r'] * br
                         + p['C_Y_delta_a'] * da + p['C_Y_delta_r'] * dr)
        fz = qbar * S * (CZ + CZq * cq + CZde * de)
        l = qbar * S * b * (p['C_ell_0'] + p['C_ell_beta'] * beta + p['C_ell_p'] * bp + p['C_ell_r'] * br
                            + p['C_ell_delta_a'] * da + p['C_ell_delta_r'] * dr) - Q
        m = qbar * S * c * (p['C_m_0'] + p['C_m_alpha'] * alpha + p['C_m_q'] * cq + p['C_m_delta_e'] * de)
        n = qbar * S * b * (p['C_n_0'] + p['C_n_beta'] * beta + p['C_n_p'] * bp + p['C_n_r'] * br
                            + p['C_n_delta_a'] * da + p['C_n_delta_r'] * dr)
        return P @ np.array([fx, fy, fz]), P @ np.array([l, m, n])

    # ---------------------------------------------------------------- trim (straight & level)
    def trim(self, Va):
        """Wings-level, constant-altitude trim at airspeed Va: returns alpha, de, dt."""
        from scipy.optimize import least_squares

        def res(z):
            alpha, de, dt = z
            v = Va * np.array([np.cos(alpha), 0.0, np.sin(alpha)])          # FRD, theta = alpha
            F, Mo = self.wrench(P @ v, np.zeros(3), (de, 0.0, 0.0, dt))
            Ff, Mf = P @ F, P @ Mo                                            # FRD
            th = alpha
            g_b = self.mass * self.g * np.array([-np.sin(th), 0.0, np.cos(th)])
            return [(Ff + g_b)[0], (Ff + g_b)[2], Mf[1]]
        sol = least_squares(res, [0.05, -0.1, 0.6], bounds=([-0.3, -0.6, 0.0], [0.3, 0.6, 1.0]))
        return sol.x, np.max(np.abs(sol.fun))


def euler_ned(rot_enu_flu):
    """(phi, theta, psi) of Beard & McLain from a world-ENU/body-FLU rotation."""
    R = P_W @ rot_enu_flu.as_matrix() @ P
    psi, theta, phi = Rotation.from_matrix(R).as_euler('ZYX')
    return phi, theta, psi


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class Autopilot(object):
    """Successive-loop-closure autopilot (Beard & McLain ch. 6), one instance per aircraft.
    Commands: course chi_c [rad, NED: from north toward east], altitude h_c [m, up], airspeed Va_c [m/s]."""

    def __init__(self, model, dt):
        p = model.p
        self.model, self.dt = model, dt
        Va = p['Va_nom']
        rho, S, b, c = p['rho'], p['S_wing'], p['b'], p['c']
        Jx, Jz, Jxz, Jy = p['Jx'], p['Jz'], p['Jxz'], p['Jy']
        gam = Jx * Jz - Jxz ** 2
        C_p_p = (Jz * p['C_ell_p'] + Jxz * p['C_n_p']) / gam
        C_p_da = (Jz * p['C_ell_delta_a'] + Jxz * p['C_n_delta_a']) / gam
        a_phi1 = -0.5 * rho * Va ** 2 * S * b * C_p_p * b / (2 * Va)
        a_phi2 = 0.5 * rho * Va ** 2 * S * b * C_p_da
        dmax = p['delta_max']
        zeta = 0.707
        self.kp_phi = dmax / np.radians(60.0)
        wn_phi = np.sqrt(abs(a_phi2) * self.kp_phi)
        self.kd_phi = (2 * zeta * wn_phi - a_phi1) / a_phi2
        # The Aerosonde's own roll damping (a_phi1) exceeds 2*zeta*wn, so the book formula gives kd < 0, which
        # overshoots the bank limit (tested: 44 deg for a 35 deg command). Use no extra rate feedback instead (38 deg).
        self.kd_phi = max(self.kd_phi, 0.0)
        wn_chi = wn_phi / 10.0
        self.kp_chi = 2 * zeta * wn_chi * Va / p['gravity']
        self.ki_chi = wn_chi ** 2 * Va / p['gravity']
        a_th1 = -rho * Va ** 2 * c * S * p['C_m_q'] * c / (2 * Jy * 2 * Va)
        a_th2 = -rho * Va ** 2 * c * S * p['C_m_alpha'] / (2 * Jy)
        a_th3 = rho * Va ** 2 * c * S * p['C_m_delta_e'] / (2 * Jy)
        self.kp_th = -dmax / np.radians(10.0)          # a_th3 < 0
        wn_th = np.sqrt(a_th2 + self.kp_th * a_th3)
        self.kd_th = (2 * zeta * wn_th - a_th1) / a_th3
        K_th_dc = self.kp_th * a_th3 / (a_th2 + self.kp_th * a_th3)
        wn_h = wn_th / 20.0
        self.kp_h = 2 * zeta * wn_h / (K_th_dc * Va)
        self.ki_h = wn_h ** 2 / (K_th_dc * Va)
        self.kp_V, self.ki_V = 0.08, 0.02
        self.kp_beta, self.ki_beta = 1.0, 0.3
        (alpha_t, de_t, dt_t), _ = model.trim(Va)
        self.de_trim, self.dt_trim = float(de_t), float(dt_t)
        self.i_chi = self.i_h = self.i_V = self.i_beta = 0.0
        self.theta_max = np.radians(20.0)

    def update(self, rot, w_flu, v_rel_flu, h, vel_enu, chi_c, h_c, Va_c):
        p = self.model.p
        dmax = p['delta_max']
        phi, theta, psi = euler_ned(rot)
        Va, alpha, beta = self.model.air_data(v_rel_flu)
        pr, qr, rr = P @ w_flu
        chi = np.arctan2(vel_enu[0], vel_enu[1]) if np.hypot(vel_enu[0], vel_enu[1]) > 1.0 else psi
        # course -> roll (PI), roll -> aileron (PD)
        e_chi = wrap(chi_c - chi)
        if abs(e_chi) < np.radians(15.0):          # integrate only near the target (no wind-up in big turns)
            self.i_chi = np.clip(self.i_chi + self.dt * e_chi, -0.5, 0.5)
        phi_c = np.clip(self.kp_chi * e_chi + self.ki_chi * self.i_chi, -p['phi_max'], p['phi_max'])
        da = np.clip(self.kp_phi * (phi_c - phi) - self.kd_phi * pr, -dmax, dmax)
        self.phi_c = phi_c
        # altitude -> pitch (PI), pitch -> elevator (PD)
        e_h = np.clip(h_c - h, -30.0, 30.0)
        if abs(e_h) < 5.0:                          # integrate only near the target (no wind-up in big climbs)
            self.i_h = np.clip(self.i_h + self.dt * e_h, -50.0, 50.0)
        th_c = np.clip(self.kp_h * e_h + self.ki_h * self.i_h, -self.theta_max, self.theta_max)
        de = np.clip(self.de_trim + self.kp_th * (th_c - theta) - self.kd_th * qr, -dmax, dmax)
        # airspeed -> throttle (PI)
        e_V = Va_c - Va
        self.i_V = np.clip(self.i_V + self.dt * e_V, -10.0, 10.0)
        dt = float(np.clip(self.dt_trim + self.kp_V * e_V + self.ki_V * self.i_V, 0.0, 1.0))
        # sideslip -> rudder (PI)
        self.i_beta = np.clip(self.i_beta + self.dt * beta, -1.0, 1.0)
        dr = np.clip(-(self.kp_beta * beta + self.ki_beta * self.i_beta), -dmax, dmax)
        return np.array([de, da, dr, dt])


def guidance(p_ref, v_ref, pos, k_pos=0.15, Va_min=21.0, Va_max=30.0):
    """Moving-point tracking. Commanded ground velocity v_ref + k_pos (p_ref - pos), horizontal part ->
    course and speed (speed saturated to the flight envelope), altitude = reference altitude.
    World ENU in, (chi_c [NED], h_c, Va_c) out."""
    v_cmd = v_ref[:2] + k_pos * (p_ref[:2] - pos[:2])
    chi_c = np.arctan2(v_cmd[0], v_cmd[1])          # from north (y) toward east (x)
    Va_c = float(np.clip(np.linalg.norm(v_cmd), Va_min, Va_max))
    return chi_c, float(p_ref[2]), Va_c
