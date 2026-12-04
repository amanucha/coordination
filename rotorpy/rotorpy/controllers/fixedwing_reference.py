"""
ISAAC PORT, FIXED-WING VARIANT: stands in for SE3Control in the coordination script.

SE3Control turns (state, flat output at gamma) into a multirotor command. A fixed-wing has its own guidance
and autopilot (inside IsaacFixedWingFleet), so this class only passes on the reference: the point of the
path at gamma and the reference velocity. Same call: update(t, state, flat_output), where the script passes
t = gamma (times[i][-1]) and flat_output = trajectory.update(gamma).

The flat output's x_dot is d x / d gamma (it assumes gamma_dot = 1). The aircraft must fly at the speed the
coordination actually asks for, x_dot * gamma_dot, so gamma_dot is estimated from consecutive calls:
(gamma_k - gamma_{k-1}) / time_step. This lags the MPC's gamma_dot by one tick (the script does not pass it).
"""
import numpy as np


class FixedWingReference(object):
    def __init__(self, time_step):
        self.time_step = time_step
        self.gamma_prev = None
        self.n_calls = 0

    def update(self, t, state, flat_output):
        gamma = float(np.ravel(t)[0])
        if self.gamma_prev is None or (self.n_calls == 1 and gamma == self.gamma_prev):
            # first call, and the first loop tick (the script passes the start gamma twice): the MPC's start
            # state is x0_gamma = [delay, 1], so gamma_dot = 1 exactly
            gamma_dot = 1.0
        else:
            gamma_dot = (gamma - self.gamma_prev) / self.time_step
        self.gamma_prev = gamma
        self.n_calls += 1
        x_dot = np.asarray(flat_output['x_dot'], dtype=float).ravel()
        return {'p_ref': np.asarray(flat_output['x'], dtype=float).ravel().copy(),
                'v_ref': x_dot * gamma_dot,
                'gamma_dot_est': np.array([gamma_dot])}
