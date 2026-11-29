"""ISAAC PORT: check the Isaac vehicle against rotorpy's Multirotor with the same inputs.

    ~/isaacsim-env/bin/python tools/validate_vehicle.py [crazyflie|hummingbird]

Test A, open loop: the same initial state (moving, tilted, rotating) and the same constant motor
commands, held for one 0.05 s step at a time. The rotorpy state is reset to the Isaac state after
every step, so this measures the one-step error of the simulator.
Test B, closed loop: rotorpy's SE3Control flies a CircularTraj for 10 s, once in each simulator
(chained, not reset). Motor noise is off in both, so the runs can be compared directly.
"""
import os
import sys

from isaacsim import SimulationApp

app = SimulationApp({"headless": True, "extra_args": ["--/rtx/verifyDriverVersion/enabled=false"]})

import copy  # noqa: E402

import numpy as np  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "rotorpy"))
import rotorpy  # noqa: E402
from rotorpy.controllers.quadrotor_control import SE3Control  # noqa: E402
from rotorpy.trajectories.circular_traj import CircularTraj  # noqa: E402
from rotorpy.vehicles.isaac_multirotor import IsaacMultirotorFleet  # noqa: E402
from rotorpy.vehicles.multirotor import Multirotor  # noqa: E402

vehicle = sys.argv[1] if len(sys.argv) > 1 else "crazyflie"
if vehicle == "crazyflie":
    from rotorpy.vehicles.crazyflie_params import quad_params
else:
    from rotorpy.vehicles.hummingbird_params import quad_params
params = copy.deepcopy(quad_params)
params['motor_noise_std'] = 0.0
print(f">>> rotorpy from {rotorpy.__file__}; vehicle {vehicle}, mass {params['mass']} kg", flush=True)

H = 0.05
mav = Multirotor(params)
w_hover = np.sqrt(params['mass'] * 9.81 / 4 / params['k_eta'])


def err(a, b):
    return {k: float(np.linalg.norm(np.asarray(a[k]) - np.asarray(b[k]))) for k in ('x', 'v', 'q', 'w', 'rotor_speeds')}


import scipy.integrate  # noqa: E402

GYRO = "--no-gyro" not in sys.argv


def exact_step(state, control, t_step):
    """rotorpy's own equations (Multirotor._s_dot_fn), integrated very precisely: the 'truth' for both."""
    cmd = np.clip(mav.get_cmd_motor_speeds(state, control), params['rotor_speed_min'], params['rotor_speed_max'])
    sol = scipy.integrate.solve_ivp(lambda t, s: mav._s_dot_fn(t, s, cmd), (0, t_step), Multirotor._pack_state(state),
                                    rtol=1e-10, atol=1e-10)
    out = Multirotor._unpack_state(sol['y'][:, -1])
    out['q'] = out['q'] / np.linalg.norm(out['q'])
    return out


# ---------------------------------------------------------------- test A: open loop, one step at a time
s0 = {'x': np.array([0.0, 0.0, 1.0]), 'v': np.array([0.5, -0.2, 0.1]),
      'q': np.array([0.05, -0.03, 0.02, 1.0]) / np.linalg.norm([0.05, -0.03, 0.02, 1.0]),
      'w': np.array([0.3, -0.2, 0.5]), 'wind': np.zeros(3), 'rotor_speeds': np.full(4, w_hover)}
cmds = [w_hover * np.array([1.02, 0.99, 1.01, 0.98]), w_hover * np.array([0.97, 1.03, 0.99, 1.01]),
        w_hover * np.array([1.05, 1.05, 1.05, 1.05])]
PDT = float(os.environ.get("PDT", "0.001"))
fleet = IsaacMultirotorFleet(params, [s0], H, physics_dt=PDT, floor=False, gyroscopic_correction=GYRO)
state_i = s0
w_rp, w_is = {}, {}
for n in range(30):
    c = {'cmd_motor_speeds': cmds[(n // 10) % 3]}
    truth = exact_step(state_i, c, H)
    ref = mav.step(state_i, c, H)              # rotorpy's own step, from the same state
    state_i = fleet.step([state_i], [c], H)[0]
    for k, v in err(ref, truth).items():
        w_rp[k] = max(w_rp.get(k, 0.0), v)
    for k, v in err(state_i, truth).items():
        w_is[k] = max(w_is.get(k, 0.0), v)
print(f">>> TEST A open loop, worst one-step error vs precise solution of rotorpy's equations (gyro={GYRO}, physics_dt={PDT}):", flush=True)
print(">>>   rotorpy Multirotor.step: " + ", ".join(f"{k} {v:.2e}" for k, v in w_rp.items()), flush=True)
print(">>>   Isaac fleet.step       : " + ", ".join(f"{k} {v:.2e}" for k, v in w_is.items()), flush=True)

# ---------------------------------------------------------------- test B: closed loop, SE3Control on a circle, 10 s
traj = CircularTraj(center=np.array([0, 0, 0]), radius=2.7, z=1, freq=np.pi / 70)
ctrl = SE3Control(params)
start = {'x': traj.update(0)['x'], 'v': traj.update(0)['x_dot'], 'q': np.array([0, 0, 0, 1.0]), 'w': np.zeros(3),
         'wind': np.zeros(3), 'rotor_speeds': np.full(4, w_hover)}
fleet._set_states([start])
fleet._last_out = None
s_rp, s_is = dict(start), dict(start)
gap, e_rp, e_is = [], [], []
for n in range(200):
    t = n * H
    flat = traj.update(t)
    s_rp = mav.step(s_rp, ctrl.update(t, s_rp, flat), H)
    s_is = fleet.step([s_is], [ctrl.update(t, s_is, flat)], H)[0]
    ref = traj.update(t + H)['x']
    gap.append(np.linalg.norm(s_rp['x'] - s_is['x']))
    e_rp.append(np.linalg.norm(s_rp['x'] - ref))
    e_is.append(np.linalg.norm(s_is['x'] - ref))
print(f">>> TEST B closed loop, 10 s on a circle: |x_rotorpy - x_isaac| max {max(gap):.2e} m, mean {np.mean(gap):.2e} m", flush=True)
print(f">>>   tracking error rotorpy mean {np.mean(e_rp):.3e} m max {max(e_rp):.3e} m | "
      f"Isaac mean {np.mean(e_is):.3e} m max {max(e_is):.3e} m", flush=True)

app.close()
