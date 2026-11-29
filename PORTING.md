# Porting rotorpy_coordination to Isaac Sim

Source: `amanucha/rotorpy_coordination`, branch `sequential`, commit 7ed13a9 (tag `rotorpy-baseline`).

## What changes
Only the vehicle simulator. In the original, the simulator is `Multirotor(quad_params)` and
`mav[i].step(state, control, time_step)`. These are replaced by an Isaac Sim (PhysX) vehicle
with the same interface and the same state dict (`x, v, q, w, wind, rotor_speeds`).

## Plan / status
| # | Step | Status |
|---|------|--------|
| 1 | Repo from the original history, baseline tag, fidelity check script, rules | done |
| 2 | `rotorpy/rotorpy/vehicles/isaac_multirotor.py`: PhysX rigid bodies with the Crazyflie mass and inertia. Rotor thrust, yaw moment, motor lag and drag come from rotorpy's Crazyflie parameters. Control is held for `time_step` with physics sub-steps | todo |
| 3 | `examples/coordination_with_mpc_isaac.py`: a copy of `coordination_with_mpc.py` where only the vehicle lines and the Isaac startup change (`# ISAAC:`) | todo |
| 4 | Automated + batch versions (`coordination_with_mpc_automated_isaac.py`, `run_simulations_isaac.py`), `rotorpy_without_mpc_isaac.py` | todo |
| 5 | Validation: the same config in rotorpy and in Isaac. Compare gamma, consensus time, positions and min distances, and report the numbers | todo |
| 6 | City block + air-corridor scenery (static, visual/collision only, no algorithm change) | todo |

## Documented deviations (agreed with the user)
1. **Look-ahead positions (CAV and `min_distances`).** The original calls `mav[j].step(states[j][-1], controls[j][-1], time_step)` only to read another drone's next position. rotorpy's `step` is a pure function, but Isaac physics keeps state and cannot do side-calls like this. For j < i, `states[j]` has already been updated in the same tick, so in the original that look-ahead is two steps ahead. **Decision (2026-11-29):** use every drone's real Isaac position after the current tick instead. This affects `x_min` under CAV (`cav=False` in the current config) and the logged `min_distances`.

(More are added here as they come up. Nothing is changed without the user knowing.)
