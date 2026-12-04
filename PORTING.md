# Porting rotorpy_coordination to Isaac Sim

Source: `amanucha/rotorpy_coordination`, branch `sequential`, commit 7ed13a9 (tag `rotorpy-baseline`).
`tools/check_algorithms_unchanged.sh` proves that no original file under `rotorpy/` has been changed.

## What changes
Only the vehicle simulator. In the original, the simulator is `Multirotor(quad_params)` and
`mav[i].step(state, control, time_step)`. These are replaced by `IsaacMultirotorFleet`
(`rotorpy/rotorpy/vehicles/isaac_multirotor.py`). It has the same step contract and returns the same state dict
(`x, v, q, w, wind, rotor_speeds`), but it simulates all drones as PhysX rigid bodies in Isaac Sim 4.5.

## How to run
```bash
cd rotorpy/examples
# original (rotorpy simulator), unmodified script:
python3 -u run_scenario.py circles coordination_with_mpc.py
# Isaac Sim (headless, or --gui to watch):
~/isaacsim-env/bin/python -u run_scenario.py circles coordination_with_mpc_isaac.py [--gui]
# options: --vehicle crazyflie|hummingbird   --t_final SECONDS   --seed N
python3 ../../tools/compare_runs.py plots/<rotorpy run> plots/<isaac run>
```
`run_scenario.py` sets the scenario values (`examples/scenarios/*.py`) on `rotorpy.config` in memory, then runs
the script. This is the same as editing `config.py` by hand, which is how the original work picked scenarios,
but no file is changed. Outputs are the same as in the original: `plots/<timestamp>/` (plot_data.npz, config.json,
all plots) and `log/*.csv`.
Use `python -u` for Isaac when the output goes to a file. Without it, Isaac's shutdown drops the buffered print output (the run itself is not affected).

## Plan / status
| # | Step | Status |
|---|------|--------|
| 1 | Repo from the original history, baseline tag, fidelity check script, rules | done |
| 2 | `isaac_multirotor.py` (PhysX vehicle) + `tools/validate_vehicle.py` against rotorpy | done (numbers below) |
| 3 | `coordination_with_mpc_isaac.py` (copy of `coordination_with_mpc.py`, only `# ISAAC:` lines differ), `run_scenario.py`, `scenarios/circles.py` | done |
| 4 | Circles scenario: rotorpy vs Isaac run and comparison (Crazyflie + Hummingbird) | done (see Results) |
| 5 | Automated + batch versions (`coordination_with_mpc_automated_isaac.py`, `run_simulations_isaac.py`, preset `batch_2026_03_18`), `rotorpy_without_mpc_isaac.py` | automated + batch ported, rerun test passes, comparison running; `rotorpy_without_mpc.py` skipped (old script, user's decision 2026-12-04) |
| 6 | City scenery: `--env city` (procedural) and `--env osm_bryant_park` (real OpenStreetMap city) | done (air corridor: todo) |
| 7 | Isaac-native VARIANT: Pegasus Iris + Pegasus NonlinearController (`coordination_with_mpc_pegasus.py`) | done (see below) |
| 8 | FIXED-WING VARIANT: Aerosonde UAVs in Isaac Sim PhysX (`coordination_with_mpc_fixedwing.py`), user request 2026-12-04 | circles + lissajous done; tunnel/mixed impossible for a fixed-wing (see below) |
| 9 | Scenario presets `tunnel_sequential`, `tunnel_competing`, `mixed`, `lissajous` + `tools/overnight_compare.sh` (rotorpy vs Isaac, seeds 0-2) + `tools/summarize_batch.py` | done (see Results) |

## How the Isaac vehicle works
Each tick (`time_step` = 0.05 s), exactly like rotorpy:
1. `cmd = clip(Multirotor.get_cmd_motor_speeds(state, control))`: rotorpy's own function, held for the whole tick.
2. 50 PhysX sub-steps of 1 ms. In each one, rotorpy's own `Multirotor.compute_body_wrench()` (thrust, yaw moment,
   parasitic drag, rotor drag, flapping moment) is evaluated from the current PhysX state and applied to the rigid body,
   together with gravity. The motor lag `tau_m` is solved exactly.
3. Motor-speed noise (`motor_noise_std`) is added at the end of the tick, like rotorpy.

### Vehicle validation (`tools/validate_vehicle.py`, motor noise off)
Errors are measured against a very precise solution (rtol 1e-10) of rotorpy's own equations of motion:

| Crazyflie, worst one-step (0.05 s) error | x [m] | v [m/s] | q | w [rad/s] | rotor speeds [rad/s] |
|---|---|---|---|---|---|
| rotorpy `Multirotor.step` (RK45, one coarse step) | 4.3e-6 | 2.6e-4 | 7.9e-5 | 7.0e-3 | 10.0 |
| Isaac, physics_dt 1 ms | 1.9e-4 | 6.6e-4 | 2.5e-4 | 1.5e-2 | 1.2e-7 |

- The Isaac error is first-order in physics_dt (2.5 ms: x 4.6e-4, 1 ms: 1.9e-4, 0.5 ms: 9.3e-5), so it is
  integration error and not a modelling error. 1 ms is used.
- Closed loop (SE3Control, 10 s on a circle): rotorpy and Isaac positions differ by at most **7.4e-5 m**
  (Crazyflie and Hummingbird). The tracking error is the same to 4 digits (4.005e-2 m vs 4.005e-2 m for the Crazyflie).
- Without the explicit gyroscopic term, the body-rate error grows to 0.70 rad/s, so the term is needed and PhysX's own term is off.

## "Not faked" checks (`tools/test_not_faked.py`, 2026-11-29)
Circles scenario, t_final 8. rotorpy's `Multirotor.step` raises an error if called in all three runs.
| mode | result | expected from physics |
|---|---|---|
| `no_rotorpy_step` | completes, z in [0.995, 1.003] m | the states do not come from rotorpy's integrator |
| `zero_gravity` (PhysX only) | the drones climb to z = 1.654 m | the SE3 steady-state offset 9.81/kp_z = 9.81/15 = 0.654 m -> 1.654 m |
| `heavy` (PhysX mass x1.5) | the drones sag to z = 0.673 m | 0.5*9.81/15 = 0.327 m -> 0.673 m |

In addition, all 103 files of the original repo (7ed13a9) were compared byte for byte with this repo: 0 differences.

## Bugs found and fixed
- **GUI mode: drones fell after ~0.3 s (2026-11-29, reported by the user).** `world.step(render=True)` calls
  `app.update()`, and in Isaac 4.5 that advances physics by another `rendering_dt/physics_dt` (= 50) steps without the rotor
  forces. This only happened with `--gui` (headless runs use `render=False`). Fix: physics always runs with `render=False`, and the
  frame is drawn with `world.render()` (which turns physics off during the update). `fleet.step()` now raises an error if physics
  time advances by anything other than exactly `t_step`. Checked: a GUI run with t_final 8 kept z in [0.993, 1.002] m
  (before the fix it fell to -312 m), and it matched the headless run to within 1.7 cm (motor noise).

## Documented deviations
1. **Look-ahead positions (CAV and `min_distances`).** *(agreed with the user 2026-11-29)* The original calls
   `mav[j].step(states[j][-1], controls[j][-1], time_step)` only to read another drone's next position. Isaac physics
   keeps state and cannot make side-calls like this. For j < i, `states[j]` has already been updated in the same tick, so in the
   original this look-ahead is two steps ahead. The Isaac script uses every drone's real Isaac position after the current tick.
   It affects `x_min` under CAV (`cav=False` in the circles scenario) and the logged `min_distances`.
2. **Integration.** PhysX integrates the rigid body (semi-implicit, 1 ms) instead of scipy RK45 over 0.05 s.
   The wrench is re-evaluated every 1 ms. The errors are quantified above.
3. **Gyroscopic term.** It is applied explicitly as `-w x (I w)` (PhysX's own term is disabled), so the equation is the same as rotorpy's.
4. **Motor lag.** It is solved exactly per 1 ms sub-step, which is more precise than rotorpy's coarse RK45 step (see the table).
5. **Random numbers.** The motor noise has the same distribution, but the random stream is consumed differently
   (in the original, the look-ahead `step` calls also draw noise). Runs are therefore not bit-identical, even with `--seed`.
   Compare them with statistics or with noise off, not number by number.
6. **Wind (currently disabled in the scripts).** In the original, the commented-out wind line inside the per-agent loop sets
   `states[i][-1]["wind"]` just before that drone's `step`. In the Isaac script the fleet steps before that loop, so if
   that line is re-enabled, wind would take effect one tick (0.05 s) later. Fix this before using wind.
7. **Vehicle option.** `--vehicle hummingbird` swaps `crazyflie_params.quad_params` for the Hummingbird parameters
   in memory, for rotorpy and Isaac runs alike. The default is the Crazyflie, as in the original. The hard-coded initial
   `rotor_speeds` 1788.53 (Crazyflie hover) in the script is left unchanged. For the Hummingbird it settles within about 25 ms (motor lag).
8. **Visuals.** Small drones are drawn larger (visual only, no collision, no effect on the physics).
9. **scipy version.** Inside Isaac Sim, `scipy` resolves to Isaac's bundled **scipy 1.10.1** (omni.pip.compute). The rotorpy runs
   with the system python use **scipy 1.15.3**. numpy (1.26.4) and casadi (3.6.7, used by the MPC) are the same in both.
   scipy is used for `Rotation` (SE3Control, the fleet) and `CubicSpline` (only with `with_delay=True`). The circles runs gave
   bit-identical gamma/u in both runtimes. Note: once the MPC depends on the vehicle state (`path_following` or `cav`), the two
   runtimes are a (small) extra source of difference, alongside the simulator.
10. **Quaternion sign.** PhysX may return -q instead of q (the same rotation). The controller is unaffected, but plotted quaternions
   may show sign jumps.
11. **Fleet state check.** `fleet.step()` requires the states passed in (x, v, q, w, rotor_speeds) to be the ones it returned last time,
   because PhysX keeps its own state. `wind` is the only field a caller may change. Scenarios may not set `h`, `time_step`, `A`, `B`, `T`, `wind_duration`, `nx`, `nu`
   (run_scenario.py refuses them), because config.py derives copies of these at import time.

## Found in the original (not changed, same in both simulators)
- With `with_delay=True`, `mpc.solve(...)` in coordination_with_mpc.py is called with 9 arguments, but it takes 10 (`gamma_dot_all` is missing),
  so that path crashes. The Isaac copy keeps it as is, by the no-change rule.
- **Mixed scenario: the drones fall.** From about 34-41 s on, the drones drop far below their paths (to z = -100...-240 m,
  while the paths stay within z = -0.1...0.3 m). This happens in rotorpy and in Isaac, and in the original's own saved runs
  (`plots/K=1_tests/2026-03-18_17-*`, 5 drones: first below -1 m at 33.4-34.3 s). It is a property of the scenario/code,
  not of the simulator. It was not investigated further, because fixing it would mean changing the original.
- **Tunnel trajectories reset the random seed.** `generate_tunnel_trajectories.py` calls `np.random.seed(42)`, which overrides
  `--seed`. Tunnel runs are therefore fully deterministic, and seeds 0/1/2 give bit-identical runs (checked: max |diff| 0).
- **`rotorpy_without_mpc.py` does not run.** Line 68 uses `z`, which is not defined anywhere (`NameError: name 'z' is not defined`,
  checked 2026-12-04 at the baseline, in rotorpy). `config.py` had `z = 1` until commit 49b8eb5 "Clean and refactor"
  removed it; this script was last edited before that. **Not ported, by the user's decision (2026-12-04): it is an old script.**
- **`config.json` of the automated script is misleading.** `coordination_with_mpc_automated.py` writes the `config.py` globals to
  `config.json`, not the per-run parameters (K, num_agents, traj_type). The real values are in `simulation_results.json`.

## Results
### Circles scenario (`scenarios/circles.py`: 3 drones, delays [4.5, 6, 0], t_final 25, plain consensus), 2026-11-29
`tools/compare_runs.py`, with motor noise on (as in the original). Both runs stop at tick 441 (gamma reaches t_final = 25).

| | Crazyflie rotorpy | Crazyflie Isaac | Hummingbird rotorpy | Hummingbird Isaac |
|---|---|---|---|---|
| consensus time | 3.35 s | 3.35 s | 3.35 s | 3.35 s |
| gamma / gamma_dot / u, max diff vs rotorpy | - | 0 | - | 0 |
| position, max / mean diff vs rotorpy | - | 2.03 cm / 0.73 cm | - | 1.19 cm / 0.47 cm |
| min inter-drone distance | 1.158 m | 1.152 m | 1.161 m | 1.159 m |
| wall time | 22 s | 33 s (incl. ~15 s Isaac start-up) | | |

**Why gamma is identical:** in `mpc.py`, the drone's real state enters the MPC only through `path_following` and the CAV
`x_min`, and both are off in this scenario (and were off in the original). So the coordination does not react to the
simulator here, and gamma is the same by construction. The simulator shows up only in the flown positions. A scenario
with `path_following=True` or `cav=True` is needed to test the feedback from the vehicle to the MPC.
For scale: the rotorpy Crazyflie and Hummingbird runs differ from each other by up to 4.9 cm.

### Tunnel, mixed, lissajous: rotorpy vs Isaac, Crazyflie, seeds 0-2 (`tools/overnight_compare.sh`, 2026-12-04)
Full scenario length. Every run finished. Every output folder was checked to belong to its run (scenario values and creation time).
`python3 tools/summarize_batch.py` prints this table:

| scenario | seed | ticks rotorpy / Isaac | consensus [s] rotorpy / Isaac | gamma max diff | gamma_dot max diff | position diff [m] max / mean | min dist [m] rotorpy / Isaac |
|---|---|---|---|---|---|---|---|
| tunnel_sequential | 0 | 1702 / 1702 | 28.05 / 28.05 | 0.0e+00 | 0.0e+00 | 0.025 / 0.0078 | 0.009 / 0.008 |
| tunnel_sequential | 1 | 1702 / 1702 | 28.05 / 28.05 | 0.0e+00 | 0.0e+00 | 0.025 / 0.0078 | 0.009 / 0.008 |
| tunnel_sequential | 2 | 1702 / 1702 | 28.05 / 28.05 | 0.0e+00 | 0.0e+00 | 0.025 / 0.0078 | 0.009 / 0.008 |
| tunnel_competing | 0 | 1424 / 1424 | 31.85 / 31.85 | 0.0e+00 | 0.0e+00 | 0.025 / 0.0077 | 0.177 / 0.196 |
| tunnel_competing | 1 | 1424 / 1424 | 31.85 / 31.85 | 0.0e+00 | 0.0e+00 | 0.025 / 0.0077 | 0.177 / 0.196 |
| tunnel_competing | 2 | 1424 / 1424 | 31.85 / 31.85 | 0.0e+00 | 0.0e+00 | 0.025 / 0.0077 | 0.177 / 0.196 |
| mixed | 0 | 1342 / 1342 | 3.25 / 3.25 | 0.0e+00 | 0.0e+00 | 114.120 / 22.7103 | 0.744 / 1.185 |
| mixed | 1 | 1342 / 1342 | 3.25 / 3.25 | 0.0e+00 | 0.0e+00 | 106.804 / 15.7034 | 1.264 / 1.059 |
| mixed | 2 | 1342 / 1342 | 3.25 / 3.25 | 0.0e+00 | 0.0e+00 | 207.650 / 20.8964 | 1.194 / 1.279 |
| lissajous | 0 | 1691 / 1691 | 15.70 / 15.70 | 0.0e+00 | 0.0e+00 | 0.023 / 0.0074 | 0.001 / 0.002 |
| lissajous | 1 | 1691 / 1691 | 15.70 / 15.70 | 0.0e+00 | 0.0e+00 | 0.022 / 0.0076 | 0.002 / 0.002 |
| lissajous | 2 | 1691 / 1691 | 15.70 / 15.70 | 0.0e+00 | 0.0e+00 | 0.031 / 0.0074 | 0.005 / 0.003 |

- **Coordination identical in every pair:** gamma and gamma_dot max |diff| = 0, and the same consensus time and tick count.
  (With `path_following=False` and `cav=False`, the MPC does not use the vehicle state.)
- **Tunnel and lissajous:** positions agree to within 2.2-3.1 cm (mean 0.7-0.8 cm), the same level as circles (motor noise
  stream + integration). Seeds do not matter for tunnel (see "Found in the original": the seed is reset to 42).
- **Mixed:** the position differences of 100-200 m are NOT a simulator disagreement. The drones fall in both simulators
  (and in the original's own runs) from ~33.5 s on, and after that the two falls differ. Before that they agree like the others:
  up to t = 33 s the max position difference is 1.6-2.3 cm (all seeds), and it first exceeds 5 cm at t = 33.30-33.50 s, as the fall starts.
- Wall time per run: rotorpy 90-485 s, Isaac 90-628 s (tunnel_competing is the slowest: MPC ~0.15 s per solve).

### The original's 2026-03-18 batch (`run_simulations.py`): original vs rotorpy re-run vs Isaac
```bash
cd rotorpy/examples
python3 -u run_scenario.py batch_2026_03_18 run_simulations.py --seed 0                          # rotorpy
~/isaacsim-env/bin/python -u run_scenario.py batch_2026_03_18 run_simulations_isaac.py --seed 0  # Isaac
python3 ../../tools/compare_batch0318.py <original K=1_tests dir> ../../tools/logs/batch0318_rotorpy.log ../../tools/logs/batch0318_isaac.log
```
- The batch is circular and mixed, with 5/10/15 drones and K = 1/5/10/25 (24 runs). **It stops at run 17 (mixed, 10 drones) in the
  original too:** `generate_mixed_trajectories()` always returns 6 paths, so with 10 drones the MPC indexes past the list
  (`IndexError` in `mpc.F_i0`). The original's saved runs are exactly the 16 runs before that point. The Isaac batch stops at the same run.
  (Isaac exits with code 0 even after this error, so check the log, not the exit code.)
- **Coordination: gamma is bit-identical (max |diff| 0) in all 16 runs**, between the original's saved March runs and Isaac, and
  between the rotorpy re-run and Isaac. Consensus times and tick counts are identical in all three.
- Positions, rotorpy re-run vs Isaac (same seed): circular max 2.3-3.1 cm, mean 0.74-0.78 cm. Mixed: the drones fall in both from
  ~33 s on (see "Found in the original"); up to t = 33.0 s the max difference is 2.0-3.4 cm, and it first exceeds 5 cm at
  t = 33.00-33.40 s, as the fall starts. (The table's mixed maxima of 15-25 cm are measured up to the first drop below -0.5 m.)
  The original's March runs had no seed, so their positions are not compared number by number.
- Wall time: rotorpy 132 min, Isaac 36 min for the 16 runs (both ran alongside other jobs). Isaac is faster mainly because the
  original integrates every other drone again (`mav[j].step(...)`) just to read its position, n^2 integrations per tick, while
  Isaac reads the positions directly (deviation 1).

| traj | drones | K | ticks orig / rotorpy / Isaac | consensus [s] orig / rotorpy / Isaac | gamma max diff: orig-rotorpy, rotorpy-Isaac, orig-Isaac | position diff rotorpy-Isaac [m] max / mean (before any drone < -0.5 m) |
|---|---|---|---|---|---|---|
| circular | 5 | 1 | 1335 / 1335 / 1335 | 26.95 / 26.95 / 26.95 | 0.0e+00, 0.0e+00, 0.0e+00 | 0.027 / 0.0075 |
| circular | 5 | 5 | 1339 / 1339 / 1339 | 6.55 / 6.55 / 6.55 | 0.0e+00, 0.0e+00, 0.0e+00 | 0.026 / 0.0078 |
| circular | 5 | 10 | 1342 / 1342 / 1342 | 5.45 / 5.45 / 5.45 | 0.0e+00, 0.0e+00, 0.0e+00 | 0.023 / 0.0075 |
| circular | 5 | 25 | 1342 / 1342 / 1342 | 4.85 / 4.85 / 4.85 | 0.0e+00, 0.0e+00, 0.0e+00 | 0.024 / 0.0077 |
| circular | 10 | 1 | 1328 / 1328 / 1328 | 11.35 / 11.35 / 11.35 | 0.0e+00, 0.0e+00, 0.0e+00 | 0.031 / 0.0076 |
| circular | 10 | 5 | 1335 / 1335 / 1335 | 5.70 / 5.70 / 5.70 | 0.0e+00, 0.0e+00, 0.0e+00 | 0.027 / 0.0076 |
| circular | 10 | 10 | 1339 / 1339 / 1339 | 4.80 / 4.80 / 4.80 | 0.0e+00, 0.0e+00, 0.0e+00 | 0.023 / 0.0078 |
| circular | 10 | 25 | 1340 / 1340 / 1340 | 3.75 / 3.75 / 3.75 | 0.0e+00, 0.0e+00, 0.0e+00 | 0.024 / 0.0075 |
| circular | 15 | 1 | 1328 / 1328 / 1328 | 6.35 / 6.35 / 6.35 | 0.0e+00, 0.0e+00, 0.0e+00 | 0.025 / 0.0074 |
| circular | 15 | 5 | 1336 / 1336 / 1336 | 5.40 / 5.40 / 5.40 | 0.0e+00, 0.0e+00, 0.0e+00 | 0.025 / 0.0076 |
| circular | 15 | 10 | 1338 / 1338 / 1338 | 4.45 / 4.45 / 4.45 | 0.0e+00, 0.0e+00, 0.0e+00 | 0.024 / 0.0075 |
| circular | 15 | 25 | 1339 / 1339 / 1339 | 3.65 / 3.65 / 3.65 | 0.0e+00, 0.0e+00, 0.0e+00 | 0.024 / 0.0076 |
| mixed | 5 | 1 | 1335 / 1335 / 1335 | 26.95 / 26.95 / 26.95 | 0.0e+00, 0.0e+00, 0.0e+00 | 0.248 / 0.0083 (until t = 33.20 s) |
| mixed | 5 | 5 | 1339 / 1339 / 1339 | 6.55 / 6.55 / 6.55 | 0.0e+00, 0.0e+00, 0.0e+00 | 0.149 / 0.0079 (until t = 33.40 s) |
| mixed | 5 | 10 | 1342 / 1342 / 1342 | 5.45 / 5.45 / 5.45 | 0.0e+00, 0.0e+00, 0.0e+00 | 0.206 / 0.0079 (until t = 33.55 s) |
| mixed | 5 | 25 | 1342 / 1342 / 1342 | 4.85 / 4.85 / 4.85 | 0.0e+00, 0.0e+00, 0.0e+00 | 0.218 / 0.0074 (until t = 33.55 s) |
- The Isaac batch runs all its runs in one process; `tools/test_isaac_rerun.py` shows that a repeated run in the same process
  is bit-identical to the first (PASS).

## Isaac-native variant: Pegasus Simulator (added 2026-11-29, chosen by the user)
**Not the faithful port.** Here the vehicle model AND the low-level controller are Pegasus's, so the flown trajectories
are not directly comparable with rotorpy. The MPC, the trajectories and the coordination loop are unchanged.

- Pegasus Simulator **v4.5.1** (made for Isaac Sim 4.5), unmodified, cloned to `~/PegasusSimulator`
  (`git clone --branch v4.5.1 https://github.com/PegasusSimulator/PegasusSimulator.git ~/PegasusSimulator`).
  It is loaded as a Kit extension from that folder (`rotorpy/rotorpy/vehicles/pegasus_multirotor.py`). Its `setup.py` is not run,
  so no Isaac `.kit` file is patched. Override the location with `PEGASUS_ROOT=...`.
- **Vehicle:** the 3DR Iris (`assets/Robots/Iris/iris.usd`, bundled with Pegasus). It is a PhysX articulation (body 1.5 kg + rotors
  = **1.619 kg total**). Pegasus applies thrust k*w^2 at each rotor, a yaw moment and linear drag at every physics step (500 Hz). There is no motor lag.
- **Controller:** Pegasus `examples/utils/nonlinear_controller.py` NonlinearController (geometric tracking + integral term),
  with its own default gains, and it assumes **m = 1.5 kg**. It is fed the same reference that SE3Control gets in the original
  (`flats[k][-1]`, the rotorpy flat output at the drone's gamma), held for one tick, as a one-row "trajectory" in its own CSV
  format. Its `update()` runs unchanged. SE3Control is still evaluated and logged by the unchanged loop, but it does not fly the drones.
- The initial velocity is set from the original x0 (on the path, at path speed). Wind is not modelled in this variant.

Run: `~/isaacsim-env/bin/python -u run_scenario.py circles coordination_with_mpc_pegasus.py [--gui]`
(`--vehicle` has no effect here; the vehicle is always the Iris.)

### Circles results (headless, 2026-11-29)
| | rotorpy | faithful Isaac port | Pegasus variant |
|---|---|---|---|
| consensus time | 3.35 s | 3.35 s | 3.35 s |
| gamma / u vs rotorpy | - | identical | identical (the MPC does not see the vehicle in this scenario) |
| tracking error after 5 s, mean per drone | 2.1 / 4.5 / 6.5 cm | 2.0 / 4.4 / 6.3 cm | 3.7 / 8.8 / 15.1 cm |
| tracking error after 5 s, max | 9.3 cm | 9.2 cm | 27.6 cm |
| z range after 5 s | 0.997-1.002 m | 0.997-1.002 m | 0.930-0.997 m |

- Pegasus flies low because the real mass (1.619 kg) is 8% above what its controller assumes (1.5 kg). Its integral term
  corrects this only slowly. This is Pegasus as shipped; it was not tuned.
- In all three, the large errors in the first ~5 s come from the original loop: the reference velocity (`x_dot` of
  `trajectory.update(gamma)`) is not scaled by gamma_dot, so the drones lag while gamma_dot is far from 1 (up to 2 here).
- GUI mode was checked (t_final 8): the same behaviour as headless.

## Simple city environment (`--env city`, added 2026-11-29)
`rotorpy/rotorpy/isaac_envs/city.py` builds a procedural city from boxes. It is static scenery only.
- A street grid (4 m streets, a 14 m pitch, avenues along x = 0 and y = 0), **82 buildings** of 6-30 m (taller towards the centre)
  on raised blocks, and a fixed seed (the same city every run).
- A clear **plaza of radius 5.5 m** around the origin (the circles scenario: radius <= 3.9 m, so a margin of >= 1.6 m). Buildings stand
  all around it, including in the 4 blocks next to the origin. A building is left out if its footprint would reach into the
  plaza or within 1.5 m of any start position.
- Buildings and the ground have static collision shapes. The faithful-port drones have **no** collision shapes (they would fly through a
  building). The Pegasus Iris has collision shapes.
- Works with both fleets: `... coordination_with_mpc_isaac.py --env city [--gui]` and `... coordination_with_mpc_pegasus.py --env city [--gui]`.
- Check (82-building version): the Pegasus circles run in the city is bit-identical to the run without it (gamma and positions).
- Check (first, 74-building version): the circles runs with and without the city give identical gamma. The Pegasus runs (no random noise) are **bit-identical**, positions included.
  The faithful-port runs differ by 2 cm (motor noise, the same as between two runs without the city). The GUI was checked with Pegasus + city.
- Pictures (`tools/render_env.py city`): `docs/images/city_aerial.png`, `docs/images/city_drones.png`.

## Real city from OpenStreetMap (`--env osm_<name>`, added 2026-11-29, chosen by the user)
- `tools/fetch_osm.py <name> [LAT LON [RADIUS]]` downloads the buildings, roads and parks around a point (Overpass API) and saves
  them in local metres to `rotorpy/rotorpy/isaac_envs/data/osm_<name>.json`, so runs are offline and reproducible.
  Preset `bryant_park` = Bryant Park lawn, Midtown Manhattan (40.75362, -73.98317), radius 300 m, fetched 2026-11-29.
- `rotorpy/rotorpy/isaac_envs/osm_city.py` builds it: footprints extruded to the mapped height (184 of 229 buildings have a
  `height` tag, 2 have `building:levels`, **43 have no height -> deterministic 10-28 m stand-in**). The facades are generated
  window textures (glass tower / stone / limestone / brick, chosen by height and OSM material) with a ground-floor storefront
  band. Roads use their mapped (or default) widths. Parks are green areas. The sky is a real HDR image (Poly Haven CC0, served by NVIDIA,
  downloaded once to `~/.cache/isaac_coordination`; without network the dome light is plain).
- A building is removed if it reaches within 5.5 m of the origin or of any start position (Bryant Park: 0 removed;
  the nearest building is 30.2 m away). Buildings and the ground have static collision shapes.
- Limits (honest): flat roofs, no trees/street furniture, no building courtyards (OSM multipolygons are skipped), and
  facades are repeating textures, not the real facades. The far horizon shows the sky photo's own landscape.
- Checks: circles in `osm_bryant_park`. Pegasus is **bit-identical** to its run without the city. The faithful port has identical gamma, and its positions
  differ by 2 cm (motor noise). The GUI was checked. Pictures: `docs/images/osm_bryant_park_*.png`.
- Map data (c) OpenStreetMap contributors, available under the Open Database License (ODbL 1.0).

## Fixed-wing variant (added 2026-12-04, user request: "use uav fixed wing models and isaac sim physics")
`coordination_with_mpc_fixedwing.py` (copy of `coordination_with_mpc.py`; every changed line marked `# ISAAC:`).
**The MPC, `config.py`, the trajectories and the coordination loop are unchanged.** Only the vehicle and its low-level
controller differ. **The results are NOT directly comparable with rotorpy**: this is a different kind of vehicle, not a port.

```bash
cd rotorpy/examples
~/isaacsim-env/bin/python -u run_scenario.py circles coordination_with_mpc_fixedwing.py [--gui] [--fw_scale K --fw_time TAU]
python3 ../../tools/fixedwing_report.py plots/<run>      # fixedwing_tracks.png, fixedwing_errors.png + summary
```

What it is
- **Aircraft:** Aerosonde UAV (11 kg, 2.9 m span), model of Beard & McLain, *Small Unmanned Aircraft* (2012), with the parameters of
  `randybeard/mavsim_public` `aerosonde_parameters.py` (fetched 2026-12-04): nonlinear lift with stall blending, drag polar,
  stability and control derivatives, motor/propeller model (`rotorpy/rotorpy/vehicles/fixedwing_aerosonde.py`).
- **Physics:** a PhysX rigid body per aircraft (full inertia incl. Jxz, as principal moments + axes). The aerodynamic and propeller
  wrench is evaluated at every 1 ms PhysX step from the PhysX state. Gravity comes from PhysX, and `w x Jw` is added explicitly
  (as for the quadrotor). `rotorpy/rotorpy/vehicles/isaac_fixedwing.py`.
- **Autopilot (100 Hz):** successive loop closure from the same book (course->roll->aileron, altitude->pitch->elevator,
  airspeed->throttle, sideslip->rudder). Gains come from the book's formulas at 25 m/s, with two changes found by testing:
  roll-rate gain clamped at 0 (the formula gives a negative gain for this airframe and overshoots the bank limit), and
  integrators only active near the target (no wind-up). Guidance: the commanded velocity is the reference velocity plus
  0.15/s times the position error; the speed is limited to 21-30 m/s.
- **`FixedWingReference`** stands in for SE3Control: it passes on the path point at gamma and the reference velocity
  `x_dot(gamma) * gamma_dot`. gamma_dot is estimated from consecutive gammas, which lags the MPC by one tick; at the start
  it is 1 exactly, as in `x0_gamma`.

Deviations needed for a fixed-wing (all unavoidable, none touches the MPC or the coordination)
1. **Similarity scaling** *(approved by the user 2026-12-04)*. The missions are drone-sized (paths of a few metres at 0.4-2 m/s). A fixed-wing needs 21-30 m/s and
   turns of tens of metres. The aircraft fly a copy that is `scale` times larger and `time_scale` times slower. The fleet takes
   and returns everything in mission units, so the MPC (whose phi() costs use distances between the ORIGINAL paths, du11 = 60 m)
   sees exactly what it sees in rotorpy. The scale is chosen by `tools/fixedwing_scaling.py`: the fastest path flies at 27 m/s,
   and a loiter loop (78 m at 21 m/s) is at most 20 % of the smallest path size.
2. **Start state.** A fixed-wing cannot start from the hover state the script builds (`q` = identity, rotor speeds). It starts
   in trimmed level flight at the scaled start point, heading along its path.
3. **State fields.** `rotor_speeds` holds the propeller speed repeated 4 times, to keep the dict shape the script merges. `wind` is 0.
4. **Speed envelope.** When a reference asks for less than 21 m/s, the aircraft loops around it (loiter). When it asks for more
   than 30 m/s, the aircraft falls behind. Both are reported, not hidden.

What a fixed-wing cannot fly
- **tunnel_sequential / tunnel_competing / mixed:** the paths start on the ground (z = 0) and stop (speed 0), i.e. take-off and
  hover. The script refuses them unless `--fw_scale/--fw_time` are given.
- **circles:** all three circles have the same angular rate, so the outer one needs 2.6x the speed of the inner one (1.10 vs
  0.42 m/s). The Aerosonde has 1.43x (21-30 m/s). So the inner aircraft always loiters.

Checks
- `tools/validate_fixedwing.py` (no Isaac): trim at 18/25 m/s with residual < 1e-13 (35 m/s cannot be trimmed: throttle
  saturates, hence Va_max = 30). 2 s open loop at trim: altitude change 1.3 cm. Autopilot steps (course +90 deg, altitude
  +20 m, airspeed 25->30 m/s) settle in about 10 s, with 1.4 m altitude overshoot and a peak bank of 40 deg (limit 35).
- **The coordination is identical:** the circles fixed-wing run vs the earlier quadrotor circles run (`plots/2026-11-29_16-32-29`):
  gamma, gamma_dot and u max |diff| = **0** over all 441 ticks, consensus 3.35 s in both. (With `path_following=False` the MPC does
  not use the vehicle state, so this must hold, and it does.)

### Results (seed 0, Va_min 21 m/s; `python3 tools/fixedwing_report.py <run>` gives these numbers and two plots)
Bug found and fixed on the way: with Va_min = 18 m/s, an aircraft the MPC holds back (gamma_dot ~ 0) loiters at 18 m/s, the elevator
saturates (94 % of the time) and it sinks 1.2 m/s (lissajous: -500 m in 7 minutes). Reproduced outside Isaac at the same rate.
With Va_min = 21 m/s it holds altitude (loiter check in `tools/validate_fixedwing.py`: PASS). All results below use 21 m/s.

**Circles** (`plots/2026-12-04_13-07-00`; scale 259.5, time 10.58: circles of 389-1012 m, a 233 s flight). Coordination identical to the
quadrotor run (gamma max |diff| 0, consensus 3.35 s). Altitude 258-260 m (reference 259.5 m) for all aircraft.
| aircraft | path speed at gamma_dot = 1 | tracking error, mission m (max / mean of 2nd half) | what happens |
|---|---|---|---|
| 0 (inner) | 10.3 m/s (< 21) | 0.452 / 0.294 | loiter loops all the way round |
| 1 (middle) | 18.7 m/s (< 21) | 0.559 / 0.480 | weaves (S-turns) to lose ground speed |
| 2 (outer) | 27.0 m/s | 2.370 / 0.057 | cuts inside while the catch-up asks > 30 m/s, then on the circle |

Minimum distance between aircraft: 1.065 mission m (quadrotors: 1.085 m).

**Lissajous** (`plots/2026-12-04_14-35-32`; scale 486.6, time 36.78: figure-eights about 7.8 x 0.8 km, a 52 min flight, 49 min wall time).
Coordination identical to the quadrotor run (`plots/2026-12-04_11-23-04`: gamma, gamma_dot, u max |diff| 0, consensus 15.70 s).
Altitude 972-974 m (reference 973.2 m) for all aircraft.
- Max tracking error 4.4-4.6 mission m for aircraft 0-2 at t = 4-7.5 s: the start-up catch-up asks them for > 30 m/s.
- After t = 25 s, all four aircraft stay within 0.36-0.44 mission m (mean 0.16 = the predicted loop size). They fly the long legs
  cleanly and loop at the ends, where the path speed falls below 21 m/s (52-64 % of the time).
- **Minimum distance 0.004 mission m (about 2 m):** all four paths cross at the centre at the same altitude, so the aircraft nearly
  collide there. The quadrotors do the same (0.001-0.005 m in rotorpy and Isaac): the scenario has collision avoidance off (`cav=False`).


## Isaac Sim viewport videos

`tools/record_isaac_video.sh <scenario>` runs a scenario in the Isaac Sim GUI and saves the viewport (RTX render, one frame
per MPC tick, 20 fps = real time) to `videos/isaac_<scenario>.mp4`. Recording is switched on by the environment variable
`ISAAC_RECORD_DIR` in `IsaacMultirotorFleet` and is visual only (follow camera, dark grid ground, trail spheres): the recorded
circles, tunnel_sequential and tunnel_competing runs (seed 0, 2026-12-04) are bit-identical to the unrecorded Isaac runs
(gamma and positions, max difference 0). Published copies: `results/isaac_gui/`.
