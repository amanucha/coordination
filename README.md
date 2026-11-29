# coordination: rotorpy_coordination on Isaac Sim

The multi-drone MPC coordination simulations from [rotorpy_coordination](https://github.com/amanucha/rotorpy_coordination),
with NVIDIA Isaac Sim 4.5 (PhysX) as the simulator. The MPC, the coordination logic, the trajectories and the controller are
byte-identical to the original (`tools/check_algorithms_unchanged.sh`). Only the vehicle simulator changes.

Quick start (circles scenario):
```bash
cd rotorpy/examples
~/isaacsim-env/bin/python -u run_scenario.py circles coordination_with_mpc_isaac.py --gui
```
See [PORTING.md](PORTING.md) for how it works, the validation numbers, all deviations from the original, and the plan.
