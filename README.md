# coordination: rotorpy_coordination on Isaac Sim

The multi-drone MPC coordination simulations from [rotorpy_coordination](https://github.com/amanucha/rotorpy_coordination),
with NVIDIA Isaac Sim 4.5 (PhysX) as the simulator. The MPC, the coordination logic, the trajectories and the controller are
byte-identical to the original (`tools/check_algorithms_unchanged.sh`). Only the vehicle simulator changes.

Quick start (circles scenario):
```bash
cd rotorpy/examples
~/isaacsim-env/bin/python -u run_scenario.py circles coordination_with_mpc_isaac.py --gui
```
Isaac-native variant (Pegasus Iris drone + Pegasus controller, needs `~/PegasusSimulator` at tag v4.5.1):
```bash
~/isaacsim-env/bin/python -u run_scenario.py circles coordination_with_mpc_pegasus.py --gui
```
Simple city environment (add `--env city` to either command):

![city](docs/images/city_aerial.png)

See [PORTING.md](PORTING.md) for how it works, the validation numbers, all deviations from the original, and the plan.
