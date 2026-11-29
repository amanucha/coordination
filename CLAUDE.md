# isaacsim_coordination: rules

This repo ports the simulations of `amanucha/rotorpy_coordination` (branch `sequential`, tag `rotorpy-baseline` = 7ed13a9) from the rotorpy simulator to NVIDIA Isaac Sim 4.5.

## Hard rules
1. **Only the simulator changes.** Do not modify the MPC (`rotorpy/rotorpy/mpc.py`), `config.py`, trajectories, controllers (SE3Control), wind models, the coordination logic (gamma updates, Laplacian, consensus check, communication disturbance, delays, CAV `x_min` switching) or the plotting/output code.
2. **Original files are never edited.** The Isaac port only *adds* files. New example scripts are line-for-line copies of the originals, and every changed line is marked `# ISAAC:`.
3. **Every deviation is documented** in `PORTING.md` and reported to the user. Nothing is hidden.
4. **Before every commit**, run `tools/check_algorithms_unchanged.sh`. It must print `OK`. Report the result honestly.
5. **Honesty:** inspect and double-check (logs, outputs, diffs) before reporting or answering anything. Say plainly what failed or is unverified.
6. Push progress to GitHub (`origin` = amanucha/isaacsim_coordination) as the work goes.

## Isaac Sim notes
- Python: `/home/anna/isaacsim-env/bin/python`
- Always pass `--/rtx/verifyDriverVersion/enabled=false` (a false positive for driver 535.309).
- Do not use `add_default_ground_plane()` (it needs the network). Use a local `FixedCuboid`.
- To stop: Ctrl+\ or `pkill -9 -f "isaacsim-env/bin/pytho[n]"`.
