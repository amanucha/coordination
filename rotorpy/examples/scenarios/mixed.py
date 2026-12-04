"""Mixed trajectories, plain consensus, 4 agents, main script (coordination_with_mpc.py).
CORRECTION 2026-12-04: the original work has NO run like this. Its saved mixed runs (plots/K=1_tests) were made by
the AUTOMATED batch (run_simulations.py: 5 agents, K = 1/5/10/25); their config.json records only the config.py
globals, which is where these values come from. To reproduce those runs use scenarios/batch_2026_03_18.py with
run_simulations(_isaac).py. Note: in this scenario the drones fall far below the paths from ~34-41 s on, in rotorpy
AND in Isaac, and in the original saved runs too (see PORTING.md)."""
VALUES = dict(
    traj_type="mixed",
    num_agents=4,
    delays=[4.5, 6, 0, 3.5, 2.5, 5, 3.5, 6, 2, 4, 5.5, 1, 6, 3.5, 2, 5.5, 3.8, 5.7, 3.3, 0, 4.2, 0.5, 1.2, 3.2,
            0, 5.7, 2.5, 6.2, 1.8, 4.3, 5.8, 1.2, 6.5, 3.4, 2.6, 5.6, 0.9, 0, 3.4, 0],
    t_final=70,
    sequential=False,
    competing=False,
    sequential_parameter=4,
    world_limits=[-60, 60, -60, 60, -60, 60],
    cav=False,
    path_following=False,
    communication_is_disturbed=False,
    with_delay=False,
    stop_at_consensus=False,
)
