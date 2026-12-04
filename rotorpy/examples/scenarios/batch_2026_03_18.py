"""The batch the original work ran on 2026-03-18 with run_simulations.py (rotorpy_coordination,
plots/K=1_tests/*: circular and mixed, 5/10/15 agents, K = 1/5/10/25; the per-run values are in each
simulation_results.json). run_simulations.py sets K, num_agents and traj_type per run; everything else comes
from config.py. These are the config.py globals recorded in those runs' config.json (t_final 70, the long delays
list, world_limits +-60, no sequential/competing cost).
Use with run_simulations.py / run_simulations_isaac.py:
    run_scenario.py batch_2026_03_18 run_simulations_isaac.py --seed 0"""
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
