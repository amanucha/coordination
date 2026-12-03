"""Mixed trajectories, plain consensus: the runs the original work saved under plots/K=1_tests/
(e.g. 2026-03-18_17-48-16_finish_k=1, rotorpy_coordination). Values copied from that config.json:
4 agents, t_final 70, the long delays list (only the first 4 are used), world_limits +-60, sequential_parameter 4."""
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
