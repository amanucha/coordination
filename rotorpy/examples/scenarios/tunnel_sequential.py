"""Tunnel, sequential cost: the run the original work saved as
plots/2026-03-23_15-58-27_sequential_final_final (rotorpy_coordination). Its config.json is identical to
config.py at the baseline tag (7ed13a9), so this preset only restates those values explicitly."""
VALUES = dict(
    traj_type="tunnel",
    num_agents=4,
    delays=[0, 3, 7, 31],
    t_final=100,
    sequential=True,
    competing=False,
    sequential_parameter=-3,
    s_star1_sequential=0,
    s_star2_sequential=85,
    cav=False,
    path_following=False,
    communication_is_disturbed=False,
    with_delay=False,
    stop_at_consensus=False,
)
