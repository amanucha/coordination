"""Tunnel, competing cost: the run the original work saved as
plots/2026-03-22_19-08-10_competing_final (rotorpy_coordination). Its config.json differs from config.py
(baseline 7ed13a9) only in sequential=False, competing=True, sequential_parameter=-8."""
VALUES = dict(
    traj_type="tunnel",
    num_agents=4,
    delays=[0, 3, 7, 31],
    t_final=100,
    sequential=False,
    competing=True,
    sequential_parameter=-8,
    s_star1_competing=0,
    s_star2_competing=85,
    cav=False,
    path_following=False,
    communication_is_disturbed=False,
    with_delay=False,
    stop_at_consensus=False,
)
