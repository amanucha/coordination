"""Lissajous trajectories, plain consensus.
NOTE (ISAAC PORT): the original work has NO saved lissajous run, so these values are a choice made for the
port, not the author's: config.py (baseline 7ed13a9) with traj_type='lissajous' and the sequential cost
turned off (plain consensus, like the circles/mixed presets). Lissajous width/length/a/b come from config.py."""
VALUES = dict(
    traj_type="lissajous",
    num_agents=4,
    delays=[0, 3, 7, 31],
    t_final=100,
    sequential=False,
    competing=False,
    cav=False,
    path_following=False,
    communication_is_disturbed=False,
    with_delay=False,
    stop_at_consensus=False,
)
