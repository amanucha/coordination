"""Concentric circles: 3 drones on circles of radius radius*(1.2*i + 1.5) at z = 1 m
(CircularTraj branch of generate_trajectories() in coordination_with_mpc.py), plain consensus
(no sequential / competing cost), full communication, no CAV, no delay.
The delays are the first three of the saved circular runs (plots/K=1_tests/*/config.json)."""
import numpy as np

VALUES = dict(
    traj_type="circular",
    num_agents=3,
    delays=[4.5, 6.0, 0.0],
    t_final=25.0,
    sequential=False,
    competing=False,
    cav=False,
    path_following=False,
    communication_is_disturbed=False,
    with_delay=False,
    stop_at_consensus=False,
    radius=1,
    freq=np.pi / 70,
)
