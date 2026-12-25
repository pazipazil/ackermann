"""Regression checks on the saved RViz run and the new uphill planner."""

import pickle

import numpy as np

from plan import DATA, SHIFT, plan
from steering import RMIN, optimize, validate


def check():
    with open(DATA / "garage.pickle", "rb") as f:
        grid = pickle.load(f)
    log = np.loadtxt(DATA / "trial/rviz_run.csv", delimiter=",", skiprows=1)
    detour = np.loadtxt(DATA / "trial/rviz_route.csv", delimiter=",")
    validate(detour, grid, SHIFT)
    assert log[0, 3] < -2.4 and abs(log[-1, 3]) < 0.2
    assert log[-1, 8] > 0 and np.max(log[:, 5]) < 0.15
    assert np.linalg.norm(detour[-1, :2] - log[-1, 1:3]) < 0.13
    assert np.max(abs(log[:, 7] / log[:, 6])) <= 1 / RMIN
    assert np.min(abs(log[abs(log[:, 1] - 15) < 0.5, 2])) > 0.75
    start = log[0, 1:4]
    goal = detour[-1, :3]
    raw = plan(grid, start, goal, save=False)
    path = optimize(raw, start, goal, grid, SHIFT)
    assert np.all(np.diff(path[:, 0]) < 0)
    assert abs(path[-1, 2] - path[0, 2] - 2.7) < 0.2
    for barrier in [(14.0, 16.0, -4.0, 4.0), (14.0, 16.0, -0.32, 0.32)]:
        try:
            avoid = optimize(raw, start, goal, grid, SHIFT, barriers=[barrier])
        except ValueError:
            if barrier[3] < 1:
                raise
        else:
            assert (
                barrier[3] < 1
                and np.min(abs(avoid[abs(avoid[:, 0] - 15) < 0.5, 1])) > 0.85
            )
    print(
        "PASS: recorded RViz ascent, live PCT search, turn limits, detour and blocked lane"
    )


if __name__ == "__main__":
    check()
