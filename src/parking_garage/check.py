"""Offline checks of the recorded map, geometry and steering limits."""

import pickle
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from steering import RMIN, validate

ROOT = Path(__file__).resolve().parent
DATA = ROOT / "data"
world = ET.parse(ROOT / "garage.world")
names = [m.get("name") for m in world.findall(".//model")]
assert sum("_column_" in n for n in names) == 24
assert sum("_parked_" in n for n in names) == 28
assert (
    len(
        [
            c
            for c in world.findall(".//collision")
            if c.get("name").startswith("barrier")
        ]
    )
    == 12
)
assert "B1_to_B2" in names
route = np.loadtxt(DATA / "route.csv", delimiter=",")
with open(DATA / "garage.pickle", "rb") as f:
    grid = pickle.load(f)
validate(route, grid, 4.0)
assert abs(route[0, 2]) < 0.2 and abs(route[-1, 2] + 2.7) < 0.2
assert np.max(abs(np.diff(route[:, 2]))) < 0.08
assert np.linalg.norm(route[-1, :2] - [29, 3.4]) < 0.01
assert (
    np.max(
        np.abs(
            np.diff(route[:, 3]) / np.linalg.norm(np.diff(route[:, :2], axis=0), axis=1)
        )
    )
    < 1 / RMIN
)
bad = route.copy()
bad[len(route) // 2, 4] = 1.01 / RMIN
try:
    validate(bad, grid, 4.0)
except ValueError:
    pass
else:
    raise AssertionError("Excessive curvature was accepted")
print(
    "PASS B1 to B2: world, endpoints, curvature, traversability and sampled footprint"
)
