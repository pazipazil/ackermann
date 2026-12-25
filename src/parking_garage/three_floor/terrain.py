"""Three parking decks. Use the DAE for ramp geometry, the PCD for free space."""

from pathlib import Path
import xml.etree.ElementTree as ET
from dataclasses import dataclass
import numpy as np
from scipy.ndimage import distance_transform_edt

ROOT = Path(__file__).resolve().parent
LEVELS = np.array([0.0, 2.3516, 4.7032])
RES = 0.05
ORIGIN = np.array([-20.0, -16.0])
SHAPE = (800, 640)


@dataclass
class Ramp:
    entry: np.ndarray
    exit: np.ndarray
    width: float

    @property
    def heading(self):
        return 0.0 if self.exit[0] > self.entry[0] else np.pi

    def height(self, x):
        return self.entry[2] + (x - self.entry[0]) * (self.exit[2] - self.entry[2]) / (
            self.exit[0] - self.entry[0]
        )


def ramps():
    doc = ET.parse(ROOT / "parking_garage/meshes/parking_garage.dae")
    vertices = np.fromstring(doc.find(".//{*}float_array").text, sep=" ").reshape(-1, 3)
    t = np.fromstring(doc.find(".//{*}matrix").text, sep=" ").reshape(4, 4)
    vertices = vertices @ t[:3, :3].T + t[:3, 3] - [0, 0, 0.078]
    ids = np.vstack(
        [
            np.fromstring(e.find("{*}p").text, sep=" ", dtype=int).reshape(-1, 9)[
                :, ::3
            ]
            for e in doc.findall(".//{*}triangles")
        ]
    )
    road = {}
    for face in vertices[ids]:
        n = np.cross(face[1] - face[0], face[2] - face[0])
        if n[2] > 20 and np.ptp(face[:, 2]) > 2 and np.ptp(face[:, 1]) > 2:
            key = (
                np.argmin(abs(LEVELS - face[:, 2].min())),
                np.sign(face[:, 1].mean()),
            )
            road.setdefault(key, []).extend(face)
    result = []
    for (level, _), points in sorted(road.items()):
        p = np.array(points)
        y = (p[:, 1].min() + p[:, 1].max()) / 2
        x1 = p[p[:, 2].argmin(), 0]
        x2 = p[p[:, 2].argmax(), 0]
        result.append(
            Ramp(
                np.array([x1, y, LEVELS[level]]),
                np.array([x2, y, LEVELS[level + 1]]),
                np.ptp(p[:, 1]),
            )
        )
    return result


def select(reference, count=2):
    # Extract the two crossings (including their side) from the PCT solution.
    z = reference[:, 2]
    if not np.isfinite(reference).all() or np.any(np.maximum.accumulate(z) - z > 0.22):
        raise ValueError("Invalid or reversing height profile")
    available = ramps()
    chosen = []
    for i in range(count):
        mid = reference[
            (reference[:, 2] > LEVELS[i] + 0.55)
            & (reference[:, 2] < LEVELS[i + 1] - 0.55)
        ]
        if len(mid) < 3:
            raise ValueError("Missing PCT ramp transition")
        r = min(
            (r for r in available if r.entry[2] == LEVELS[i]),
            key=lambda r: abs(r.entry[1] - np.median(mid[:, 1])),
        )
        if np.any(abs(r.entry[1] - mid[:, 1]) > r.width / 2) or np.any(
            abs(mid[:, 2] - r.height(mid[:, 0])) > 0.2
        ):
            raise ValueError("PCT transition outside ramp")
        chosen.append(r)
    return chosen


def clearance(points, level, links):
    # Extend each landing slightly onto its ramp so both axles can straddle the seam.
    x, y, z = points.T
    surface = np.full_like(z, LEVELS[level])
    for ramp in links:
        for end in (ramp.entry, ramp.exit):
            if abs(end[2] - LEVELS[level]) > 0.1:
                continue
            along = (x - end[0]) * np.sign(ramp.entry[0] + ramp.exit[0] - 2 * end[0])
            strip = (abs(y - end[1]) < ramp.width / 2) & (along >= 0) & (along < 2.4)
            surface[strip] = ramp.height(x[strip])
    cells = np.rint((points[:, :2] - ORIGIN) / RES).astype(int)
    supported = np.zeros(SHAPE, bool)
    blocked = np.zeros(SHAPE, bool)
    supported[tuple(cells[abs(z - surface) < 0.085].T)] = True
    blocked[tuple(cells[(z - surface > 0.105) & (z - surface < 0.84)].T)] = True
    free = (distance_transform_edt(~supported) * RES < 0.17) & ~blocked
    return distance_transform_edt(free) * RES
