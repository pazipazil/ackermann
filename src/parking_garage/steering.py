"""Conservative curvature-constrained forward spline for the ramp corridor."""

import xml.etree.ElementTree as ET
from math import tan
from pathlib import Path

import numpy as np
import yaml
from scipy.interpolate import CubicSpline
from scipy.optimize import minimize

ROBOT = Path(__file__).resolve().parent.parent / "ackermann_robot"
config = yaml.safe_load((ROBOT / "config/ackermann_controllers_ekf.yaml").read_text())
ctrl = config["ackermann_steering_controller"]["ros__parameters"]
L = ctrl["wheelbase"]
TRACK = ctrl["front_wheel_track"]
joint = ET.parse(ROBOT / "xacro/control_ekf.xacro").find(
    ".//joint[@name='left_steering_joint']"
)
ANGLE = min(abs(float(v.text)) for v in joint.findall("command_interface/param"))
RMIN = L / tan(ANGLE) + TRACK / 2


def optimize(raw, start, goal, data, shift, *, heading=np.pi, barriers=()):
    uphill = start[0] > goal[0]
    if uphill:
        raw = raw[::-1]
        start, goal = goal, start
    end_slope = tan(heading) if uphill else tan(np.deg2rad(48))
    # y(x) is single-valued on this garage traverse. Do not reorder switchbacks.
    if not np.all(np.isfinite(raw)) or np.any(np.diff(raw[:, 0]) <= 0):
        raise ValueError("This corridor solver requires monotone X without switchbacks")
    knots = np.linspace(start[0], goal[0], 34)
    target = np.interp(knots, raw[:, 0], raw[:, 1])
    target[[0, -1]] = [start[1], goal[1]]

    def curve(v):
        # Leave the spawn straight, arrive pointing into the parking aisle.
        return CubicSpline(
            knots,
            np.r_[start[1], v, goal[1]],
            bc_type=((1, 0.0), (1, end_slope)),
        )

    def objective(v):
        return np.sum((v - target[1:-1]) ** 2) + 1.5 * np.sum(curve(v)(knots, 2) ** 2)

    # |k|=|y''|/(1+y'^2)^1.5 <= |y''|. y'' is linear on each span.
    # Bounds at BOTH knots therefore hold between samples too.
    # Restrict lateral motion to the connected traversable interval near
    # each GPMP sample. Keep one extra grid cell clear of cost barriers.
    resolution = data["resolution"]
    cost, _, _, ground, _ = data["data"]
    xs = np.arange(start[0], goal[0], resolution / 2)
    bands = []
    for station in xs:
        i = round((station - data["center"][0]) / resolution) + cost.shape[1] // 2
        ref_y = np.interp(station, raw[:, 0], raw[:, 1])
        ref_z = np.interp(station, raw[:, 0], raw[:, 2]) + shift
        free = np.any((abs(ground[:, i] - ref_z) < 0.16) & (cost[:, i] <= 20), axis=0)
        ids = np.flatnonzero(free)
        centers = (np.arange(len(free)) - len(free) // 2) * resolution + data["center"][
            1
        ]
        if not len(ids):
            raise ValueError(f"No free interval at x={station:g}")
        j = ids[np.argmin(abs(centers[ids] - ref_y))]
        left = right = j
        while left > 0 and free[left - 1]:
            left -= 1
        while right + 1 < len(free) and free[right + 1]:
            right += 1
        bands.append((centers[left] + resolution, centers[right] - resolution))
    low, high = np.array(bands).T

    for xmin, xmax, ymin, ymax in barriers:
        affected = (xs >= xmin - 0.8) & (xs <= xmax + 1.15)
        if not affected.any():
            continue
        left_clear = np.min(high[affected]) - ymax
        right_clear = ymin - np.max(low[affected])
        if left_clear >= right_clear:
            low[affected] = np.maximum(low[affected], ymax + 0.63)
        else:
            high[affected] = np.minimum(high[affected], ymin - 0.63)
    if np.any(low > high):
        raise ValueError("No passage beside live obstacle")

    def limits(v):
        second = curve(v)(knots, 2)
        lateral = curve(v)(xs)
        return np.r_[
            0.93 / RMIN - second, 0.93 / RMIN + second, lateral - low, high - lateral
        ]

    result = minimize(
        objective,
        target[1:-1],
        method="SLSQP",
        constraints={"type": "ineq", "fun": limits},
        bounds=None if uphill else [(y - 0.65, y + 0.65) for y in target[1:-1]],
        options={"ftol": 1e-8, "maxiter": 150},
    )
    if not result.success or limits(result.x).min() < -1e-6:
        raise RuntimeError("Infeasible steering: " + result.message)
    f = curve(result.x)
    x = np.linspace(*knots[[0, -1]], int(np.ptp(knots) / 0.04) + 2)
    y = f(x)
    yaw = np.arctan(f(x, 1))
    k = f(x, 2) / (1 + f(x, 1) ** 2) ** 1.5
    z = np.interp(x, raw[:, 0], raw[:, 2])
    path = np.c_[x, y, z, yaw, k]
    if uphill:
        path = path[::-1].copy()
        path[:, 3] += np.pi
        path[:, 4] *= -1
    validate(path, data, shift)
    return path


def validate(path, data, shift):
    x, y, z, yaw, k = path.T
    if not np.isfinite(path).all() or np.max(abs(k)) > 1 / RMIN:
        raise ValueError("Invalid path or curvature")
    cost, _, _, floor, ceiling = data["data"]
    resolution = data["resolution"]

    def lookup(xy):
        ij = (
            np.rint((xy - data["center"]) / resolution).astype(int)
            + np.array(cost.shape[1:]) // 2
        )
        if np.any(ij < 0) or np.any(ij >= cost.shape[1:]):
            raise ValueError("Footprint outside map")
        return ij.T

    i, j = lookup(path[:, :2])
    diff = abs(floor[:, i, j] - shift - z)
    ok = (diff < 0.16) & (cost[:, i, j] <= 20)
    if not ok.any(axis=0).all():
        ix = np.where(~ok.any(axis=0))[0]
        raise ValueError(f"Blocked rear axle at {path[ix[0]]}, count {len(ix)}")
    # Sample the inflated 0.99 x 0.70 m rectangle around the rear axle.
    a, b = np.meshgrid(np.linspace(-0.18, 0.81, 16), np.linspace(-0.35, 0.35, 12))
    a, b = a.ravel(), b.ravel()
    dx = np.cos(yaw)[:, None] * a - np.sin(yaw)[:, None] * b
    dy = np.sin(yaw)[:, None] * a + np.cos(yaw)[:, None] * b
    contact = np.stack((x[:, None] + dx, y[:, None] + dy), axis=-1)
    i, j = lookup(contact.reshape(-1, 2))
    if x[-1] < x[0]:
        x, z = x[::-1], z[::-1]
    expected = np.interp(contact[:, :, 0].ravel(), x, z) + shift
    dh = floor[:, i, j] - expected
    clear = ceiling[:, i, j] - floor[:, i, j]
    valid = (abs(dh) < 0.115) & (np.isnan(clear) | (clear > 0.55))
    if not valid.any(axis=0).all():
        bad = np.where(~valid.any(axis=0))[0]
        raise ValueError(
            f"Footprint lacks ground or headroom at {contact.reshape(-1, 2)[bad[0]]}: {len(bad)}"
        )
    length = np.linalg.norm(np.diff(path[:, :3], axis=0), axis=1).sum()
    radius = 1 / max(abs(k)) if max(abs(k)) else np.inf
    steering = np.arctan(L / (radius - TRACK / 2))
    print(
        f"length {length:.3f} m, radius required {RMIN:.3f} m, "
        f"achieved {radius:.3f} m, max inner steering {steering:.3f} rad"
    )
