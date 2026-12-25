"""Forward Hybrid A* in heading space, with tangent arc-line-arc goal shots."""

import heapq
import math
import itertools
import numpy as np
from scipy.ndimage import gaussian_filter1d
from terrain import ORIGIN, RES

R = 2.32
STEP = 0.52
DS = 0.05
OFFSET = np.array([-0.02, 0.29, 0.60])


def trace(p, k, length, spacing=DS):
    s = np.linspace(0, length, max(2, math.ceil(length / spacing) + 1))[1:]
    theta = p[2] + k * s
    travel = s * np.sinc(k * s / (2 * np.pi))
    return np.c_[
        p[0] + travel * np.cos((theta + p[2]) / 2),
        p[1] + travel * np.sin((theta + p[2]) / 2),
        theta,
    ]


def margin(d, states):
    x, y, yaw = states.T
    i = np.rint((x[:, None] + np.cos(yaw)[:, None] * OFFSET - ORIGIN[0]) / RES).astype(
        int
    )
    j = np.rint((y[:, None] + np.sin(yaw)[:, None] * OFFSET - ORIGIN[1]) / RES).astype(
        int
    )
    if (
        np.any(i < 0)
        or np.any(j < 0)
        or np.any(i >= d.shape[0])
        or np.any(j >= d.shape[1])
    ):
        return 0.0
    return d[i, j].min()


def arcs(p, g, r):
    # Each tangent has p2-p1 = straight*heading + (r2-r1)*normal.
    for s1, s2 in [(1, 1), (-1, -1), (-1, 1), (1, -1)]:
        dx = g[0] - p[0] + r * (s1 * math.sin(p[2]) - s2 * math.sin(g[2]))
        dy = g[1] - p[1] + r * (s2 * math.cos(g[2]) - s1 * math.cos(p[2]))
        diff = (s2 - s1) * r
        l2 = dx * dx + dy * dy - diff * diff
        if l2 < 0:
            continue
        length = math.sqrt(l2)
        yaw = math.atan2(dy, dx) - math.atan2(diff, length)
        a = (s1 * (yaw - p[2])) % math.tau * r
        b = (s2 * (g[2] - yaw)) % math.tau * r
        yield a + length + b, [(s1 / r, a), (0.0, length), (s2 / r, b)]


def connect(p, g, d, clear):
    for length, parts in sorted(
        option for radius in (2.35, R) for option in arcs(p, g, radius)
    ):
        if length > math.dist(p[:2], g[:2]) + 10:
            continue
        result = [np.array(p)[None]]
        for k, s in parts:
            if s > 1.0e-6:
                result.append(trace(result[-1][-1], k, s))
        route = np.vstack(result)
        if margin(d, route) >= clear:
            return route[1:]
    return None


def search(start, goal, d, clear=0.63):
    if margin(d, np.array([start, goal])) < clear:
        raise ValueError(f"Insufficient endpoint clearance {start}, {goal}")
    ids = itertools.count()

    def key(p):
        return (
            round(p[0] / 0.19),
            round(p[1] / 0.19),
            round(p[2] * 64 / math.tau) % 64,
        )

    def h(p):
        return min(v for v, _ in arcs(p, goal, R))

    queue = [(h(start), next(ids), 0.0, start, 0.0, None)]
    seen = {}
    while queue and len(seen) < 40000:
        _, _, cost, p, last, parent = heapq.heappop(queue)
        cell = key(p)
        if cost >= seen.get(cell, math.inf):
            continue
        seen[cell] = cost
        # Analytic expansion near the destination, no heading quantization at the seam.
        if math.dist(p[:2], goal[:2]) < 12 and (len(seen) < 40 or len(seen) % 6 == 0):
            end = connect(p, goal, d, clear)
            if end is not None:
                result = [end]
                while parent is not None:
                    q, k, parent = parent
                    result.append(trace(q, k, STEP))
                print("Hybrid A* expanded", len(seen), "cells")
                return np.vstack([start, *reversed(result)])
        for k in [0.0, 0.5 / R, -0.5 / R, 1 / R, -1 / R]:
            valid = True
            gap = 10.0
            for s in (STEP / 3, STEP * 2 / 3, STEP):
                angle = p[2] + s * k
                if k:
                    x = p[0] + (math.sin(angle) - math.sin(p[2])) / k
                    y = p[1] + (math.cos(p[2]) - math.cos(angle)) / k
                else:
                    x = p[0] + s * math.cos(angle)
                    y = p[1] + s * math.sin(angle)
                for off in OFFSET:
                    i = round((x + off * math.cos(angle) - ORIGIN[0]) / RES)
                    j = round((y + off * math.sin(angle) - ORIGIN[1]) / RES)
                    if (
                        not (0 <= i < d.shape[0] and 0 <= j < d.shape[1])
                        or d[i, j] < clear
                    ):
                        valid = False
                        break
                    gap = min(gap, d[i, j])
                if not valid:
                    break
            if not valid:
                continue
            child = (x, y, angle)
            new = (
                cost
                + STEP * (1 + 0.13 * abs(k) + 0.22 * max(0.0, 1.25 - gap))
                + 0.22 * abs(k - last)
            )
            if new >= seen.get(key(child), math.inf):
                continue
            heapq.heappush(
                queue, (new + 1.25 * h(child), next(ids), new, child, k, (p, k, parent))
            )
    raise RuntimeError("Hybrid A* exhausted search")


def smooth(route, d):
    # Approximate a clothoid transition by filtering XY on a uniform arc grid.
    # Extend tangents outside the path and keep both endpoints fixed.
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(route[:, :2], axis=0), axis=1))]
    u = np.linspace(0, s[-1], math.ceil(s[-1] / DS) + 1)
    xy = np.array([np.interp(u, s, v) for v in route[:, :2].T]).T
    pad = np.arange(1, 51)[:, None] * (u[1] - u[0])
    tangents = np.c_[np.cos(route[[0, -1], 2]), np.sin(route[[0, -1], 2])]
    padded = np.vstack(
        [xy[0] - pad[::-1] * tangents[0], xy, xy[-1] + pad * tangents[1]]
    )
    for width in (0.40, 0.28, 0.18, 0.10):
        fit = gaussian_filter1d(padded, width / DS, axis=0)[50:-50]
        fit += np.linspace(xy[0] - fit[0], xy[-1] - fit[-1], len(fit))
        dx, dy = np.gradient(fit, axis=0).T
        yaw = np.unwrap(np.arctan2(dy, dx))
        curvature = np.gradient(yaw) / np.hypot(dx, dy)
        if abs(curvature).max() < 0.68 and margin(d, np.c_[fit, yaw]) > 0.49:
            return np.c_[fit, yaw]
    raise ValueError("No valid smoothed curve")
