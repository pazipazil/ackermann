"""Compare Gazebo trajectories floor by floor. Arguments: turns, cross, crate run directories."""

import json
import sys
from pathlib import Path
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import open3d as o3d
from terrain import LEVELS, ROOT, clearance, select, ORIGIN, RES

plt.rcParams.update(
    {"font.family": ["Noto Sans CJK JP", "DejaVu Sans"], "axes.unicode_minus": False}
)
fig, axes = plt.subplots(3, 3, figsize=(13.2, 10.5))
fig.subplots_adjust(
    left=0.157, right=0.985, top=0.86, bottom=0.055, wspace=0.045, hspace=0.09
)
ink = "#153451"
fig.text(
    0.024,
    0.948,
    "三层停车场   /   Gazebo 实测轨迹",
    fontsize=22,
    fontweight="bold",
    color=ink,
)
fig.text(
    0.025,
    0.91,
    "按后轴中心的实测高度分层，坡道绘在驶入层。箭头标出行驶方向。",
    fontsize=11,
    color="#466179",
)
for x, c, l in [
    (0.635, "#1262bc", "楼层"),
    (0.718, "#008371", "上坡"),
    (0.803, "#ca4c0d", "障碍箱"),
    (0.902, ink, "起终点"),
]:
    fig.text(x, 0.925, "●  " + l, fontsize=11, color=c)
points = np.asarray(o3d.io.read_point_cloud(str(ROOT / "parking_garage.pcd")).points)
for row, (name, directory) in enumerate(
    zip(["同侧折返", "对侧换坡", "临时障碍"], sys.argv[1:], strict=True)
):
    run = Path(directory)
    result = json.loads((run / "report.json").read_text())
    path = np.loadtxt(run / "drive.csv", delimiter=",")
    track = np.loadtxt(run / "truth.csv", delimiter=",")[:, 1:4]
    links = select(path)
    h = 0.754 - row * 0.276
    fig.text(0.022, h, name, color=ink, weight="bold", fontsize=15)
    fig.text(
        0.022, h - 0.035, "行驶 %.1f m" % result["measured_m"], color=ink, fontsize=10
    )
    fig.text(
        0.022,
        h - 0.064,
        "终点误差 %.1f cm" % (result["goal_xy_error_m"] * 100),
        color=ink,
        fontsize=10,
    )
    for col, (ax, z) in enumerate(zip(axes[row], LEVELS)):
        grid = clearance(points, col, links)
        ax.imshow(
            (grid > 0).T,
            extent=[
                ORIGIN[0],
                ORIGIN[0] + RES * grid.shape[0],
                ORIGIN[1],
                ORIGIN[1] + RES * grid.shape[1],
            ],
            origin="lower",
            cmap=matplotlib.colors.ListedColormap(["#d9e2ea", "#f5f8fa"]),
            interpolation="nearest",
        )
        ax.set(xlim=(-18, 18), ylim=(-14.5, 13.5), aspect="equal")
        ax.axis("off")
        if not row:
            ax.set_title(
                ["1F  ·  出发", "2F  ·  转场", "3F  ·  停车"][col],
                fontsize=12,
                color=ink,
            )
        if row == 2 and not col:
            ax.scatter(-3.89, 4.31, c="#ca4c0d", marker="s", s=42, zorder=4)
            original = np.loadtxt(run / "original.csv", delimiter=",")
            ax.plot(*original[:220, :2].T, color="#ca4c0d", ls="--", lw=1)
        for ramp in range(2 if col < 2 else 1):
            low, high = (z + 0.1, LEVELS[col + 1] - 0.1) if ramp else (z - 0.1, z + 0.1)
            p = track[(track[:, 2] >= low) & (track[:, 2] < high), :2]
            color = ["#1262bc", "#008371"][ramp]
            ax.plot(*p.T, color=color, lw=2.6, solid_capstyle="round")
            for j in range(60, len(p) - 15, 180):
                ax.annotate(
                    "",
                    xy=p[j + 12],
                    xytext=p[j - 12],
                    arrowprops=dict(
                        arrowstyle="-|>", color=color, mutation_scale=18, lw=2
                    ),
                )
        if col != 1:
            ax.scatter(
                *track[0 if not col else -1, :2],
                s=68,
                c=ink,
                edgecolor="white",
                zorder=4,
            )
fig.savefig(ROOT / "results.png", dpi=150)
