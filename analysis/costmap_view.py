import glob
import json
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src", "uav_mission"))
from uav_mission.core.costmap import Costmap
from uav_mission.core.grid import GridMap


def load_map(run_dir):
    z = np.load(os.path.join(run_dir, "map.npz"))
    return GridMap(z["data"], float(z["resolution"]), *map(float, z["origin"]))


def load_targets(run_dir):
    with open(os.path.join(run_dir, "events.jsonl")) as f:
        for line in f:
            e = json.loads(line)
            if e["event"] == "mission_loaded":
                return np.array(e["data"]["targets"])
    return np.empty((0, 2))


def main():
    root = sys.argv[1] if len(sys.argv) > 1 else "logs/runs"
    out = sys.argv[2] if len(sys.argv) > 2 else "results"
    margins = [float(m) for m in (sys.argv[3].split(",") if len(sys.argv) > 3 else ["0.4", "0.5", "0.6"])]
    dirs = sorted(glob.glob(os.path.join(root, "*_T5_margin_0.5")))
    if not dirs:
        return
    grid = load_map(dirs[-1])
    targets = load_targets(dirs[-1])
    extent = [grid.origin_x, grid.origin_x + grid.width * grid.resolution,
              grid.origin_y, grid.origin_y + grid.height * grid.resolution]
    fig, axs = plt.subplots(len(margins), 1, figsize=(9, 2.6 * len(margins)))
    for ax, m in zip(np.atleast_1d(axs), margins):
        cm = Costmap(grid, m)
        img = np.ones(grid.data.shape + (3,))
        img[cm.unknown] = (0.8, 0.8, 0.8)
        img[cm.blocked] = (0.98, 0.75, 0.6)
        img[grid.data >= 50] = (0.0, 0.0, 0.0)
        ax.imshow(img, origin="lower", extent=extent)
        for i, (x, y) in enumerate(targets, 1):
            r, c = grid.world_to_cell(x, y)
            bad = cm.is_blocked(r, c)
            ax.plot(x, y, "o", ms=7, mec="k", color="tab:red" if bad else "orange")
            ax.annotate(f"P{i}", (x, y), textcoords="offset points", xytext=(5, 5), fontsize=9)
        ax.set_xlim(-2.6, 8.2)
        ax.set_ylim(-4.1, -0.8)
        ax.set_aspect("equal")
        ax.set_title(f"безпечний відступ {m:.1f} м", fontsize=10)
        ax.set_ylabel("y, м")
    np.atleast_1d(axs)[-1].set_xlabel("x, м")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "costmap_margins.png"), dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    main()
