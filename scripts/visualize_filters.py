"""Plots the vehicle self-reflections and the removed outliers."""
from collections import Counter
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

BOXES = [((-0.65, -0.15), (0.28, 0.82), (-0.24, 0.25)),
          ((-0.86, -0.19), (-0.78, -0.25), (-0.25, 0.33))]


def mask(data, box):
    m = np.ones(len(data), dtype=bool)
    for k, (lo, hi) in enumerate(box):
        m &= (data[:, k] >= lo) & (data[:, k] <= hi)
    return m


def key(p):
    return tuple(f"{v:.6f}" for v in p[:3])


for i in range(1, 4):
    original = np.loadtxt(f"data/point_cloud{i}.txt", ndmin=2)
    processed = np.loadtxt(f"results/classification{i}.txt", ndmin=2)[:, :3]
    clusters = [mask(original, box) for box in BOXES]
    x, y, z = original.T
    roi = (x >= 0) & (x < 30) & (np.abs(y) <= 10)
    body = (x <= 2) & (np.abs(y) <= 1)
    candidates = original[roi & ~body]
    remaining = Counter(key(p) for p in processed)
    removed = []
    for p in candidates:
        k = key(p)
        if remaining[k]:
            remaining[k] -= 1
        else:
            removed.append(p)
    removed = np.asarray(removed).reshape(-1, 3)

    fig, ax = plt.subplots(1, 3, figsize=(14, 5), layout="constrained")
    ax[0].scatter(x, y, s=2, c="#a4a4a4", label="Original cloud")
    for j, (m, color) in enumerate(zip(clusters, ["#1177bb", "#e67e22"])):
        ax[0].scatter(x[m], y[m], s=7, c=color, label=f"Cluster {j+1}: {m.sum()}")
    ax[1].scatter(processed[:, 0], processed[:, 1], s=3,
                  c="#777777", label="Kept points")
    for j in (0, 1):
        ax[j].add_patch(Rectangle((-2, -1), 4, 2, fill=False, ec="black", lw=1.5))
        ax[j].set(xlim=(-2, 5), ylim=(-4, 4), aspect="equal", xlabel="X (m)", ylabel="Y (m)")
        ax[j].legend(loc="upper right", fontsize=8)
    ax[0].set_title("Before: vehicle self-reflections")
    ax[1].set_title("After preprocessing")
    ax[2].scatter(processed[:, 0], processed[:, 2], s=2, c="#a4a4a4", label="Kept points")
    if len(removed):
        ax[2].scatter(removed[:, 0], removed[:, 2], s=18, c="#d62728",
                      label=f"Removed outliers: {len(removed)}")
    ax[2].axhline(1.5, c="#d62728", ls="--", lw=1, label="Z threshold")
    ax[2].set(xlim=(0, 30), xlabel="X (m)", ylabel="Z (m)", title="Isolated elevated points filter")
    ax[2].legend(loc="upper left", fontsize=8)
    for a in ax:
        a.grid(alpha=.25)
    fig.suptitle(f"Cloud {i} | Preprocessing validation")
    fig.savefig(f"results/filters_cloud{i}.png", dpi=150)
plt.show()
