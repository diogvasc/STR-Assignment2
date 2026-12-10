import numpy as np
import matplotlib.pyplot as plt

for i in range(1, 4):

    file_name = f"data/point_cloud{i}.txt"

    data = np.loadtxt(file_name)

    x = data[:, 0]
    y = data[:, 1]
    z = data[:, 2]

    fig, ax = plt.subplots(2, 2, figsize=(13, 10))

    fig.suptitle(file_name)

    scatter_plot = ax[0, 0].scatter(
        x, y, c=z, s=1, cmap="turbo"
    )

    ax[0, 0].set_title("Top view - XY")
    ax[0, 0].set_xlabel("X (m)")
    ax[0, 0].set_ylabel("Y (m)")
    ax[0, 0].set_aspect("equal")
    fig.colorbar(scatter_plot, ax=ax[0, 0], label="Z (m)")

    ax[0, 1].scatter(x, z, s=1)
    ax[0, 1].set_title("Side view - XZ")
    ax[0, 1].set_xlabel("X (m)")
    ax[0, 1].set_ylabel("Z (m)")

    # Points close to the car
    ax[1, 0].scatter(x, y, c=z, s=3, cmap="turbo")
    ax[1, 0].set_xlim(0, 5)
    ax[1, 0].set_ylim(-3, 3)
    ax[1, 0].set_aspect("equal")
    ax[1, 0].set_title("Points near the car")
    ax[1, 0].set_xlabel("X (m)")
    ax[1, 0].set_ylabel("Y (m)")

    ax[1, 1].hist(z, bins=200)
    ax[1, 1].set_xlim(-1.5, 2)
    ax[1, 1].set_title("Height distribution")
    ax[1, 1].set_xlabel("Z (m)")
    ax[1, 1].set_ylabel("Number of points")

    for a in ax.flat:
        a.grid(True, alpha=0.3)

    plt.tight_layout()

    plt.savefig(f"results/analysis_cloud{i}.png", dpi=150)

plt.show()
