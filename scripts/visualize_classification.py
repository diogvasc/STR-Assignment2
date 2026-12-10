import numpy as np
import matplotlib.pyplot as plt

for i in range(1, 4):

    data = np.loadtxt(f"results/classification{i}.txt")

    fig, ax = plt.subplots(1, 2, figsize=(13, 6))

    classes = [
        (0, "Ground", "green"),
        (1, "Obstacles", "red"),
        (2, "Unknown", "gray")
    ]

    for code, name, color in classes:

        points = data[data[:, 3] == code]

        ax[0].scatter(
            points[:, 0],
            points[:, 1],
            c=color, s=2, label=name
        )

        ax[1].scatter(
            points[:, 0],
            points[:, 2],
            c=color, s=2, label=name
        )

    ax[0].set_title("Top view - XY")
    ax[0].set_xlabel("X (m)")
    ax[0].set_ylabel("Y (m)")
    ax[0].set_xlim(0, 30)
    ax[0].set_ylim(-10, 10)
    ax[0].set_aspect("equal")

    ax[1].set_title("Side view - XZ")
    ax[1].set_xlabel("X (m)")
    ax[1].set_ylabel("Z (m)")
    ax[1].set_xlim(0, 30)

    for a in ax:
        a.legend()
        a.grid(True, alpha=0.3)

    fig.suptitle(f"Classification - Cloud {i}")

    plt.tight_layout()

    plt.savefig(
        f"results/classification_cloud{i}.png",
        dpi=150
    )

plt.show()
