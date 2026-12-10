import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon

for i in range(1, 4):

    data = np.loadtxt(f"results/classification{i}.txt")

    valid, angle, distance, xf, yf = np.loadtxt(
        f"results/path{i}.txt"
    )

    fig, ax = plt.subplots(figsize=(12, 8))

    classes = [
        (0, "Ground", "green"),
        (1, "Obstacles", "red"),
        (2, "Unknown", "gray")
    ]

    for code, name, color in classes:

        points = data[data[:, 3] == code]

        ax.scatter(
            points[:, 0],
            points[:, 1],
            c=color,
            s=3,
            label=name
        )

    car = Rectangle(
        (-2, -1), 4, 2,
        facecolor="black",
        alpha=0.6,
        label="Car"
    )

    ax.add_patch(car)

    if valid:

        rad = np.deg2rad(angle)

        direction = np.array([
            np.cos(rad), np.sin(rad)
        ])

        lateral = np.array([
            -np.sin(rad), np.cos(rad)
        ])

        start = np.array([0.0, 0.0])

        end = np.array([xf, yf])

        front = end + 2.0 * direction

        vertices = [
            start + 1.2 * lateral,
            front + 1.2 * lateral,
            front - 1.2 * lateral,
            start - 1.2 * lateral
        ]

        corridor = Polygon(
            vertices,
            facecolor="blue",
            alpha=0.12,
            label="Evaluated corridor"
        )

        ax.add_patch(corridor)

        ax.plot(
            [0, xf], [0, yf],
            color="blue",
            linewidth=3,
            label="Chosen path"
        )

        ax.scatter(
            xf, yf,
            c="blue",
            s=70,
            marker="x"
        )

        title = (
            f"Cloud {i} | "
            f"Angle: {angle:.0f} degrees | "
            f"Distance: {distance:.2f} m"
        )

    else:

        title = f"Cloud {i} | STOP"

    ax.set_title(title)
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")

    ax.set_xlim(-2.5, 30)
    ax.set_ylim(-10, 10)
    ax.set_aspect("equal")

    ax.legend(loc="upper right")
    ax.grid(True, alpha=0.3)

    plt.tight_layout()

    plt.savefig(
        f"results/path_result{i}.png",
        dpi=150
    )

plt.show()
