import numpy as np
import matplotlib.pyplot as plt

for i in range(1, 4):

    dados = np.loadtxt(f"results/classificacao{i}.txt")

    fig, ax = plt.subplots(1, 2, figsize=(13, 6))

    classes = [
        (0, "Chao", "green"),
        (1, "Obstaculos", "red"),
        (2, "Desconhecido", "gray")
    ]

    for codigo, nome, cor in classes:

        pontos = dados[dados[:, 3] == codigo]

        ax[0].scatter(
            pontos[:, 0],
            pontos[:, 1],
            c=cor, s=2, label=nome
        )

        ax[1].scatter(
            pontos[:, 0],
            pontos[:, 2],
            c=cor, s=2, label=nome
        )

    ax[0].set_title("Vista superior - XY")
    ax[0].set_xlabel("X (m)")
    ax[0].set_ylabel("Y (m)")
    ax[0].set_xlim(0, 30)
    ax[0].set_ylim(-10, 10)
    ax[0].set_aspect("equal")

    ax[1].set_title("Vista lateral - XZ")
    ax[1].set_xlabel("X (m)")
    ax[1].set_ylabel("Z (m)")
    ax[1].set_xlim(0, 30)

    for a in ax:
        a.legend()
        a.grid(True, alpha=0.3)

    fig.suptitle(f"Classificacao - Cloud {i}")

    plt.tight_layout()

    plt.savefig(
        f"results/resultado_cloud{i}.png",
        dpi=150
    )

plt.show()
