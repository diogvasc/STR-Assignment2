import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon

for i in range(1, 4):

    dados = np.loadtxt(f"results/classificacao{i}.txt")

    valido, angulo, distancia, xf, yf = np.loadtxt(
        f"results/caminho{i}.txt"
    )

    fig, ax = plt.subplots(figsize=(12, 8))

    classes = [
        (0, "Chao", "green"),
        (1, "Obstaculos", "red"),
        (2, "Desconhecido", "gray")
    ]

    for codigo, nome, cor in classes:

        pontos = dados[dados[:, 3] == codigo]

        ax.scatter(
            pontos[:, 0],
            pontos[:, 1],
            c=cor,
            s=3,
            label=nome
        )

    carro = Rectangle(
        (-2, -1), 4, 2,
        facecolor="black",
        alpha=0.6,
        label="Carro"
    )

    ax.add_patch(carro)

    if valido:

        rad = np.deg2rad(angulo)

        direcao = np.array([
            np.cos(rad), np.sin(rad)
        ])

        lateral = np.array([
            -np.sin(rad), np.cos(rad)
        ])

        inicio = np.array([0.0, 0.0])

        fim = np.array([xf, yf])

        frente = fim + 2.0 * direcao

        vertices = [
            inicio + 1.2 * lateral,
            frente + 1.2 * lateral,
            frente - 1.2 * lateral,
            inicio - 1.2 * lateral
        ]

        corredor = Polygon(
            vertices,
            facecolor="blue",
            alpha=0.12,
            label="Corredor avaliado"
        )

        ax.add_patch(corredor)

        ax.plot(
            [0, xf], [0, yf],
            color="blue",
            linewidth=3,
            label="Caminho escolhido"
        )

        ax.scatter(
            xf, yf,
            c="blue",
            s=70,
            marker="x"
        )

        titulo = (
            f"Cloud {i} | "
            f"Angulo: {angulo:.0f} graus | "
            f"Distancia: {distancia:.2f} m"
        )

    else:

        titulo = f"Cloud {i} | PARAR"

    ax.set_title(titulo)
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")

    ax.set_xlim(-2.5, 30)
    ax.set_ylim(-10, 10)
    ax.set_aspect("equal")

    ax.legend(loc="upper right")
    ax.grid(True, alpha=0.3)

    plt.tight_layout()

    plt.savefig(
        f"results/resultado_caminho{i}.png",
        dpi=150
    )

plt.show()
