"""Plots the vehicle self-reflections and the removed outliers."""
from collections import Counter
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

CAIXAS = [((-0.65, -0.15), (0.28, 0.82), (-0.24, 0.25)),
          ((-0.86, -0.19), (-0.78, -0.25), (-0.25, 0.33))]


def mascara(dados, caixa):
    m = np.ones(len(dados), dtype=bool)
    for k, (lo, hi) in enumerate(caixa):
        m &= (dados[:, k] >= lo) & (dados[:, k] <= hi)
    return m


def chave(p):
    return tuple(f"{v:.6f}" for v in p[:3])


for i in range(1, 4):
    original = np.loadtxt(f"data/point_cloud{i}.txt", ndmin=2)
    processado = np.loadtxt(f"results/classificacao{i}.txt", ndmin=2)[:, :3]
    grupos = [mascara(original, caixa) for caixa in CAIXAS]
    x, y, z = original.T
    roi = (x >= 0) & (x < 30) & (np.abs(y) <= 10)
    corpo = (x <= 2) & (np.abs(y) <= 1)
    candidatos = original[roi & ~corpo]
    restantes = Counter(chave(p) for p in processado)
    removidos = []
    for p in candidatos:
        k = chave(p)
        if restantes[k]:
            restantes[k] -= 1
        else:
            removidos.append(p)
    removidos = np.asarray(removidos).reshape(-1, 3)

    fig, ax = plt.subplots(1, 3, figsize=(14, 5), layout="constrained")
    ax[0].scatter(x, y, s=2, c="#a4a4a4", label="Nuvem original")
    for j, (m, cor) in enumerate(zip(grupos, ["#1177bb", "#e67e22"])):
        ax[0].scatter(x[m], y[m], s=7, c=cor, label=f"Cluster {j+1}: {m.sum()}")
    ax[1].scatter(processado[:, 0], processado[:, 1], s=3,
                  c="#777777", label="Pontos mantidos")
    for j in (0, 1):
        ax[j].add_patch(Rectangle((-2, -1), 4, 2, fill=False, ec="black", lw=1.5))
        ax[j].set(xlim=(-2, 5), ylim=(-4, 4), aspect="equal", xlabel="X (m)", ylabel="Y (m)")
        ax[j].legend(loc="upper right", fontsize=8)
    ax[0].set_title("Antes: reflexoes do veiculo")
    ax[1].set_title("Depois do pre-processamento")
    ax[2].scatter(processado[:, 0], processado[:, 2], s=2, c="#a4a4a4", label="Pontos mantidos")
    if len(removidos):
        ax[2].scatter(removidos[:, 0], removidos[:, 2], s=18, c="#d62728",
                      label=f"Outliers removidos: {len(removidos)}")
    ax[2].axhline(1.5, c="#d62728", ls="--", lw=1, label="Limiar Z")
    ax[2].set(xlim=(0, 30), xlabel="X (m)", ylabel="Z (m)", title="Filtro de pontos elevados isolados")
    ax[2].legend(loc="upper left", fontsize=8)
    for a in ax:
        a.grid(alpha=.25)
    fig.suptitle(f"Cloud {i} | Validacao do pre-processamento")
    fig.savefig(f"results/filtros_cloud{i}.png", dpi=150)
plt.show()
