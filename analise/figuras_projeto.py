"""Gera o grafico das funcoes de pertinencia (secao 4.5) e o diagrama de blocos (secao 4.2)."""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Circle
from simulacao import fuzz_e, fuzz_de, trimf, OUT_MF

out = os.path.dirname(os.path.abspath(__file__))
plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": .3})
cores = ["#1b9e77", "#66a61e", "#7570b3", "#e6ab02", "#d95f02"]

# ---------- Funcoes de pertinencia ----------
def curvas(fn, xs, nomes):
    ys = [fn(x) for x in xs]
    return [[y[i] for y in ys] for i in range(5)]

fig, axs = plt.subplots(3, 1, figsize=(8, 10))
xe = [-30 + i * 0.05 for i in range(1201)]  # zoom -30..30 (universo completo: -180..180)
for ys, n, c in zip(curvas(fuzz_e, xe, None), ["MN", "PN", "ZE", "PP", "MP"], cores):
    axs[0].plot(xe, ys, color=c, lw=2, label=n)
axs[0].set_title("Erro ε (universo [−180°, +180°]; ampliado em [−30°, +30°])")
axs[0].set_xlabel("ε (°)")
xd = [-20 + i * 0.05 for i in range(801)]
for ys, n, c in zip(curvas(fuzz_de, xd, None), ["MN", "PN", "ZE", "PP", "MP"], cores):
    axs[1].plot(xd, ys, color=c, lw=2, label=n)
axs[1].set_title("Variação do erro Δε (universo [−20°, +20°])")
axs[1].set_xlabel("Δε (°/passo)")
xu = [i * 0.1 for i in range(1001)]
for k, (n, c) in enumerate(zip(["MB", "B", "M", "A", "MA"], cores)):
    axs[2].plot(xu, [trimf(x, *OUT_MF[k]) for x in xu], color=c, lw=2, label=n)
axs[2].set_title("Atuação u (universo [0%, 100%])")
axs[2].set_xlabel("u (%)")
for ax in axs:
    ax.set_ylabel("μ"); ax.set_ylim(-0.05, 1.1); ax.legend(ncol=5, loc="upper center", bbox_to_anchor=(.5, -.2))
fig.tight_layout(); fig.savefig(os.path.join(out, "fig_funcoes_pertinencia.png"), dpi=150); plt.close(fig)

# ---------- Diagrama de blocos ----------
fig, ax = plt.subplots(figsize=(12, 5.2)); ax.set_xlim(0, 12); ax.set_ylim(0, 5.2); ax.axis("off")
def box(x, y, w, h, txt, fc="#e7f0ff"):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.04", fc=fc, ec="#364fc7", lw=1.5))
    ax.text(x + w / 2, y + h / 2, txt, ha="center", va="center", fontsize=9)
def arrow(x0, y0, x1, y1, txt=None, tx=0, ty=.15):
    ax.annotate("", xy=(x1, y1), xytext=(x0, y0), arrowprops=dict(arrowstyle="->", lw=1.5))
    if txt: ax.text((x0 + x1) / 2 + tx, (y0 + y1) / 2 + ty, txt, ha="center", fontsize=9)
ax.add_patch(FancyBboxPatch((2.3, 2.1), 5.9, 2.7, boxstyle="round,pad=0.05", fc="#fff9e6", ec="#e67700", lw=1.5, ls="--"))
ax.text(5.25, 4.6, "Controlador Fuzzy-PD (ESP32)", ha="center", fontsize=10, color="#e67700", weight="bold")
ax.add_patch(Circle((1.3, 3.3), .22, fc="white", ec="k", lw=1.5)); ax.text(1.3, 3.3, "Σ", ha="center", va="center")
ax.text(1.06, 3.05, "−", fontsize=12, ha="center"); ax.text(.85, 3.6, "+", fontsize=12, ha="center")
box(2.5, 2.9, 1.5, .8, "Fuzzificação\n(ε, Δε → μ)"); box(4.3, 2.9, 1.7, .8, "Inferência Mamdani\n(25 regras, mín/máx)")
box(6.3, 2.9, 1.7, .8, "Defuzzificação\n(centroide)")
box(2.5, 2.2, 1.5, .5, "Δε = ε[k] − ε[k−1]", fc="#f1f3f5")
box(8.8, 2.9, 1.5, .8, "Atuador\nPWM + servo", fc="#e6fcf5")
box(10.5, 2.9, 1.4, .8, "Planta\nθ[k]=0,9θ[k−1]\n+0,2u[k]−d", fc="#ffe8cc")
arrow(.1, 3.3, 1.08, 3.3, "SP", ty=.2)
arrow(1.52, 3.3, 2.5, 3.3, "ε = θ − SP", ty=.2)
arrow(4.0, 3.3, 4.3, 3.3); arrow(6.0, 3.3, 6.3, 3.3); arrow(8.0, 3.3, 8.8, 3.3, "u (0–100%)", tx=.25, ty=.3); arrow(10.3, 3.3, 10.5, 3.3)
arrow(3.25, 3.1, 3.25, 2.7)
ax.annotate("", xy=(3.2, 3.7), xytext=(3.2, 3.7))
ax.annotate("", xy=(3.25, 3.7), xytext=(3.25, 2.2), arrowprops=dict(arrowstyle="-", lw=0))
ax.plot([3.0, 3.0], [2.2, 2.2], lw=0)
ax.annotate("", xy=(3.55, 2.9), xytext=(3.55, 2.7), arrowprops=dict(arrowstyle="->", lw=1.5))
box(10.5, .7, 1.4, .8, "Sensor\n(inclinômetro)", fc="#e6fcf5")
ax.annotate("", xy=(11.2, 1.5), xytext=(11.2, 2.9), arrowprops=dict(arrowstyle="->", lw=1.5)); ax.text(11.45, 2.15, "θ", fontsize=10)
ax.plot([10.5, 1.3], [1.1, 1.1], "k", lw=1.5); ax.annotate("", xy=(1.3, 3.08), xytext=(1.3, 1.1), arrowprops=dict(arrowstyle="->", lw=1.5))
ax.text(6, .85, "realimentação θ", ha="center", fontsize=9)
ax.annotate("", xy=(11.2, 3.7), xytext=(11.2, 4.7), arrowprops=dict(arrowstyle="->", lw=1.5)); ax.text(11.2, 4.85, "perturbação d\n(vento, atrito)", ha="center", fontsize=9)
box(3.6, .1, 4.6, .5, "Dashboard (MQTT): SP, d, auto ⇄ telemetria", fc="#f3f0ff")
ax.set_title("Diagrama de blocos da malha de controle", fontsize=11)
fig.savefig(os.path.join(out, "fig_diagrama_blocos.png"), dpi=150, bbox_inches="tight"); plt.close(fig)
print("ok")
