"""Replica em Python o controlador Fuzzy-PD do sketch.ino (sem skfuzzy) e gera
os graficos/metricas da secao 4.10. Mesmas MFs, regras, centroide e planta."""
import json
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

A, B, D_NOM = 0.9, 0.2, 1.0
TH_MIN, TH_MAX = 0.0, 180.0
TS = 0.2  # s por passo (SAMPLE_MS = 200)
MN, PN, ZE, PP, MP = range(5)
MB, BX, M, AL, MA = range(5)
RULES = [[MA, MA, MA, AL, M], [MA, MA, AL, M, BX], [MA, AL, M, BX, MB],
         [AL, M, BX, MB, MB], [M, BX, MB, MB, MB]]
OUT_MF = [(0, 0, 25), (0, 25, 50), (25, 50, 75), (50, 75, 100), (75, 100, 100)]


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def trimf(x, a, b, c):
    if x <= a: return 1.0 if (a == b and x == a) else 0.0
    if x >= c: return 1.0 if (b == c and x == c) else 0.0
    if x == b: return 1.0
    if x < b: return 1.0 if b == a else (x - a) / (b - a)
    return 1.0 if c == b else (c - x) / (c - b)


def trapmf(x, a, b, c, d):
    if x <= a: return 1.0 if (a == b and x == a) else 0.0
    if x >= d: return 1.0 if (c == d and x == d) else 0.0
    if b <= x <= c: return 1.0
    if x < b: return 1.0 if b == a else (x - a) / (b - a)
    return 1.0 if d == c else (d - x) / (d - c)


def fuzz_e(e):
    e = clamp(e, -180, 180)
    return [trapmf(e, -180, -180, -10, -5), trimf(e, -10, -5, 0), trimf(e, -5, 0, 5),
            trimf(e, 0, 5, 10), trapmf(e, 5, 10, 180, 180)]


def fuzz_de(d):
    d = clamp(d, -20, 20)
    return [trapmf(d, -20, -20, -20, -10), trimf(d, -20, -10, 0), trimf(d, -10, 0, 10),
            trimf(d, 0, 10, 20), trapmf(d, 10, 20, 20, 20)]


def infer(mu_e, mu_de):
    out = [0.0] * 5
    for i in range(5):
        if mu_e[i] <= 0: continue
        for j in range(5):
            if mu_de[j] <= 0: continue
            out[RULES[i][j]] = max(out[RULES[i][j]], min(mu_e[i], mu_de[j]))
    return out


def centroid(out):
    num = den = 0.0
    for s in range(201):
        u = s * 0.5
        agg = max((min(out[k], trimf(u, *OUT_MF[k])) for k in range(5) if out[k] > 0), default=0.0)
        num += u * agg
        den += agg
    return 50.0 if den <= 1e-6 else clamp(num / den, 0, 100)


def simulate(schedule, steps, d_fn=lambda k: D_NOM, theta0=0.0):
    """schedule(k) -> setpoint. Mesma ordem de operacoes do loop() do sketch."""
    theta, e_prev = theta0, theta0 - schedule(0)
    rows = []
    for k in range(steps):
        sp = schedule(k)
        if k > 0 and schedule(k) != schedule(k - 1):
            e_prev = theta - sp  # setNewSetPoint realinha erroAnterior
        e = theta - sp
        de = 0.0 if k == 0 else e - e_prev
        u = centroid(infer(fuzz_e(e), fuzz_de(de)))
        nxt = clamp(A * theta + B * u - d_fn(k), TH_MIN, TH_MAX)
        rows.append(dict(k=k, t=k * TS, sp=sp, pv=nxt, err=e, derr=de, u=u))
        e_prev, theta = e, nxt
    return rows


def metrics(rows, sp, tol=2.0):
    pv = [r["pv"] for r in rows]
    inside = [abs(p - sp) <= tol for p in pv]
    ts = next((i for i in range(len(pv)) if all(inside[i:])), None)
    peak = max(pv)
    os_deg = max(0.0, peak - sp)
    ess = sum(pv[-20:]) / 20 - sp
    t10 = next(i for i, p in enumerate(pv) if p >= 0.1 * sp)
    t90 = next(i for i, p in enumerate(pv) if p >= 0.9 * sp)
    return dict(sp=sp, ts_passos=ts, ts_s=None if ts is None else ts * TS,
                sobressinal_graus=round(os_deg, 2), sobressinal_pct=round(100 * os_deg / sp, 2),
                ess_graus=round(ess, 2), u_final=round(sum(r["u"] for r in rows[-20:]) / 20, 2),
                subida_10_90_s=round((t90 - t10) * TS, 2), pico=round(peak, 2))


if __name__ == "__main__":
    out = os.path.dirname(os.path.abspath(__file__))
    N = 200
    res, allrows = {}, {}
    for sp in (30, 90, 150):
        for d in (1.0, 0.0):
            rows = simulate(lambda k, s=sp: s, N, lambda k, d=d: d)
            allrows[(sp, d)] = rows
            res[f"SP{sp}_d{d:g}"] = metrics(rows, sp)

    # Cenario do ciclo automatico do ESP32: 30 -> 90 -> 150 (45 passos cada, 135 total x ...)
    seq = lambda k: (30, 90, 150)[(k // 45) % 3]
    seq_rows = simulate(seq, 3 * 45 + 45)

    # Rajada: SP=90 estabilizado, vento sobe de 0 -> 1 deg/passo em k=100 (erro de regime)
    gust = simulate(lambda k: 90, 200, lambda k: 0.0 if k < 100 else 3.0)

    with open(os.path.join(out, "metricas.json"), "w", encoding="utf-8") as f:
        json.dump(res, f, indent=2)
    for k, v in res.items():
        print(k, v)

    plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": .3})
    cores = {30: "#1b9e77", 90: "#d95f02", 150: "#7570b3"}

    # Fig 1: resposta PV por SP + banda de tolerancia
    fig, axs = plt.subplots(3, 1, figsize=(8, 9), sharex=True)
    for ax, sp in zip(axs, (30, 90, 150)):
        r = allrows[(sp, 1.0)]
        t = [x["t"] for x in r]
        ax.plot(t, [x["pv"] for x in r], color=cores[sp], lw=2, label="PV (θ)")
        ax.axhline(sp, color="k", ls="--", lw=1, label=f"SP = {sp}°")
        ax.axhspan(sp - 2, sp + 2, color="gray", alpha=.2, label="tolerância ±2°")
        ax.set_ylabel("θ (°)")
        ax.set_title(f"SP{(30, 90, 150).index(sp) + 1} = {sp}° (d = 1°/passo)")
        ax.legend(loc="lower right")
    axs[-1].set_xlabel("tempo (s)")
    fig.tight_layout(); fig.savefig(os.path.join(out, "fig_resposta_sps.png"), dpi=150); plt.close(fig)

    # Fig 2: comparacao e sinal de controle
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    for sp in (30, 90, 150):
        r = allrows[(sp, 1.0)]
        t = [x["t"] for x in r]
        a1.plot(t, [100 * x["pv"] / sp for x in r], color=cores[sp], lw=2, label=f"SP={sp}°")
        a2.plot(t, [x["u"] for x in r], color=cores[sp], lw=2, label=f"SP={sp}°")
    a1.axhline(100, color="k", ls="--", lw=1)
    a1.set_ylabel("PV normalizada (% do SP)"); a2.set_ylabel("u (%)"); a2.set_xlabel("tempo (s)")
    a1.legend(); a2.legend(); a1.set_title("Comparação dos três set points")
    fig.tight_layout(); fig.savefig(os.path.join(out, "fig_comparacao_u.png"), dpi=150); plt.close(fig)

    # Fig 3: ciclo automatico + erro
    fig, (a1, a2, a3) = plt.subplots(3, 1, figsize=(8, 8), sharex=True)
    t = [x["t"] for x in seq_rows]
    a1.plot(t, [x["pv"] for x in seq_rows], lw=2, label="PV"); a1.step(t, [x["sp"] for x in seq_rows], "k--", where="post", label="SP")
    a2.plot(t, [x["err"] for x in seq_rows], color="crimson"); a2.set_ylabel("erro (°)")
    a3.plot(t, [x["u"] for x in seq_rows], color="darkgreen"); a3.set_ylabel("u (%)"); a3.set_xlabel("tempo (s)")
    a1.set_ylabel("θ (°)"); a1.legend(); a1.set_title("Ciclo automático 30° → 90° → 150° → 30°")
    fig.tight_layout(); fig.savefig(os.path.join(out, "fig_ciclo_auto.png"), dpi=150); plt.close(fig)

    # Fig 4: perturbacao
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    t = [x["t"] for x in gust]
    a1.plot(t, [x["pv"] for x in gust], lw=2); a1.axhline(90, color="k", ls="--"); a1.set_ylabel("θ (°)")
    a1.axvline(100 * TS, color="r", ls=":", label="d: 0 → 3°/passo"); a1.legend()
    a2.plot(t, [x["u"] for x in gust], color="darkgreen"); a2.set_ylabel("u (%)"); a2.set_xlabel("tempo (s)")
    a1.set_title("Rejeição de perturbação em SP = 90°")
    fig.tight_layout(); fig.savefig(os.path.join(out, "fig_perturbacao.png"), dpi=150); plt.close(fig)
    print("gust ess:", round(sum(x["pv"] for x in gust[-20:]) / 20 - 90, 2))
