#!/usr/bin/env python3
"""
proj2cdig_analise.py — métricas e figuras dos ensaios do Prj2 (modo OBS do firmware proj2cdig).

Uso (dentro da pasta proj2cdig/):
    python proj2cdig_analise.py dados/proj2cdig_ensaio_obs0_*.csv dados/proj2cdig_ensaio_obs2_*.csv
    python proj2cdig_analise.py dados/proj2cdig_degrau_....csv
    python proj2cdig_analise.py arquivo.csv --t0 1234.5

Para cada arquivo, usa o último trecho em modo OBS que começa com k = 0 (o comando "n" ou "f"
reinicia k). O tempo é contado do início desse trecho, como no ensaio "f" (Fig. 4 do roteiro).
--t0 força o início (tempo da placa, coluna t_s).

Métricas impressas:
  * AS DO ROTEIRO (passo 8), no ensaio f: tr (10–90 %), Mp e ts (2 %) no degrau de referência de
    2800 s, medidos até 3000 s sobre Tp filtrado (média de 3 amostras: tira o ruído do sensor, não
    o sobrepasso; o Mp do sinal bruto vai entre parênteses), e ISE = Σ (r − y)²·Ts de 2100 a 3000 s;
  * cada degrau de referência (Tr 10–90 % e Mp nos 150 s seguintes, sobre Tp filtrado; * = u saturou);
  * queda e repique de y − r entre o cooler ligar (1000 s) e a troca de referência (1200 s), e erro médio nos 100 s
    antes do fim de cada patamar com cooler constante (rejeição do degrau de W);
  * perturbação periódica (1800–3000 s no ensaio f; triangular no roteiro novo): resíduo ± pico de y − r
    (filtrado) e componente em w0 por mínimos quadrados, nas janelas sem troca de referência
    (2100–2400 e 2500–2800 s; especificação < 0,3 °C), e amplitude de d̂ em w0;
  * tempo com u saturado, faixa de Ta.
Figuras: <csv>_analise.png (painéis como a Fig. 4) e, com dois arquivos, proj2cdig_comparacao.png
(erro y − r de cada arquivo: b 0 desligado, b 1 só senoide, b 2 degrau + senoide).
"""
import argparse
import glob
from pathlib import Path

import numpy as np

from proj2cdig_plot import ler_csv, COR
from proj2cdig_metricas import filtra3, metr_degrau   # mesmas contas do gráfico ao vivo

W0 = 0.065
U_MAX = 21000
JANELAS_SEN = [(2100, 2400), (2500, 2800)]   # sem troca de referência (trocas em 2000, 2400, 2800)
T_DEGRAU, T_MED_FIM = 2800, 3000             # passo 8 do roteiro
ISE_T0, ISE_T1 = 2100, 3000
PATAMARES_CTE = [(1000, 1800), (3000, 3600)]
NOME_OBS = {0: "desligado", 1: "só senoide", 2: "degrau + senoide"}   # coluna obs = comando b
JANELA_DEGRAU_S = 150      # Tr e Mp medidos nos primeiros 150 s após a troca de referência


def trecho_obs(d, t0=None):
    modo = np.array(d["modo"])
    obs = modo == "OBS"
    if t0 is None:
        ini = np.where(obs & (d["k"] == 0))[0]
        if not len(ini):
            raise SystemExit("nenhum trecho em modo OBS com k = 0 no arquivo (use --t0)")
        i0 = ini[-1]
        # o trecho vai até o modo mudar ou k reiniciar
        fim = i0 + 1
        while fim < len(modo) and modo[fim] == "OBS" and d["k"][fim] != 0:
            fim += 1
        sel = np.zeros(len(modo), bool); sel[i0:fim] = True
    else:
        sel = obs & (d["t"] >= t0)
    out = {k: (np.asarray(v)[sel] if k != "modo" else list(np.array(v)[sel])) for k, v in d.items()}
    out["tr"] = out["t"] - out["t"][0]
    return out


def troca(t, r, alvo, tol=15.0):
    """Índice da troca de referência mais próxima de `alvo` (s), ou None. As trocas não caem
    exatamente em 400·n s: o firmware troca na amostra seguinte (Ts = 1,337 s desde 05/12), e uma
    janela fixa em 2800 s pegava a amostra errada ("degrau 55 → 55", Mp infinito)."""
    idx = np.where(np.abs(np.diff(r)) > 0.05)[0] + 1
    if not len(idx):
        return None
    i = idx[np.argmin(np.abs(t[idx] - alvo))]
    return int(i) if abs(t[i] - alvo) <= tol else None


def amp_w0(t, x):
    """Amplitude da componente em w0 (mínimos quadrados com nível constante)."""
    ok = np.isfinite(x)
    if ok.sum() < 10:
        return float("nan")
    A = np.column_stack([np.sin(W0 * t[ok]), np.cos(W0 * t[ok]), np.ones(ok.sum())])
    c, *_ = np.linalg.lstsq(A, x[ok], rcond=None)
    return float(np.hypot(c[0], c[1]))


def degraus(s):
    t, y, r, u = s["tr"], filtra3(s["tp"]), s["ref"], s["u"]
    trocas = np.where(np.abs(np.diff(r)) > 0.05)[0] + 1
    lim = list(trocas[1:]) + [len(t)]
    res = []
    for i, j in zip(trocas, lim):
        if t[j - 1] - t[i] < 150:
            continue
        r0, r1 = r[i - 1], r[i]
        j = min(j, int(np.searchsorted(t, t[i] + JANELA_DEGRAU_S)))   # só o transitório: no ensaio f,
        yn = (y[i:j] - r0) / (r1 - r0)                                 # W muda 200 s depois de 2 trocas
        tt = t[i:j] - t[i]
        k10, k90 = np.argmax(yn >= 0.1), np.argmax(yn >= 0.9)
        if not (yn >= 0.9).any():
            continue
        jj = slice(i, j)
        sat = bool(((u[jj] >= U_MAX) | (u[jj] <= 0)).any())
        res.append(dict(t=t[i], r0=r0, r1=r1, tr=tt[k90] - tt[k10], mp=max(0.0, (yn.max() - 1) * 100), sat=sat))
    return res


def analisa(caminho, t0=None):
    d = ler_csv(caminho)
    s = trecho_obs(d, t0)
    t, y, r, u, dh, ta = s["tr"], s["tp"], s["ref"], s["u"], s["dhat"], s["ta"]
    e = y - r
    obs = int(np.round(np.nanmean(s["obs"]))) if len(s["obs"]) else 0
    print(f"\n=== {Path(caminho).name}  (observador {NOME_OBS.get(obs, obs)}, "
          f"{t[-1]:.0f} s em OBS, Ts = {np.median(np.diff(t)):.3f} s) ===")
    met = {"obs": obs, "t": t, "e": e}
    if t[-1] >= T_MED_FIM:                       # métricas do roteiro (ensaio f)
        i = troca(t, r, T_DEGRAU)
        if i is None:
            i = int(np.searchsorted(t, T_DEGRAU))
        j = (t >= t[i]) & (t < t[i] + (T_MED_FIM - T_DEGRAU))   # 200 s a partir da troca, como no firmware
        r0, r1 = r[i - 1], r[i]
        tr_, mp_, ts_ = metr_degrau(t[j], filtra3(y[j]), r0, r1)
        _, mpb, _ = metr_degrau(t[j], y[j], r0, r1)
        ji = (t >= ISE_T0) & (t < ISE_T1)
        dt = np.diff(t, append=t[-1] + np.median(np.diff(t)))
        ise = float(np.nansum((r[ji] - y[ji]) ** 2 * dt[ji]))
        met.update(tr=tr_, Mp=mp_, ts=ts_, ISE=ise)
        print(f"  ROTEIRO — degrau {r0:.0f} → {r1:.0f} °C em {T_DEGRAU} s: tr = {tr_:.1f} s, Mp = {mp_:.1f} % "
              f"(bruto {mpb:.1f} %), ts = {ts_:.1f} s;  ISE({ISE_T0}–{ISE_T1} s) = {ise:.0f}")
    for g in degraus(s):
        print(f"  degrau {g['r0']:.1f} → {g['r1']:.1f} °C em t = {g['t']:5.0f} s: Tr = {g['tr']:5.1f} s, "
              f"Mp = {g['mp']:4.1f} %{'  * u saturou' if g['sat'] else ''}")
    j = (t >= 1000) & (t < 1195)                 # até a troca de referência de 1200 s
    if j.any() and t[-1] > 1200:
        print(f"  degrau de W em 1000 s: queda {np.nanmin(e[j]):+.2f} °C, repique {np.nanmax(e[j]):+.2f} °C (y − r)")
    for a, b in PATAMARES_CTE:
        j = (t >= b - 100) & (t < b)
        if j.any():
            print(f"  cooler constante ({a}–{b} s): erro médio nos últimos 100 s = {np.nanmean(e[j]):+.3f} °C")
    if t[-1] > JANELAS_SEN[-1][1]:
        ef = filtra3(y) - r
        res = []
        for a, b in JANELAS_SEN:
            ia, ib = troca(t, r, a - 100), troca(t, r, b)      # 100 s depois de uma troca até 5 s antes da outra
            a = t[ia] + 100 if ia is not None else a
            b = t[ib] - 5 if ib is not None else b - 5
            j = (t >= a) & (t < b)
            ej = ef[j] - np.nanmean(ef[j]); res.append(np.ptp(ej) / 2)
            print(f"  periódica {a:.0f}–{b:.0f} s: resíduo ±{np.ptp(ej) / 2:.3f} °C (filtrado; esp. < 0,3), "
                  f"em w0 {amp_w0(t[j], e[j]):.3f} °C, RMS {np.nanstd(ej):.3f}; d̂ em w0 = {amp_w0(t[j], dh[j]):.0f} cont.")
        met["amp"] = max(res)
    print(f"  u saturado: {np.sum((u >= U_MAX) | (u <= 0)) * np.median(np.diff(t)):.0f} s;  "
          f"Ta = {np.nanmin(ta):.2f}..{np.nanmax(ta):.2f} °C")
    figura(caminho, s)
    return met


def figura(caminho, s, formato="png"):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = s["tr"]
    fig, ax = plt.subplots(3, 1, figsize=(10, 7.5), sharex=True, gridspec_kw=dict(height_ratios=[3, 2, 1.4]))
    ax[0].plot(t, s["tp"], color=COR["tp"], lw=0.8, label="y = Tp")
    ax[0].plot(t, s["ref"], "--", color=COR["ref"], lw=1, label="r")
    ax[0].plot(t, s["ta"], color=COR["ta"], lw=0.8, label="Ta")
    ax[0].set_ylabel("[°C]"); ax[0].legend(loc="best", ncol=3, fontsize=8)
    ax[1].plot(t, s["u"], color=COR["u"], lw=0.8, drawstyle="steps-post", label="u")
    ax[1].plot(t, -s["dhat"], color=COR["dhat"], lw=0.8, label="−d̂ (compensação)")
    ax[1].axhline(U_MAX, ls=":", color=COR["umax"], lw=0.8, label="U_MAX")
    ax[1].set_ylabel("[cont.]"); ax[1].legend(loc="best", ncol=3, fontsize=8)
    ax[2].plot(t, s["w"], color=COR["w"], lw=0.8, drawstyle="steps-post")
    ax[2].set_ylabel("w cooler"); ax[2].set_xlabel("t [s] desde o início do trecho OBS")
    for a in ax:
        a.grid(True, alpha=0.3)
        for x in (1000, 1800, 2100, 2800, 3000):
            if t[-1] > x:
                a.axvline(x, color="0.6", lw=0.6, ls=":")
    obs = int(np.round(np.nanmean(s["obs"]))) if len(s["obs"]) else 0
    ax[0].set_title(f"{Path(caminho).name} — observador {NOME_OBS.get(obs, obs)}", fontsize=9)
    fig.tight_layout()
    saida = Path(caminho).with_name(Path(caminho).stem + "_analise." + formato)
    fig.savefig(saida, dpi=150)
    plt.close(fig)
    print(f"  figura: {saida}")


def comparacao(mets, pasta, formato="png"):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(10, 3.6))
    for m in sorted(mets, key=lambda m: m["obs"]):
        rot = f"observador {NOME_OBS.get(m['obs'], m['obs'])}"
        if "amp" in m:
            rot += f" (resíduo ±{m['amp']:.2f} °C"
            rot += f", ISE {m['ISE']:.0f})" if "ISE" in m else ")"
        ax.plot(m["t"], m["e"], lw=0.8, label=rot)
    ax.set_ylim(-4, 2)                        # os picos de ±10 °C das trocas da quadrada saem do quadro
    for x, n in ((1000, "W constante"), (1800, "triangular"), (2800, "degrau medido"), (3000, "fim")):
        ax.axvline(x, color="0.5", lw=0.7, ls=":")
        ax.text(x, 2, " " + n, fontsize=7, va="top")
    ax.set_xlabel("t [s]"); ax.set_ylabel("y − r [°C]"); ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
    ax.set_title("Erro de seguimento: degrau de W em 1000 s e perturbação periódica de 1800 a 3000 s", fontsize=9)
    fig.tight_layout()
    saida = Path(pasta) / f"proj2cdig_comparacao.{formato}"
    fig.savefig(saida, dpi=150)
    plt.close(fig)
    print(f"\nfigura de comparação: {saida}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="+")
    ap.add_argument("--t0", type=float, help="início do trecho (t_s da placa)")
    a = ap.parse_args()
    arqs = []
    for c in a.csv:                           # o PowerShell não expande * : expande aqui
        arqs += sorted(glob.glob(c)) if any(ch in c for ch in "*?[") else [c]
    if not arqs:
        raise SystemExit(f"nenhum arquivo encontrado: {a.csv}")
    mets = [analisa(c, a.t0) for c in arqs]
    if len(mets) >= 2:
        comparacao(mets, Path(arqs[0]).parent)


if __name__ == "__main__":
    main()
