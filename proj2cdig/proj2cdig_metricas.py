#!/usr/bin/env python3
"""
proj2cdig_metricas.py — métricas do roteiro do Prj2, compartilhadas pelo gráfico ao vivo do logger,
pelo PNG do proj2cdig_plot.py e pelo proj2cdig_analise.py (mesmas contas nos três).

Definições (iguais às de metricas_degrau2 no firmware):
  * Tp filtrado = média centrada de 3 amostras (nas pontas, de 2): tira o ruído do sensor, não o sobrepasso;
  * tr = tempo de 10 % a 90 % do degrau (interpolado);  Mp = pico acima de r1, em % do degrau;
  * ts = tempo, desde a troca de referência, até Tp filtrado entrar de vez na faixa r1 ± 2 % do degrau,
    medido numa janela de JANELA_DEGRAU_S (200 s, como 2800–3000 s no ensaio f);
  * resíduo da perturbação periódica = meia amplitude pico a pico de (Tp filtrado − ref) no último período
    2π/w0, com a referência constante nesse período.

Especificação do grupo 2: Mp = 10 %, Tr = 25 s, ts < 100 s, resíduo da triangular < 0,3 °C.
"""
import math
import re

import numpy as np

W0 = 0.065                          # rad/s (período 96,7 s)
PERIODO_W0 = 2 * math.pi / W0
MP_ALVO = 10.0                      # %
TR_ALVO = 25.0                      # s
TS_MAX = 100.0                      # s
RES_MAX = 0.3                       # °C
FAIXA_TS = 0.02                     # faixa do ts: ±2 % do degrau
JANELA_DEGRAU_S = 200.0             # janela de medida do degrau (firmware: 2800–3000 s)
U_MIN, U_MAX = 0, 21000
MODOS_MF = ("CTRL", "OBS")          # modos com referência (malha fechada)

# Tolerâncias só para a cor do quadro (verde / laranja / vermelho)
MP_TOL = (MP_ALVO, 15.0)            # ≤ 10 verde, ≤ 15 laranja ("perto"), acima vermelho
TR_TOL = (5.0, 10.0)                # |tr − 25| ≤ 5 verde, ≤ 10 laranja
TS_TOL = (TS_MAX, 1.2 * TS_MAX)
RES_TOL = (RES_MAX, 1.2 * RES_MAX)


def filtra3(y):
    """Média móvel centrada de 3 amostras (nas pontas, de 2)."""
    y = np.asarray(y, float)
    f = np.convolve(y, np.ones(3) / 3, "same")
    if len(y) > 1:
        f[0] = y[:2].mean()
        f[-1] = y[-2:].mean()
    return f


def degrau_detalhe(t, y, r0, r1):
    """tr, Mp, ts de um degrau r0 → r1 (t a partir da troca; y já filtrado), com os instantes para o desenho.
    ts = NaN quando a última amostra ainda está fora da faixa (não assentou dentro da janela)."""
    t = np.asarray(t, float)
    yn = (np.asarray(y, float) - r0) / (r1 - r0)

    def cruz(nv):
        acima = yn >= nv
        if not acima.any():
            return float("nan")
        i = int(np.argmax(acima))
        if i == 0:
            return float(t[0])
        return float(t[i - 1] + (nv - yn[i - 1]) / (yn[i] - yn[i - 1]) * (t[i] - t[i - 1]))

    t10, t90 = cruz(0.1), cruz(0.9)
    ip = int(np.nanargmax(yn)) if len(yn) else 0
    mp = max(0.0, (float(yn[ip]) - 1) * 100) if len(yn) else float("nan")
    fora = np.where(np.abs(yn - 1) > FAIXA_TS)[0]
    if not len(fora):
        ts = 0.0
    elif fora[-1] + 1 < len(t):
        ts = float(t[fora[-1] + 1] - t[0])
    else:
        ts = float("nan")
    return dict(tr=t90 - t10, mp=mp, ts=ts, t10=t10, t90=t90, t_pico=float(t[ip]) if len(t) else float("nan"),
                fora_agora=bool(len(yn) and abs(yn[-1] - 1) > FAIXA_TS))


def metr_degrau(t, y, r0, r1):
    """tr 10–90 % (interpolado), Mp [%] e ts 2 % de um degrau de r0 para r1 (y já filtrado)."""
    m = degrau_detalhe(t, y, r0, r1)
    return m["tr"], m["mp"], m["ts"]


def _ultimo_trecho_mf(modos):
    """Índice do início do último trecho contínuo em malha fechada, ou None."""
    n = len(modos)
    if not n or modos[-1] not in MODOS_MF:
        return None
    i = n - 1
    while i > 0 and modos[i - 1] in MODOS_MF:
        i -= 1
    return i


def avalia(t, tp, ref, u, w, modos, u_max=U_MAX):
    """Métricas do instante atual (para o gráfico ao vivo). Devolve um dict:
       degrau:   None ou dict(t0, r0, r1, tr, mp, ts, t10, t90, completo, decorrido, sat, fora_agora)
       periodica: None ou dict(t_ini, t_fim, res, ref, malha_fechada)
       regime:   None ou dict(t_ini, erro)   (malha fechada, ref e cooler constantes)"""
    t = np.asarray(t, float)
    out = {"degrau": None, "periodica": None, "regime": None}
    if len(t) < 5:
        return out
    tp, ref = np.asarray(tp, float), np.asarray(ref, float)
    u, w = np.asarray(u, float), np.asarray(w, float)
    i0 = _ultimo_trecho_mf(modos)
    mf = i0 is not None

    # ---- último degrau de referência no trecho em malha fechada
    t_ref_cte = t[i0] if mf else t[0]           # desde quando a referência está constante
    if mf:
        trocas = np.where(np.abs(np.diff(ref[i0:])) > 0.05)[0]
        if len(trocas):
            i = i0 + int(trocas[-1]) + 1
            t_ref_cte = t[i]
            r0, r1 = float(ref[i - 1]), float(ref[i])
            j = int(np.searchsorted(t, t[i] + JANELA_DEGRAU_S, side="left"))
            sl = slice(i, max(j, i + 1))
            m = degrau_detalhe(t[sl] - t[i], filtra3(tp[sl]), r0, r1)
            m.update(t0=float(t[i]), r0=r0, r1=r1, completo=j < len(t),
                     decorrido=float(t[sl][-1] - t[i]),
                     sat=bool(((u[sl] >= u_max) | (u[sl] <= U_MIN)).any()))
            out["degrau"] = m

    # ---- perturbação periódica: w variando no último período
    ult = t >= t[-1] - PERIODO_W0
    if t[-1] - t[0] >= PERIODO_W0 and np.ptp(w[ult]) > 20:
        # depois de um degrau, espera 100 s de transitório antes do período (como 2100–2400 s na análise)
        folga = 100.0 if out["degrau"] is not None else 0.0
        cheio = t[-1] - PERIODO_W0 >= t_ref_cte + folga
        if cheio:
            if mf:
                e = filtra3(tp[ult]) - ref[ult]
                res = float(np.ptp(e - np.nanmean(e)) / 2)
            else:                                # malha aberta: oscilação de Tp sem a tendência lenta
                tt, yy = t[ult], filtra3(tp[ult])
                yy = yy - np.polyval(np.polyfit(tt - tt[0], yy, 1), tt - tt[0])
                res = float(np.ptp(yy) / 2)
            out["periodica"] = dict(t_ini=float(t[ult][0]), t_fim=float(t[-1]), res=res,
                                    ref=float(ref[-1]) if mf else float("nan"), malha_fechada=mf)
        else:
            out["periodica"] = dict(t_ini=float("nan"), t_fim=float(t[-1]), res=float("nan"),
                                    ref=float(ref[-1]) if mf else float("nan"), malha_fechada=mf)
    # ---- erro de regime (malha fechada, ref constante ≥ 60 s, fora da janela do degrau, cooler constante)
    elif mf and t[-1] - t_ref_cte >= max(60.0, JANELA_DEGRAU_S if out["degrau"] else 60.0):
        ult60 = t >= t[-1] - 60
        out["regime"] = dict(t_ini=float(t[ult60][0]), erro=float(np.nanmean(tp[ult60] - ref[ult60])))
    return out


# ---- linha #METRICAS do firmware
_RE_FW = re.compile(r"#METRICAS degrau de (\d+) s \(([\d.]+)->([\d.]+) C.*?tr=([-\w.]+) s Mp=([-\w.]+) % "
                    r"ts=([-\w.]+) s \| ISE\(([\d-]+) s\)=([-\w.]+)(?: \| observador (.*))?")


def le_metricas_firmware(linha):
    """Converte a linha #METRICAS do firmware num dict (ou None se não for ela)."""
    m = _RE_FW.search(linha or "")
    if not m:
        return None
    f = lambda s: float(s) if s.lower() != "nan" else float("nan")
    return dict(t_degrau=int(m.group(1)), r0=f(m.group(2)), r1=f(m.group(3)), tr=f(m.group(4)),
                mp=f(m.group(5)), ts=f(m.group(6)), ise_jan=m.group(7), ise=f(m.group(8)),
                obs=(m.group(9) or "").strip())


def nivel(valor, verde, laranja):
    """'ok', 'perto', 'fora' ou 'nd' para |valor| comparado a dois limites."""
    if valor is None or not np.isfinite(valor):
        return "nd"
    return "ok" if valor <= verde else ("perto" if valor <= laranja else "fora")
