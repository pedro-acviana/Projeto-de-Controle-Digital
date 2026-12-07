#!/usr/bin/env python3
"""
proj2cdig_plot.py — figuras dos CSV do proj2cdig (mesmo visual do gráfico do logger).
Cópia do proj1cdig_plot.py com o modo OBS e a curva −d̂ (compensação do observador) no painel de u.
Lê também os CSV antigos, de 9 colunas (Fase 0, gravados com o proj1cdig_logger.py).

Uso:
    python proj2cdig_plot.py dados/proj2cdig_ensaio_obs2_....csv
    python proj2cdig_plot.py dados/proj2cdig_ensaio_obs1_....csv --relatorio --modo OBS --senoide --formato pdf
    python proj2cdig_plot.py arquivo.csv --relatorio --duas-colunas --de 0 --ate 3600 --ta

Opções:
    --relatorio      figura para o relatório (largura de uma coluna do modelo IFAC, fonte 8 pt)
    --duas-colunas   com --relatorio: largura da página inteira
    --formato        png (padrão) ou pdf (vetorial, melhor para o LaTeX)
    --modo X         usa só as linhas do modo X (IDLE, SENS, OPEN, PRBS, CTRL, OBS)
    --de / --ate     recorte em segundos, contados do início do arquivo (ou do modo escolhido)
    --senoide        sombreia 1800–3000 s (perturbação periódica — triangular — do ensaio "f")
    --ta             com --relatorio: inclui o painel de Ta
    --umax           linha do limite do aquecedor (padrão 21000)
    --saida          nome do arquivo de saída
    --sem-metricas   sem o quadro de requisitos (tr, Mp, ts, resíduo) à direita do gráfico de tela

O logger também usa este módulo: o desenho ao vivo e o PNG salvo no Ctrl+C saem daqui.
"""
import argparse
import csv
import math
import statistics
from pathlib import Path

import numpy as np

import proj2cdig_metricas as M

U_MAX_PADRAO = 21000
W_FULL = 1023

COR = {
    "tp": "#c62828", "tp_media": "#7f0000", "ta": "#1565c0", "ref": "#212121",
    "u": "#2e7d32", "w": "#0097a7", "umax": "#c62828", "ise": "#fff3cd", "dhat": "#6a1b9a",
    "estavel": "#2e7d32", "variando": "#ef6c00", "aguardando": "#757575",
    "ok": "#2e7d32", "perto": "#ef6c00", "fora": "#c62828", "nd": "#616161",
    "faixa_ts": "#a5d6a7", "faixa_res": "#b3e5fc", "mp_lim": "#ef6c00",
}
ROTULO = {"ok": "ok", "perto": "perto", "fora": "FORA", "nd": ""}
N_LINHAS_MET = 14
LARG_TELA_MET = 15.0  # largura da janela com o quadro de requisitos [pol.]
X_QUADRO = 0.805      # coluna do quadro (fração da figura)
MEDIA_S = 30          # janela da média móvel de Tp [s]
MAX_PONTOS = 5000     # pontos desenhados por linha (o resto é dizimado só no desenho)


# ---------------------------------------------------------------- utilidades
def media_movel(t, y, janela_s=MEDIA_S):
    """Média móvel causal (últimos janela_s segundos), ignorando NaN."""
    y = np.asarray(y, float)
    if len(y) < 2:
        return y.copy()
    dt = float(np.median(np.diff(t))) or 1.0
    n = max(1, int(round(janela_s / dt)))
    ok = ~np.isnan(y)
    cs = np.concatenate([[0.0], np.cumsum(np.where(ok, y, 0.0))])
    cn = np.concatenate([[0], np.cumsum(ok)])
    i = np.arange(1, len(y) + 1)
    j = np.maximum(0, i - n)
    cnt = cn[i] - cn[j]
    with np.errstate(invalid="ignore", divide="ignore"):
        return np.where(cnt > 0, (cs[i] - cs[j]) / cnt, np.nan)


def estabilidade(t, tp, janela=300, media=30, limite=0.1):
    """Média dos últimos 30 s contra a média de 5 min antes. Devolve (estado, delta)."""
    if len(t) < media or t[-1] - t[0] < janela + media:
        return "aguardando", float("nan")
    agora = float(np.nanmean(tp[-media:]))
    i = int(np.searchsorted(t, t[-1] - janela, side="right")) - 1
    antes = float(np.nanmean(tp[max(0, i - media + 1):i + 1]))
    d = agora - antes
    return ("estavel" if abs(d) < limite else "variando"), d


def escala_tempo(t_rel):
    """Minutos; horas quando o trecho passa de 2 h."""
    if len(t_rel) and t_rel[-1] > 7200:
        return t_rel / 3600.0, "t [h]"
    return t_rel / 60.0, "t [min]"


def dizimar(*arrs):
    n = len(arrs[0])
    if n <= MAX_PONTOS:
        return arrs
    p = math.ceil(n / MAX_PONTOS)
    return tuple(a[::p] for a in arrs)


def ler_csv(caminho, modo=None):
    cols = {k: [] for k in ("t", "k", "modo", "u", "w", "tp", "ta", "ref", "aw", "dhat", "obs")}
    with open(caminho, encoding="utf-8") as f:
        for r in csv.DictReader(f):
            try:
                if modo and r["modo"] != modo:
                    continue
                cols["t"].append(float(r["t_s"])); cols["k"].append(int(r["k"]))
                cols["modo"].append(r["modo"]);    cols["u"].append(float(r["u"]))
                cols["w"].append(float(r["w"]));   cols["tp"].append(float(r["tp"]))
                cols["ta"].append(float(r["ta"])); cols["ref"].append(float(r["ref"]))
                cols["aw"].append(int(r["aw"]))
                cols["dhat"].append(float(r.get("dhat") or "nan"))      # CSV da Fase 0 não tem
                cols["obs"].append(int(r.get("obs") or 0))
            except (KeyError, ValueError, TypeError):
                continue
    d = {k: (np.array(v) if k != "modo" else v) for k, v in cols.items()}
    return d


# ---------------------------------------------------------------- painel
class Painel:
    """Monta e atualiza a figura. Serve para o gráfico ao vivo e para os PNG/PDF."""

    def __init__(self, fig, estilo="tela", umax=U_MAX_PADRAO, com_ta=True, ise=False, metricas=None):
        self.fig, self.estilo, self.umax, self.ise = fig, estilo, umax, ise
        # quadro de requisitos + faixas do tr/Mp/ts/resíduo (padrão: só no estilo de tela)
        self.metricas = (estilo == "tela") if metricas is None else (metricas and estilo == "tela")
        self.fw = None                     # última linha #METRICAS do firmware (dict)
        self._art_met = []
        tela = estilo == "tela"
        fs = 10 if tela else 8
        lw = 1.0 if tela else 0.8
        self.fs = fs

        alturas = [3, 1.4, 1.6] if com_ta else [3, 1.6]
        larg = fig.get_figwidth()                      # margens fixas em polegadas no relatório
        gs = fig.add_gridspec(len(alturas), 1, height_ratios=alturas, hspace=0.12,
                              left=0.08 if tela else 0.66 / larg, right=(0.755 if self.metricas else 0.92) if tela else 1 - 0.62 / larg,
                              top=0.90 if tela else 1 - 0.08 / fig.get_figheight(),
                              bottom=0.08 if tela else 0.45 / fig.get_figheight())
        self.a_tp = fig.add_subplot(gs[0])
        self.a_ta = fig.add_subplot(gs[1], sharex=self.a_tp) if com_ta else None
        self.a_u = fig.add_subplot(gs[-1], sharex=self.a_tp)
        self.a_w = self.a_u.twinx()

        a = self.a_tp
        self.l_tp, = a.plot([], [], color=COR["tp"], lw=lw * (0.7 if tela else 1), alpha=0.45 if tela else 1,
                            label="Tp")
        self.l_tpm, = a.plot([], [], color=COR["tp_media"], lw=lw * 1.8, label=f"Tp (média {MEDIA_S} s)")
        self.l_ref, = a.plot([], [], "--", color=COR["ref"], lw=lw * 1.2, label="ref")
        self.l_tpm.set_visible(tela)
        a.set_ylabel("Tp [°C]", fontsize=fs)
        if self.a_ta is not None:
            self.l_ta, = self.a_ta.plot([], [], color=COR["ta"], lw=lw, label="Ta")
            self.a_ta.set_ylabel("Ta [°C]", fontsize=fs)
        self.l_u, = self.a_u.plot([], [], color=COR["u"], lw=lw, drawstyle="steps-post",
                                  label="u aquecedor" if tela else "u")
        self.l_umax = self.a_u.axhline(umax, ls=":", color=COR["umax"], lw=lw,
                                       label=f"U_MAX = {umax}" if tela else "U_MAX")
        self.l_dh, = self.a_u.plot([], [], color=COR["dhat"], lw=lw, alpha=0.9,
                                   label="−d̂ (compensação)" if tela else "−d̂")
        self.l_w, = self.a_w.plot([], [], color=COR["w"], lw=lw, alpha=0.85, drawstyle="steps-post",
                                  label="w cooler" if tela else "w")
        self.a_u.set_ylabel("u [0–65535]" if tela else "u [cont.]", fontsize=fs, color=COR["u"])
        self.a_w.set_ylabel("w [0–1023]" if tela else "w [cont.]", fontsize=fs, color=COR["w"])
        self.a_w.set_ylim(0, W_FULL * 1.45)   # folga no topo para a legenda
        self.a_u.tick_params(axis="y", colors=COR["u"], labelsize=fs)
        self.a_w.tick_params(axis="y", colors=COR["w"], labelsize=fs)

        for ax in (self.a_tp, self.a_ta, self.a_u):
            if ax is None:
                continue
            ax.grid(True, alpha=0.3, lw=0.6)
            ax.tick_params(labelsize=fs)
            ax.margins(x=0.01)
            if ax is not self.a_u:
                plt_setp(ax.get_xticklabels(), visible=False)
        self._dh_visivel = None
        self._legenda_u()
        self._ref_visivel = None
        self._ise_patch = None

        if tela:
            self.txt = fig.text(0.08, 0.955, "", fontsize=fs - 0.5, family="monospace", va="center",
                                bbox=dict(boxstyle="round,pad=0.4", fc="#f5f5f5", ec="#bdbdbd"))
            self.selo = fig.text(0.985 if self.metricas else 0.92, 0.955, "", fontsize=fs + 1, weight="bold", color="white",
                                 ha="right", va="center",
                                 bbox=dict(boxstyle="round,pad=0.4", fc=COR["aguardando"], ec="none"))
        if self.metricas:
            fig.text(X_QUADRO, 0.895, "Requisitos do roteiro", fontsize=fs + 1, weight="bold", va="top")
            fig.text(X_QUADRO, 0.865, "Mp = 10 %, tr = 25 s, ts < 100 s\nresíduo da triangular < 0,3 °C",
                     fontsize=fs - 2, color="#616161", va="top")
            self.txt_met = [fig.text(X_QUADRO, 0.825 - i * 0.036, "", fontsize=fs - 0.5, family="monospace",
                                     va="top") for i in range(N_LINHAS_MET)]
            fig.text(X_QUADRO, 0.30, "faixa verde: ±2 % do degrau (ts)\n"
                                     "tracejado laranja: limite do Mp\n"
                                     "pontilhado: t10 e t90 (tr)\n"
                                     "traço-ponto: ts\n"
                                     "faixa azul: ref ± 0,3 °C (resíduo)\n"
                                     "Tp filtrado: média de 3 amostras",
                     fontsize=fs - 2, color="#616161", va="top", linespacing=1.5)

    def _legenda_u(self):
        hs = [self.l_u, self.l_umax] + ([self.l_dh] if self._dh_visivel else []) + [self.l_w]
        self.a_u.legend(handles=hs, loc="upper left", fontsize=self.fs - 1 if self.estilo == "tela" else self.fs - 2,
                        ncol=len(hs), framealpha=0.85, borderpad=0.3, handlelength=1.5, columnspacing=1.0)

    def atualizar(self, d):
        t = np.asarray(d["t"], float)
        if len(t) < 2:
            return
        t_rel = t - t[0]
        x, xlab = escala_tempo(t_rel)
        tp, ta = np.asarray(d["tp"], float), np.asarray(d["ta"], float)
        u, w, ref = np.asarray(d["u"], float), np.asarray(d["w"], float), np.asarray(d["ref"], float)
        modos = d["modo"]
        tpm = media_movel(t, tp)

        xs, tps, tpms, tas, us, ws, refs = dizimar(x, tp, tpm, ta, u, w, ref)
        self.l_tp.set_data(xs, tps)
        self.l_tpm.set_data(xs, tpms)
        ctrl = np.array([m in ("CTRL", "OBS") for m in modos])
        ref_plot = np.where(ctrl, ref, np.nan)
        self.l_ref.set_data(*dizimar(x, ref_plot))
        tem_ref = bool(ctrl.any())
        if tem_ref != self._ref_visivel:
            self._ref_visivel = tem_ref
            self.l_ref.set_visible(tem_ref)
            hs = [self.l_tp] + ([self.l_tpm] if self.estilo == "tela" else []) + ([self.l_ref] if tem_ref else [])
            self.a_tp.legend(handles=hs, loc="best", fontsize=self.fs - 1 if self.estilo == "tela" else self.fs - 2,
                             framealpha=0.85, ncol=len(hs), borderpad=0.3, handlelength=1.5)
        if self.a_ta is not None:
            self.l_ta.set_data(xs, tas)
        self.l_u.set_data(xs, us)
        dh = np.asarray(d.get("dhat", np.full(len(t), np.nan)), float)
        self.l_dh.set_data(*dizimar(x, -dh))
        tem_dh = bool(np.isfinite(dh).any())
        if tem_dh != self._dh_visivel:
            self._dh_visivel = tem_dh
            self.l_dh.set_visible(tem_dh)
            self._legenda_u()
        self.l_w.set_data(xs, ws)

        for ax in (self.a_tp, self.a_ta):
            if ax is not None:
                ax.relim(); ax.autoscale_view()
        self.a_u.set_xlim(x[0], x[-1] if x[-1] > x[0] else x[0] + 1)
        lo = min(0.0, float(np.nanmin(-dh)) if tem_dh else 0.0)
        self.a_u.set_ylim(lo * 1.1, max(self.umax, np.nanmax(u) if len(u) else 0) * 1.4)   # folga para a legenda
        self.a_u.set_xlabel(xlab, fontsize=self.fs)

        if self.ise:                                  # aqui: janela da perturbação periódica do ensaio "f"
            fator = 3600.0 if xlab == "t [h]" else 60.0
            if self._ise_patch is None:
                self._ise_patch = self.a_tp.axvspan(1800 / fator, 3000 / fator, color=COR["ise"], zorder=0,
                                                    label="perturbação periódica")

        if self.metricas:
            fator = 3600.0 if xlab == "t [h]" else 60.0
            self._desenha_metricas(d, t, tp, ref, u, w, modos, fator)

        if self.estilo == "tela":
            sd = statistics.pstdev([v for v in tp[-100:] if not math.isnan(v)]) if len(tp) > 2 else float("nan")
            estado, delta = estabilidade(t, tp)
            self.txt.set_text(
                f"{modos[-1]} u={u[-1]:.0f} w={w[-1]:.0f} │ "
                f"Tp={tp[-1]:.3f} Ta={ta[-1]:.3f} °C │ "
                f"σ(Tp,{min(100, len(tp))})={sd:.4f} │ Δ5min={delta:+.3f} °C")
            rot = {"estavel": "ESTÁVEL", "variando": "ainda variando",
                   "aguardando": "aguardando 5,5 min"}[estado]
            self.selo.set_text(rot)
            self.selo.get_bbox_patch().set_facecolor(COR[estado])


    # ------------------------------------------------------------ métricas do roteiro
    def firmware(self, linha):
        """Recebe a linha #METRICAS do firmware (logger ao vivo ou .log no PNG)."""
        m = M.le_metricas_firmware(linha)
        if m is not None:
            self.fw = m

    def _desenha_metricas(self, d, t, tp, ref, u, w, modos, fator):
        for a in self._art_met:
            a.remove()
        self._art_met = []
        av = M.avalia(t, tp, ref, u, w, modos, u_max=self.umax)
        X = lambda tt: (tt - t[0]) / fator
        a = self.a_tp
        linhas = []                                    # (texto, nível)

        g = av["degrau"]
        if g is not None:
            r0, r1 = g["r0"], g["r1"]
            dr = r1 - r0
            xa, xb = X(g["t0"]), X(g["t0"] + M.JANELA_DEGRAU_S)
            meia = abs(dr) * M.FAIXA_TS
            self._art_met.append(a.fill_between([xa, xb], r1 - meia, r1 + meia, color=COR["faixa_ts"],
                                                alpha=0.55, lw=0, zorder=0.5))
            self._art_met += a.plot([xa, xb], [r1 + dr * M.MP_ALVO / 100] * 2, ls="--", lw=1,
                                    color=COR["mp_lim"], zorder=1)
            for tt, cor in ((g["t10"], "#757575"), (g["t90"], "#757575")):
                if np.isfinite(tt):
                    self._art_met.append(a.axvline(X(g["t0"] + tt), color=cor, lw=0.8, ls=":", zorder=1))
            ts_ok = np.isfinite(g["ts"]) and not (not g["completo"] and g["fora_agora"])
            if ts_ok:
                self._art_met.append(a.axvline(X(g["t0"] + g["ts"]), lw=1.1, ls="-.", zorder=1,
                                               color=COR[M.nivel(g["ts"], *M.TS_TOL)]))

            un = "h" if fator == 3600 else "min"
            linhas.append((f"Degrau {r0:.0f}→{r1:.0f} °C em {X(g['t0']):.1f} {un}", "titulo"))
            if not g["completo"]:
                linhas.append((f"  medindo: {g['decorrido']:.0f} de {M.JANELA_DEGRAU_S:.0f} s", "nd"))
            if g["sat"]:
                linhas.append(("  * u saturou no degrau", "fora"))
            if np.isfinite(g["tr"]):
                nv = M.nivel(abs(g["tr"] - M.TR_ALVO), *M.TR_TOL)
                linhas.append((f"  tr {g['tr']:6.1f} s  alvo 25   {ROTULO[nv]}", nv))
            else:
                linhas.append(("  tr  aguardando 90 %", "nd"))
            nv = M.nivel(g["mp"], *M.MP_TOL)
            linhas.append((f"  Mp {g['mp']:6.1f} %  alvo 10   {ROTULO[nv]}", nv))
            if g["completo"]:
                if np.isfinite(g["ts"]):
                    nv = M.nivel(g["ts"], *M.TS_TOL)
                    linhas.append((f"  ts {g['ts']:6.1f} s  < 100    {ROTULO[nv]}", nv))
                else:
                    linhas.append((f"  ts  > {M.JANELA_DEGRAU_S:.0f} s (não assentou) FORA", "fora"))
            elif g["fora_agora"]:
                nv = "fora" if g["decorrido"] >= M.TS_MAX else "nd"
                linhas.append((f"  ts  > {g['decorrido']:.0f} s (fora da faixa) {ROTULO[nv]}", nv))
            else:
                nv = M.nivel(g["ts"], *M.TS_TOL)
                linhas.append((f"  ts {g['ts']:6.1f} s  provisório", nv))
        else:
            linhas.append(("Degrau: nenhum em malha fechada", "nd"))

        linhas.append(("", "nd"))
        p = av["periodica"]
        if p is not None:
            linhas.append(("Cooler periódico", "titulo"))
            if not np.isfinite(p["res"]):
                linhas.append((f"  aguardando {M.PERIODO_W0:.0f} s com ref fixa", "nd"))
            elif p["malha_fechada"]:
                self._art_met.append(a.fill_between([X(p["t_ini"]), X(p["t_fim"])], p["ref"] - M.RES_MAX,
                                                    p["ref"] + M.RES_MAX, color=COR["faixa_res"], alpha=0.5,
                                                    lw=0, zorder=0.4))
                nv = M.nivel(p["res"], *M.RES_TOL)
                linhas.append((f"  resíduo ±{p['res']:.3f} °C  {ROTULO[nv]}", nv))
            else:
                linhas.append((f"  malha aberta: Tp ±{p['res']:.3f} °C", "nd"))
        elif av["regime"] is not None:
            e = av["regime"]["erro"]
            nv = M.nivel(abs(e), 0.1, 0.3)
            linhas.append(("Regime (últimos 60 s)", "titulo"))
            linhas.append((f"  erro {e:+.3f} °C   {ROTULO[nv]}", nv))

        if self.fw is not None:
            f = self.fw
            linhas.append(("", "nd"))
            linhas.append((f"Firmware, degrau de {f['t_degrau']} s", "titulo"))
            linhas.append((f"  tr {f['tr']:.1f} s  Mp {f['mp']:.1f} %", "nd"))
            linhas.append((f"  ts {f['ts']:.1f} s  ISE {f['ise']:.0f}", "nd"))

        for i, txt in enumerate(self.txt_met):
            if i < len(linhas):
                txt.set_text(linhas[i][0]); txt.set_visible(True)
                txt.set_color("#212121" if linhas[i][1] == "titulo" else COR[linhas[i][1]])
                txt.set_weight("bold" if linhas[i][1] == "titulo" else "normal")
            else:
                txt.set_visible(False)


def plt_setp(objs, **kw):
    for o in objs:
        o.set(**kw)


# ---------------------------------------------------------------- PNG / PDF a partir do CSV
def salvar(csv_path, saida=None, estilo="tela", umax=U_MAX_PADRAO, modo=None, de=None, ate=None,
           ise=False, com_ta=None, duas_colunas=False, formato="png", metricas=None):
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg

    d = ler_csv(csv_path, modo)
    if len(d["t"]) < 2:
        print(f"[plot] {csv_path}: poucas amostras, nada a desenhar")
        return None
    t_rel = d["t"] - d["t"][0]
    sel = np.ones(len(t_rel), bool)
    if de is not None:
        sel &= t_rel >= de
    if ate is not None:
        sel &= t_rel <= ate
    d = {k: (v[sel] if k != "modo" else [m for m, s in zip(v, sel) if s]) for k, v in d.items()}

    if com_ta is None:
        com_ta = estilo == "tela"
    if estilo == "tela":
        tam = (LARG_TELA_MET if metricas is not False else 12, 7.5)
    else:
        tam = (7.0, 3.6 if not com_ta else 4.4) if duas_colunas else (3.4, 3.0 if not com_ta else 3.8)
    fig = Figure(figsize=tam, dpi=150 if estilo == "tela" else 300)
    FigureCanvasAgg(fig)
    p = Painel(fig, estilo, umax, com_ta=com_ta, ise=ise, metricas=metricas)
    if p.metricas:                                     # linha #METRICAS do firmware, se houver no .log
        log = Path(csv_path).with_suffix(".log")
        if log.exists():
            for linha in log.read_text(encoding="utf-8", errors="replace").splitlines():
                p.firmware(linha)
    p.atualizar(d)

    if saida is None:
        suf = "" if estilo == "tela" else "_relatorio"
        saida = Path(csv_path).with_name(Path(csv_path).stem + suf + "." + formato)
    fig.savefig(saida)
    print(f"[plot] figura salva em {saida}")
    return saida


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--relatorio", action="store_true")
    ap.add_argument("--duas-colunas", action="store_true")
    ap.add_argument("--formato", choices=["png", "pdf"], default="png")
    ap.add_argument("--modo")
    ap.add_argument("--de", type=float)
    ap.add_argument("--ate", type=float)
    ap.add_argument("--senoide", action="store_true")
    ap.add_argument("--ta", action="store_true")
    ap.add_argument("--umax", type=int, default=U_MAX_PADRAO)
    ap.add_argument("--saida")
    ap.add_argument("--sem-metricas", action="store_true", help="sem o quadro de requisitos (estilo de tela)")
    a = ap.parse_args()
    estilo = "relatorio" if a.relatorio else "tela"
    salvar(a.csv, a.saida, estilo, a.umax, a.modo, a.de, a.ate, a.senoide,
           com_ta=(a.ta if a.relatorio else True), duas_colunas=a.duas_colunas, formato=a.formato,
           metricas=False if a.sem_metricas else None)


if __name__ == "__main__":
    main()
