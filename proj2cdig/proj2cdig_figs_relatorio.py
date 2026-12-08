"""proj2cdig_figs_relatorio.py — figuras de projeto do relatório do Prj2 (rPrj2CDig).

Usa as mesmas contas do proj2cdig_sim.py (que replica as seções 2 a 4 do proj2cdig_m.m) e grava em
../relatorios/proj2cdig_relatorio/figs/:
  proj2cdig_yr_polos.pdf        resposta Y/R ao degrau (tr, Mp, ts) e mapa de polos (controlador e observador)
  proj2cdig_freq_pert.pdf       |Y/D| em frequência: malha aberta, malha fechada sem e com observador (adotado e regra
                                do professor); ω0, 2ω0, 3ω0, 5ω0
  proj2cdig_harmonicas.pdf      harmônicas de Tp: malha aberta medida × triangular ideal; b 1 medido × previsto (03/12)
  proj2cdig_testes_mf.pdf       testes em malha fechada de 03/12: faixa 577..1023 (projeto antigo) e 750..950 (novo)
  proj2cdig_triangular_ma.pdf   triangular em malha aberta (03/12, madrugada): Tp e w
Também imprime os números citados no texto (ganhos em ω0, 3ω0, 5ω0 e resíduo previsto da triangular).

Uso:  python proj2cdig_figs_relatorio.py [--fator 14]
Dependências: numpy, scipy, matplotlib.
"""
import argparse
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

import proj2cdig_sim as S

SAIDA = Path(__file__).resolve().parent.parent / 'relatorios' / 'proj2cdig_relatorio' / 'figs'
plt.rcParams.update({'font.family': 'serif', 'font.size': 8, 'axes.titlesize': 8, 'legend.fontsize': 7,
                     'lines.linewidth': 1.0, 'axes.grid': True, 'grid.alpha': 0.3, 'savefig.bbox': 'tight'})
COR = {'ma': '0.45', 'b0': '#c0392b', 'b1': '#1f5fa8', 'ref': '0.2'}


def malha_fechada(P, O, comp):
    """Malha linear completa (planta Euler + canal I + observador) com entrada d (em contagens de u) e
    saída y. Estado [x(4) | xi | ξ̂(n)]. comp = 1 compensa d̂ (b 1), 0 não compensa (b 0)."""
    A, B, C = P['A'], P['B'], P['C']
    Ao, Bo, Co, L, Dp = O['Ao'], O['Bo'][:, None], O['Co'][None, :], O['L'][:, None], O['Dp'][None, :]
    n = Ao.shape[0]
    # u = Nb r + Ki xi − K x̂ − comp·d̂   (r = 0 aqui)
    Ku = np.hstack([np.zeros((1, 4)), [[P['Ki']]], -np.hstack([P['K'][None, :], np.zeros((1, n - 4))]) - comp * Dp])
    N = 4 + 1 + n
    Acl = np.zeros((N, N))
    Acl[:4, :4] = A;                       Acl[:4, :] += B @ Ku
    Acl[4, :4] = -C[0];                    Acl[4, 4] = 1
    Acl[5:, :4] = L @ C;                   Acl[5:, 5:] = Ao - L @ Co;   Acl[5:, :] += Bo @ Ku
    Bd = np.zeros((N, 1)); Bd[:4] = B
    Cy = np.zeros((1, N)); Cy[0, :4] = C[0]
    return Acl, Bd, Cy


def resp_freq(A, B, C, w, Ts):
    z = np.exp(1j * w * Ts)
    I = np.eye(A.shape[0])
    return np.array([(C @ np.linalg.solve(zi * I - A, B))[0, 0] for zi in z])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--fator', type=float, default=14.0)
    ap.add_argument('--bancada-antiga', action='store_true',
                    help='refaz também as figuras dos testes de 03/12 (exige o modelo de 12/11 no proj2cdig_sim.py)')
    a = ap.parse_args()
    SAIDA.mkdir(parents=True, exist_ok=True)

    P, z, wn = S.projeto_spec()
    sp = -z * wn + 1j * wn * np.sqrt(1 - z * z)
    OS = S.observador(P, a.fator, False, sp)
    Ts = P['Ts']

    # ---------- Figura 1: Y/R e polos ----------
    t, y = S.degrau_linear(P, 80)
    tr, mp, ts = S.metr(t, y)
    fig, ax = plt.subplots(1, 2, figsize=(3.4, 2.05), gridspec_kw={'width_ratios': [1.2, 1]})
    ax[0].step(t, y, where='post', color=COR['b1'])
    ax[0].axhline(1, color=COR['ref'], lw=0.6, ls='--')
    for f in (0.98, 1.02):
        ax[0].axhline(f, color='0.6', lw=0.5, ls=':')
    ax[0].set_xlim(0, 200); ax[0].set_ylim(0, 1.2)
    ax[0].set_xlabel('t [s]'); ax[0].set_ylabel('y / r')
    ax[0].set_title(f'$t_r$ = {tr:.1f} s, $M_p$ = {mp:.1f} %, $t_s$ = {ts:.0f} s')
    th = np.linspace(0, 2 * np.pi, 400)
    ax[1].plot(np.cos(th), np.sin(th), color='0.5', lw=0.6)
    pc = np.array(P['pz'], dtype=complex)
    ax[1].plot(pc.real, pc.imag, 'x', color=COR['b1'], ms=5, mew=1.1, label='controlador')
    ax[1].plot(OS['po'].real, OS['po'].imag, 's', mfc='none', color=COR['b0'], ms=3.5, mew=0.8, label='observador')
    ax[1].plot([P['zz']], [0], 'o', mfc='none', color='k', ms=4, mew=0.7, label='zero do processo')
    ax[1].set_aspect('equal'); ax[1].set_xlim(-0.3, 1.1); ax[1].set_ylim(-0.7, 0.7)
    ax[1].set_xlabel('Re z'); ax[1].set_ylabel('Im z')
    ax[1].legend(loc='upper center', bbox_to_anchor=(0.45, -0.40), fontsize=5.5, handletextpad=0.2,
                 borderpad=0.3, ncol=2, columnspacing=0.6, frameon=False)
    fig.tight_layout(w_pad=0.6)
    fig.savefig(SAIDA / 'proj2cdig_yr_polos.pdf')
    print(f'Y/R: tr {tr:.2f} s, Mp {mp:.2f} %, ts {ts:.1f} s;  zeta {z:.4f}, wn {wn:.5f}')
    print('polos do observador', np.round(OS['po'], 4), '|po|', np.round(np.abs(OS['po']), 3))

    # ---------- Figura 2: resposta em frequência à perturbação ----------
    w = np.sort(np.r_[np.logspace(-3.3, np.log10(np.pi / Ts) - 0.01, 1500), S.w0 * (1 + np.linspace(-1e-3, 1e-3, 41))])
    A, B, C = P['A'], P['B'], P['C']
    Gma = resp_freq(A, B, C, w, Ts) / S.Kp                    # °C por °C de efeito estático da perturbação
    H0 = resp_freq(*malha_fechada(P, OS, 0), w, Ts) / S.Kp
    H1 = resp_freq(*malha_fechada(P, OS, 1), w, Ts) / S.Kp
    OP = S.observador(P, a.fator, False, sp, r_osc=0.95)      # oscilador lento, testado e descartado em 06/12
    H1p = resp_freq(*malha_fechada(P, OP, 1), w, Ts) / S.Kp
    fig, ax = plt.subplots(figsize=(3.4, 2.45))
    ax.loglog(w, np.abs(Gma), color=COR['ma'], ls='--', label='malha aberta')
    ax.loglog(w, np.abs(H0), color=COR['b0'], label='malha fechada, sem observador (b 0)')
    ax.loglog(w, np.abs(H1p), color=COR['b1'], lw=0.7, ls=(0, (3, 1.5)),
              label=r'oscilador em $|z|=0{,}95$ (descartado)')
    ax.loglog(w, np.abs(H1), color=COR['b1'], label='regra do professor, adotado (b 1)')
    for k, lab in ((1, r'$\omega_0$'), (2, r'$2\omega_0$'), (3, r'$3\omega_0$'), (5, r'$5\omega_0$')):
        ax.axvline(k * S.w0, color='0.5', lw=0.5, ls=':')
        ax.text(k * S.w0 * 0.97, 1.3e-4, lab, fontsize=5.5, color='0.3', ha='right', va='bottom', rotation=90)
    ax.set_xlim(w[0], w[-1]); ax.set_ylim(1e-4, 3)
    ax.set_xlabel(r'$\omega$ [rad/s]'); ax.set_ylabel(r'$|Y/D|\,/\,K_p$')
    ax.legend(loc='upper center', bbox_to_anchor=(0.45, -0.28), fontsize=5.6, ncol=2, frameon=False,
              columnspacing=0.8, handlelength=1.8)
    fig.tight_layout()
    fig.savefig(SAIDA / 'proj2cdig_freq_pert.pdf')
    figura_ensaio_1h()
    if a.bancada_antiga:          # figuras dos testes de 03/12: só fazem sentido com o modelo de 12/11
        figuras_bancada(P, OS, OP, Ts)

    def em(H, wk):
        return float(np.abs(np.interp(wk, w, np.abs(H))))
    print('ganho |Y/D|/Kp      w0      3w0     5w0     pico (w)')
    for nome, H in (('malha aberta', Gma), ('b 0', H0), ('b 1', H1)):
        i = np.argmax(np.abs(H) * (w > 0.01))
        print(f'{nome:13s} {em(H, S.w0):7.4f} {em(H, 3 * S.w0):7.4f} {em(H, 5 * S.w0):7.4f}   '
              f'{np.abs(H)[i]:.3f} ({w[i]:.4f})')
    # resíduo previsto da triangular: amplitude de pico A_W (em °C de efeito estático) → série de Fourier
    for AW in (S.AMP_W,):
        for nome, H in (('malha aberta', Gma), ('b 0', H0), ('b 1', H1)):
            harm = [8 / np.pi ** 2 / k ** 2 * AW * em(H, k * S.w0) for k in (1, 3, 5, 7)]
            print(f'AMP_W = {AW}: {nome:13s} harmônicas 1,3,5,7 -> ' + ', '.join(f'{h:.3f}' for h in harm)
                  + f'   soma {sum(harm):.3f} °C')
    print('figuras em', SAIDA)


def figuras_bancada(P, OS, OP, Ts):
    """Figuras com os CSVs de 03/12 (malha aberta, teste de resíduo e teste de confirmação)."""
    import proj2cdig_harmonicas as Hm
    dados = Path(__file__).resolve().parent / 'dados'
    conf = dados / 'proj2cdig_teste_confirmacao_2026-12-03_16-29-04.csv'
    if not (Hm.MA.exists() and Hm.TESTE.exists() and conf.exists()):
        print('(CSVs de 03/12 ausentes: figuras de bancada puladas)')
        return
    wk = np.arange(1, Hm.NH + 1) * S.w0
    G = resp_freq(P['A'], P['B'], P['C'], wk, Ts)
    H1p = resp_freq(*malha_fechada(P, OP, 1), wk, Ts)
    t, y, hh = Hm.le(Hm.MA)
    Cma, _, _ = Hm.harmonicas(t, y, hh, '03:11:18', '99:99:99', 2)
    t2, y2, hh2 = Hm.le(Hm.TESTE)
    Cb1, _, _ = Hm.harmonicas(t2, y2, hh2, '12:08:37', '12:33:22', 5)
    tri = np.array([abs(Cma[0]) / k ** 2 * abs(G[k - 1] / G[0]) if k % 2 else 0 for k in range(1, 6)])

    # ---------- Figura 3: harmônicas ----------
    k = np.arange(1, 6)
    fig, ax = plt.subplots(1, 2, figsize=(3.4, 1.7), sharey=False)
    lw = 0.38
    ax[0].bar(k - lw / 2, abs(Cma[:5]), lw, color=COR['ma'], label='medido')
    ax[0].bar(k + lw / 2, tri, lw, color='none', edgecolor='k', lw=0.6, label='triangular ideal')
    ax[0].set_title('malha aberta', fontsize=7); ax[0].set_ylabel('amplitude em $T_p$ [°C]')
    ax[1].bar(k - lw / 2, abs(Cb1[:5]), lw, color=COR['b1'], label='medido')
    ax[1].bar(k + lw / 2, abs((Cma * H1p / G)[:5]), lw, color='none', edgecolor=COR['b1'], lw=0.6, label='previsto')
    ax[1].set_title('malha fechada, $b$ 1 (regra do prof.)', fontsize=7)
    for a_ in ax:
        a_.set_xticks(k); a_.set_xticklabels([f'{i}$\\omega_0$' if i > 1 else '$\\omega_0$' for i in k], fontsize=6)
        a_.legend(fontsize=5.5, frameon=False); a_.grid(axis='x', visible=False)
    fig.tight_layout(w_pad=0.5)
    fig.savefig(SAIDA / 'proj2cdig_harmonicas.pdf')

    # ---------- Figura 4: testes em malha fechada ----------
    def trecho(arq, a, b, n_per):
        tt, yy, hhh = Hm.le(arq)
        i0, i1 = np.searchsorted(hhh, a), np.searchsorted(hhh, b)
        T, Y = tt[i0:i1], yy[i0:i1]
        T0 = T[-1] - n_per * 2 * np.pi / S.w0
        s = T >= T0
        return (T[s] - T0) / 60, Y[s] - 50
    fig, ax = plt.subplots(2, 1, figsize=(3.4, 2.6), sharex=True)
    for arq, a, b, cor, lab in ((Hm.TESTE, '12:33:22', '12:47:36', COR['b0'], '$b$ 0'),
                                (Hm.TESTE, '12:08:37', '12:33:22', COR['b1'], '$b$ 1 (regra do professor)')):
        T, Y = trecho(arq, a, b, 6)
        ax[0].plot(T, Y, color=cor, lw=0.7, label=lab)
    ax[0].set_title('cooler 577..1023 (03/12, 11h31)', fontsize=7)
    for arq, a, b, cor, lab in ((conf, '17:02:31', '17:10:45', COR['b0'], '$b$ 0'),
                                (conf, '16:46:00', '17:02:14', COR['b1'], '$b$ 1 (adotado)')):
        T, Y = trecho(arq, a, b, 5 if lab == '$b$ 0' else 6)
        ax[1].plot(T, Y, color=cor, lw=0.7, label=lab)
    ax[1].set_title('cooler 750..950, observador adotado (03/12, 16h29)', fontsize=7)
    for a_ in ax:
        a_.axhspan(-0.3, 0.3, color='0.85', zorder=0)
        a_.set_ylabel('$T_p - 50$ [°C]'); a_.legend(fontsize=5.5, loc='lower right', ncol=2, framealpha=0.85)
    ax[0].set_ylim(-9, 8); ax[1].set_ylim(-3.2, 2.6); ax[1].set_xlim(0, 6 * 2 * np.pi / S.w0 / 60)
    ax[1].set_xlabel('t [min] (últimos períodos de cada trecho)')
    fig.tight_layout(h_pad=0.4)
    fig.savefig(SAIDA / 'proj2cdig_testes_mf.pdf')

    # ---------- Figura 5: triangular em malha aberta ----------
    import csv as _csv
    r = list(_csv.DictReader(open(Hm.MA)))
    tm = np.array([float(x['pc_time']) for x in r]); tm = (tm - tm[0]) / 60
    tp = np.array([float(x['tp']) for x in r]); wv = np.array([float(x['w']) for x in r])
    tp30 = np.convolve(tp, np.ones(30) / 30, 'same')
    fig, ax = plt.subplots(2, 1, figsize=(3.4, 2.3), sharex=True, gridspec_kw={'height_ratios': [1.6, 1]})
    ax[0].plot(tm, tp, color='#e6a0a0', lw=0.4)
    ax[0].plot(tm[15:-15], tp30[15:-15], color='#8b0000', lw=0.9)
    ax[0].set_ylabel('$T_p$ [°C]'); ax[0].set_ylim(42, 55)
    ax[1].plot(tm, wv, color='#2a9d8f', lw=0.6); ax[1].set_ylabel('$w$'); ax[1].set_xlabel('t [min]')
    ax[1].set_ylim(0, 1100); ax[1].set_xlim(0, tm[-1])
    for x0, x1, lab in ((13, 32, '800..1020'), (32, 51, '777..1023'), (51, 68, '677..1023'), (71, tm[-1], '577..1023')):
        ax[1].text((x0 + x1) / 2, 150, lab, fontsize=5.5, ha='center', color='0.25')
    ax[0].text(1, 53.6, '$u$ = 9800, $T_a$ ≈ 30 °C', fontsize=6, color='0.25')
    fig.tight_layout(h_pad=0.3)
    fig.savefig(SAIDA / 'proj2cdig_triangular_ma.pdf')


ENSAIOS_1H = {'fechada': 'proj2cdig_ensaio_obs1_2026-12-06_23-01-27.csv',
              'aberta': 'proj2cdig_ensaio_obs1_janela_aberta_2026-12-07_00-05-53.csv',
              'b0': 'proj2cdig_ensaio_obs0_2026-12-07_23-01-06.csv'}


def le_ensaio(nome):
    """Trecho em OBS do ensaio f: t desde a entrada no modo, Tp, ref, u, w."""
    import csv
    r = list(csv.DictReader(open(Path(__file__).resolve().parent / 'dados' / nome)))
    i0 = [i for i, x in enumerate(r) if x['modo'] == 'OBS' and int(x['k']) == 0][-1]
    g = lambda c: np.array([float(x[c]) for x in r[i0:] if x['modo'] == 'OBS'])
    t = g('t_s'); return t - t[0], g('tp'), g('ref'), g('u'), g('w')


def figura_ensaio_1h():
    """Ensaios de 1 h na bancada: Tp e r com e sem o observador; erro com a janela fechada e aberta."""
    fig, ax = plt.subplots(1, 3, figsize=(7.0, 2.1))
    for k, (nome, tit) in enumerate((('b0', 'sem observador (b 0)'), ('fechada', 'com observador (b 1)'))):
        t, y, r, u, w = le_ensaio(ENSAIOS_1H[nome])
        ax[k].plot(t, r, color=COR['ref'], lw=0.6, ls='--', label='$r$')
        ax[k].plot(t, y, color=COR['b0'] if nome == 'b0' else COR['b1'], lw=0.6, label='$T_p$')
        ax[k].set_xlim(0, 3600); ax[k].set_ylim(28, 60); ax[k].set_xlabel('t [s]')
        a2 = ax[k].twinx(); a2.plot(t, w, color='0.55', lw=0.6, label='$w$'); a2.set_ylim(0, 3000)
        a2.set_yticks([0, 1000] if k else []); a2.grid(False)
        if k:
            a2.set_ylabel('w', color='0.4')
        else:
            ax[k].set_ylabel('[°C]')
            h1, l1 = ax[k].get_legend_handles_labels(); h2, l2 = a2.get_legend_handles_labels()
            ax[k].legend(h1 + h2, l1 + l2, loc='lower right', fontsize=6, ncol=3, frameon=False)
        ax[k].set_title(tit, fontsize=7)
    for nome, cor in (('aberta', COR['b0']), ('fechada', COR['b1'])):
        t, y, r, u, w = le_ensaio(ENSAIOS_1H[nome])
        e = np.convolve(y, np.ones(3) / 3, 'same') - r
        for tc in t[1:][np.abs(np.diff(r)) > 0.05]:            # esconde os 150 s após cada troca de r
            e[(t >= tc - 3) & (t < tc + 150)] = np.nan
        ax[2].plot(t, e, color=cor, lw=0.6, label=f'janela {nome}')
    ax[2].axhspan(-0.3, 0.3, color=COR['b1'], alpha=0.12, lw=0)
    for x in (1000, 1800, 3000):
        ax[2].axvline(x, color='0.5', lw=0.5, ls=':')
    ax[2].set_xlim(1000, 3600); ax[2].set_ylim(-1.0, 1.3)
    ax[2].set_xlabel('t [s]'); ax[2].set_ylabel('$T_p - r$ [°C]')
    ax[2].legend(loc='upper right', fontsize=5.5, ncol=1, frameon=True, framealpha=0.9)
    ax[2].set_title('erro com b 1, fora dos degraus', fontsize=7)
    fig.tight_layout(w_pad=0.6)
    fig.savefig(SAIDA / 'proj2cdig_ensaio_1h.pdf')


if __name__ == '__main__':
    main()
