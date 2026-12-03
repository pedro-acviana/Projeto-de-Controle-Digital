"""proj2cdig_figs_relatorio.py — figuras de projeto do relatório do Prj2 (rPrj2CDig).

Usa as mesmas contas do proj2cdig_sim.py (que replica as seções 2 a 4 do proj2cdig_m.m) e grava em
../relatorios/proj2cdig_relatorio/figs/:
  proj2cdig_yr_polos.pdf        resposta Y/R ao degrau (tr, Mp, ts) e mapa de polos (controlador e observador)
  proj2cdig_freq_pert.pdf       |Y/D| em frequência: malha aberta, malha fechada sem e com observador; ω0, 3ω0, 5ω0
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
    fig, ax = plt.subplots(figsize=(3.4, 1.95))
    ax.loglog(w, np.abs(Gma), color=COR['ma'], ls='--', label='malha aberta')
    ax.loglog(w, np.abs(H0), color=COR['b0'], label='malha fechada, sem observador (b 0)')
    ax.loglog(w, np.abs(H1), color=COR['b1'], label='malha fechada, com observador (b 1)')
    for k, lab, ha in ((1, r'$\omega_0$', 'center'), (3, r'$3\omega_0$', 'right'), (5, r'$5\omega_0$', 'left')):
        ax.axvline(k * S.w0, color='0.5', lw=0.5, ls=':')
        ax.text(k * S.w0, 3.4, lab, fontsize=6.5, color='0.3', ha=ha, va='bottom')
    ax.set_xlim(w[0], w[-1]); ax.set_ylim(1e-4, 3)
    ax.set_xlabel(r'$\omega$ [rad/s]'); ax.set_ylabel(r'$|Y/D|\,/\,K_p$')
    ax.legend(loc='lower left', fontsize=6, framealpha=0.9)
    fig.tight_layout()
    fig.savefig(SAIDA / 'proj2cdig_freq_pert.pdf')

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


if __name__ == '__main__':
    main()
