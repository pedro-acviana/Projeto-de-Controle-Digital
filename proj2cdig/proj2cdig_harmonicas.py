"""proj2cdig_harmonicas.py — harmônicas da perturbação do cooler e resíduo previsto com o observador.

O observador de senoide zera a componente de Tp em ω0, mas o cooler não é linear: o calor que ele retira tem 2ª, 3ª,
4ª... harmônicas, e a malha fechada (Mp = 10 %, tr = 25 s) amplifica as de 2ω0 a 4ω0. Este script:
  1. ajusta, em cada trecho de um CSV do logger, Tp ≈ média + deriva + Σ harmônicas k·ω0 (k = 1..7);
  2. leva as harmônicas de um trecho com controle conhecido para outro, pela resposta em frequência da malha linear
     (processo de Euler + canal I + observador, proj2cdig_figs_relatorio.malha_fechada):
         Y_novo(kω0) = Y_medido(kω0) · H_novo(jkω0) / H_medido(jkω0)        (H = G em malha aberta)
  3. imprime o resíduo previsto, (máx − mín)/2 da soma das harmônicas, para o observador atual e variantes.

Uso (na pasta proj2cdig):
    python proj2cdig_harmonicas.py
    python proj2cdig_harmonicas.py --ma dados/<malha_aberta>.csv --teste dados/<teste_residuo>.csv
Os trechos (horários do log) dos dois CSVs de 03/12/2026 estão em TRECHOS; para outros arquivos, editar a lista.
"""
import argparse
import csv
import datetime
from pathlib import Path

import numpy as np

import proj2cdig_sim as S
import proj2cdig_figs_relatorio as F

AQUI = Path(__file__).resolve().parent
MA = AQUI / 'dados' / 'proj2cdig_triangular_ma_2026-12-03_01-54-19.csv'
TESTE = AQUI / 'dados' / 'proj2cdig_teste_residuo_2026-12-03_11-31-07.csv'
# (rótulo, arquivo, início, fim, minutos descartados no início, controle: 'ma' | 'b0' | 'b1')
TRECHOS = [
    ('577..1023, malha aberta', 'ma', '03:11:18', '99:99:99', 2, 'ma'),
    ('577..1023, b 1 (fator 14, regra do professor)', 'teste', '12:08:37', '12:33:22', 5, 'b1_antigo'),
    ('577..1023, b 0', 'teste', '12:33:22', '12:47:36', 3, 'b0'),
    ('750..950, b 0', 'teste', '12:47:36', '13:07:48', 4, 'b0'),
]
NH = 7


def le(arq):
    r = list(csv.DictReader(open(arq)))
    pc = np.array([float(x['pc_time']) for x in r])
    hh = np.array([datetime.datetime.fromtimestamp(p - 3 * 3600, datetime.timezone.utc).strftime('%H:%M:%S')
                   for p in pc])
    return pc - pc[0], np.array([float(x['tp']) for x in r]), hh


def harmonicas(t, y, hh, a, b, descarte):
    i0, i1 = np.searchsorted(hh, a), np.searchsorted(hh, b)
    T, Y = t[i0:i1], y[i0:i1]
    P = 2 * np.pi / S.w0
    n = int((T[-1] - T[0] - descarte * 60) // P)
    s = T >= T[-1] - n * P
    T, Y = T[s], Y[s]
    X = np.column_stack([np.ones_like(T), T - T.mean()] + [f(k * S.w0 * T) for k in range(1, NH + 1)
                                                         for f in (np.sin, np.cos)])
    c, *_ = np.linalg.lstsq(X, Y, rcond=None)
    return np.array([c[2 + 2 * k] - 1j * c[3 + 2 * k] for k in range(NH)]), n, np.std(Y - X @ c)


def amp(C):
    tt = np.linspace(0, 2 * np.pi / S.w0, 4000)
    y = sum((C[k] * np.exp(1j * (k + 1) * S.w0 * tt)).imag for k in range(len(C)))
    return (y.max() - y.min()) / 2


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ma', default=str(MA))
    ap.add_argument('--teste', default=str(TESTE))
    a = ap.parse_args()
    dados = {'ma': le(a.ma), 'teste': le(a.teste)}

    P, z, wn = S.projeto_spec()
    sp = -z * wn + 1j * wn * np.sqrt(1 - z * z)
    wk = np.arange(1, NH + 1) * S.w0
    Ts = P['Ts']
    G = F.resp_freq(P['A'], P['B'], P['C'], wk, Ts)
    H = {'ma': G}
    obs = {'b1_antigo': S.observador(P, 14, False, sp, r_osc=None),
           'b1_novo': S.observador(P, 14, False, sp, r_osc=S.R_OSC),
           'b1_fator6': S.observador(P, 6, False, sp, r_osc=None)}
    H['b0'] = F.resp_freq(*F.malha_fechada(P, obs['b1_antigo'], 0), wk, Ts)
    for k, O in obs.items():
        H[k] = F.resp_freq(*F.malha_fechada(P, O, 1), wk, Ts)
    nomes = {'ma': 'malha aberta', 'b0': 'b 0', 'b1_antigo': 'b 1 antigo (fator 14, |z| 0,19)',
             'b1_fator6': 'b 1 fator 6 (professor)', 'b1_novo': f'b 1 NOVO (fator 14, oscilador |z| {S.R_OSC})'}

    print('Ganho de |Y/D| em relação à malha aberta, por harmônica (malha linear do projeto):')
    print('  ' + ' '.join(f'{k}ω0'.rjust(6) for k in range(1, 6)))
    for k in ('b0', 'b1_antigo', 'b1_fator6', 'b1_novo'):
        print('  ' + ' '.join(f'{abs(H[k][i] / G[i]):6.2f}' for i in range(5)) + '   ' + nomes[k])

    for rot, arq, i, f, desc, ctrl in TRECHOS:
        t, y, hh = dados[arq]
        C, n, sig = harmonicas(t, y, hh, i, f, desc)
        print(f'\n{rot}: {n} períodos; harmônicas de Tp (°C) {np.round(abs(C[:5]), 3)}; medido ±{amp(C):.2f} °C '
              f'(ruído não periódico σ {sig:.2f})')
        for k in ('ma', 'b0', 'b1_antigo', 'b1_fator6', 'b1_novo'):
            if k == ctrl or (ctrl.startswith('b1') and not k.startswith('b1')):
                continue                   # com b 1 a fundamental foi zerada: não dá para voltar a ela
            Cp = C * H[k] / H[ctrl]
            print(f'   previsto com {nomes[k]:38s} ±{amp(Cp):.2f} °C   {np.round(abs(Cp[:5]), 3)}')


if __name__ == '__main__':
    main()
