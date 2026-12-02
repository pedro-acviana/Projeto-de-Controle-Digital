"""proj2cdig_sim.py — conferência independente (Python) do projeto discreto do Prj2.

Mesmas contas da seção 9 do proj2cdig_m.m, para quem não estiver com o MATLAB à mão:
  * planta: modelo modal do Prj1 (PRBS de 12/11/2026), atraso Td, Ts = Td (atraso = 1 amostra);
  * controle: realimentação de estados + canal PI (Nb na referência, Ki no erro), anti-windup por
    integração condicional, saturação 0..U_MAX;
  * observador preditor com gerador de senoide em w0 (b 1) ou de degrau + senoide (b 2, seção 4.8 do
    plano); compensação u = v − d̂(k+1).
A simulação usa a planta CONTÍNUA (passo fino) com atraso de transporte, ruído de medida e,
opcionalmente, um atraso de 1ª ordem no cooler (a perturbação real não é um degrau na entrada).

Uso:
    python proj2cdig_sim.py                  # projeto + ensaio da Fig. 4 simulado, b 0 / b 1 / b 2
    python proj2cdig_sim.py --fator 12       # polos do observador 12× os do processo (padrão 16)
    python proj2cdig_sim.py --csv pasta/     # grava CSVs no formato do logger (testa o proj2cdig_analise.py)
Dependências: numpy, scipy.
"""
import numpy as np
from scipy.linalg import expm

# ---------------- modelo identificado ----------------
Kp, Tz, Tp1, Tp2, Td = 0.00220058, 321.046, 441.956, 32.769, 5.486
PO, Tr, w0 = 50.0, 30.0, 0.065
UMAX, UMIN = 21000.0, 0.0


def acker(A, B, poles):
    """Ackermann (SISO), aceita polos repetidos."""
    n = A.shape[0]
    Co = np.hstack([np.linalg.matrix_power(A, i) @ B for i in range(n)])
    c = np.real(np.poly(poles))
    phi = sum(c[i] * np.linalg.matrix_power(A, n - i) for i in range(n + 1))
    e = np.zeros((1, n)); e[0, -1] = 1
    return e @ np.linalg.solve(Co, phi)


def zoh(A, B, T):
    n, m = A.shape[0], B.shape[1]
    M = np.zeros((n + m, n + m)); M[:n, :n] = A; M[:n, n:] = B
    E = expm(M * T)
    return E[:n, :n], E[:n, n:]


def projeto(Ts=None, fator_obs=16.0, tr=Tr, modelo=None):
    kp, tz, tp1, tp2, td = modelo if modelo else (Kp, Tz, Tp1, Tp2, Td)
    Ts = round(td, 3) if Ts is None else Ts
    a = (tz - tp1) / (tp2 - tp1); b = 1 - a
    Ap = np.diag([-1 / tp1, -1 / tp2]); Bp = np.array([[kp], [kp]]); Cp = np.array([[a / tp1, b / tp2]])
    Phi, Gam = zoh(Ap, Bp, Ts)
    # zero da planta discreta (sem o atraso): Cp (zI - Phi)^-1 Gam = 0
    # n(z) = Cp adj(zI-Phi) Gam -> para 2x2: grau 1
    # n(z) = c1*g1*(z - phi22) + c2*g2*(z - phi11)
    c1, c2 = Cp[0]; g1, g2 = Gam[:, 0]; f11, f22 = Phi[0, 0], Phi[1, 1]
    zz = (c1 * g1 * f22 + c2 * g2 * f11) / (c1 * g1 + c2 * g2)
    # estado aumentado do controlador: [x1 x2 | zu = u(k-1) | xi]
    A_c = np.zeros((4, 4)); A_c[:2, :2] = Phi; A_c[:2, 2:3] = Gam
    A_c[3, :2] = -Ts * Cp[0]; A_c[3, 3] = 1
    B_c = np.array([[0], [0], [1], [0]])
    p1 = -2.2 / (3 * tr); p3 = 3 * p1
    z1, z3 = np.exp(p1 * Ts), np.exp(p3 * Ts)
    polos_c = [z1, zz, z3, 0.0]
    Ka = acker(A_c, B_c, polos_c)[0]
    K = Ka[:2]; Kz = Ka[2]; Ki = -Ka[3]
    Nb = Ki * Ts / (1 - z1)           # zero do canal PI em z1: (Nb(z-1) + Ki Ts) = 0 -> z = 1 - Ki Ts/Nb
    # observador preditor: estado [x1 x2 s1 s2], entrada conhecida u(k-1)
    th = w0 * Ts
    Phis = np.array([[np.cos(th), np.sin(th) / w0], [-w0 * np.sin(th), np.cos(th)]])  # expm(As*Ts)
    Ao = np.zeros((4, 4)); Ao[:2, :2] = Phi; Ao[:2, 2:3] = Gam; Ao[2:, 2:] = Phis
    Bo = np.vstack([Gam, [[0], [0]]]); Co = np.hstack([Cp, [[0, 0]]])
    polos_o = np.exp(fator_obs * np.array([-1 / tp1, -1 / tp2, -1 / tp1, -1 / tp1]) * Ts)
    L = acker(Ao.T, Co.T, polos_o).T[:, 0]
    Dp = np.hstack([[0, 0], Phis[0]])                 # d̂(k+1) = Dp·x̂ (só senoide)
    # observador degrau + senoide: estado [x1 x2 s0 s1 s2], d = s0 + s1, s0(k+1) = s0(k)
    Phid = np.eye(3); Phid[1:, 1:] = Phis; Cd = np.array([[1.0, 1.0, 0.0]])
    AoD = np.zeros((5, 5)); AoD[:2, :2] = Phi; AoD[:2, 2:] = Gam @ Cd; AoD[2:, 2:] = Phid
    BoD = np.vstack([Gam, np.zeros((3, 1))]); CoD = np.hstack([Cp, np.zeros((1, 3))])
    polos_oD = np.exp(fator_obs * np.array([-1 / tp1, -1 / tp2, -1 / tp1, -1 / tp1, -1 / tp1]) * Ts)
    LD = acker(AoD.T, CoD.T, polos_oD).T[:, 0]
    DpD = np.hstack([[0, 0], (Cd @ Phid)[0]])         # d̂(k+1) = ŝ0 + Φs(1,:)·[ŝ1 ŝ2]
    return dict(Ts=Ts, Ap=Ap, Bp=Bp, Cp=Cp, Phi=Phi, Gam=Gam, zz=zz, K=K, Kz=Kz, Ki=Ki, Nb=Nb,
                z1=z1, z3=z3, polos_c=polos_c, Phis=Phis, Ao=Ao, Bo=Bo, Co=Co, L=L, polos_o=polos_o, Dp=Dp,
                AoD=AoD, BoD=BoD, CoD=CoD, LD=LD, polos_oD=polos_oD, DpD=DpD,
                Acl=A_c - B_c @ Ka[None, :])


def simula(P, t_fim=3600, obs=2, aw=True, ruido=0.05, ref=None, pert=None, u0=10200.0,
           y0=None, planta=None, dt=None, seed=1, cooler_tau=0.0):
    """Planta contínua (passo dt) com atraso Td; controle a cada Ts. Variáveis de desvio:
    yd = (Tp - Ta) - y0, ud = u - u0. pert(t) = perturbação na entrada em contagens (negativa = resfria).
    obs = 0 (compensação desligada), 1 (observador só da senoide), 2 (degrau + senoide), como o comando b.
    Os dois observadores rodam sempre (como no firmware); com obs = 0 usa-se o só de senoide (x̂ e d̂
    registrado), como no Prj2CDig.slx com a chave desligada (Fig. 3 do roteiro)."""
    rng = np.random.default_rng(seed)
    dt = P['Ts'] / 10 if dt is None else dt         # passo fino: Td = 10 passos (como na seção 9)
    kp, tz, tp1, tp2, td = planta if planta else (Kp, Tz, Tp1, Tp2, Td)
    a = (tz - tp1) / (tp2 - tp1); b = 1 - a
    Ap = np.diag([-1 / tp1, -1 / tp2]); Bp = np.array([kp, kp]); Cp = np.array([a / tp1, b / tp2])
    Phd, Gmd = zoh(Ap, Bp[:, None], dt)
    Ta = 27.0
    y0 = (PO - Ta) if y0 is None else y0        # operação inicial em equilíbrio no P.O.
    ref = ref or (lambda t: PO)
    pert = pert or (lambda t: 0.0)
    nd = int(round(td / dt))                      # atraso de transporte em passos finos
    ubuf = [0.0] * nd                             # desvio de u em trânsito: sai nd passos (= Td) depois
    x = np.zeros(2); dfilt = 0.0
    Ts = P['Ts']; nk = int(round(Ts / dt))
    # controlador / observador (desvio)
    xs = np.zeros(4); xd = np.zeros(5); xi = 0.0; zu = 0.0; zv = 0.0; ud = 0.0
    obs = int(obs)
    log = []
    steps = int(t_fim / dt)
    for i in range(steps):
        t = i * dt
        if i % nk == 0:
            y = Cp @ x + rng.normal(0, ruido)    # medida (desvio)
            r = ref(t) - Ta - y0
            e = r - y
            # predição da perturbação no próximo passo, d̂(k+1), pelos dois observadores
            ds, dd_ = P['Dp'] @ xs, P['DpD'] @ xd
            dpred = dd_ if obs == 2 else ds
            xh = xd if obs == 2 else xs                 # estados do processo usados em K·x̂
            dc = dpred if obs else 0.0
            v = P['Nb'] * r + P['Ki'] * xi - P['K'] @ xh[:2] - P['Kz'] * zv   # zv = parte nominal de u(k-1)
            uu = v - dc
            ua = u0 + uu
            hi, lo = ua > UMAX, ua < UMIN
            if not (aw and ((hi and e > 0) or (lo and e < 0))):
                xi += Ts * e
            ua = min(max(ua, UMIN), UMAX); ud = ua - u0
            # observador preditor (entrada conhecida: u(k-1) = zu)
            xs = P['Ao'] @ xs + P['Bo'][:, 0] * zu + P['L'] * (y - P['Co'] @ xs)
            xd = P['AoD'] @ xd + P['BoD'][:, 0] * zu + P['LD'] * (y - P['CoD'] @ xd)
            zu = ud; zv = ud + dc               # entrada nominal efetiva (após saturação)
            log.append((t, y + Ta + y0, ref(t), ua, dpred, pert(t)))
        # planta contínua com atraso de transporte e perturbação (opcionalmente filtrada: dinâmica do cooler)
        ubuf.append(ud); ud_del = ubuf.pop(0)
        dd = pert(t)
        if cooler_tau > 0:
            dfilt += dt / cooler_tau * (dd - dfilt); dd = dfilt
        x = Phd @ x + Gmd[:, 0] * (ud_del + dd)
    return np.array(log)


NOME_OBS = ('desligado', 'só senoide', 'degrau + senoide')   # comando b 0 / b 1 / b 2


def ref_fig4(t):
    """Onda quadrada do ensaio f: começa em PO − 5 e troca a cada 400 s."""
    return PO + (5.0 if int(t // 400) % 2 == 1 else -5.0)


def pert_fig4(dc=5.6, media=8.5, amp=4.0):
    """Perturbação do ensaio f em contagens equivalentes na entrada (°C de regime / Kp):
    cooler constante (−dc °C) a partir de 1000 s, senoide (−media ± amp °C) de 1800 a 3000 s.
    Valores da curva estática da Fase 0 (wc 900 e faixa 800..1020); o cooler real é mais lento."""
    def p(t):
        if t < 1000: return 0.0
        if 1800 <= t < 3000: return -(media + amp * np.sin(w0 * (t - 1800))) / Kp
        return -dc / Kp
    return p


def metricas(L, Ts):
    t, y, r, u, dh, w = L.T
    j = (t >= 400) & (t < 550); yn = (y[j] - (PO - 5)) / 10; tt = t[j]
    tr = tt[np.argmax(yn >= .9)] - tt[np.argmax(yn >= .1)]
    res = max(np.ptp((y - r)[(t >= a) & (t < a + 200)]) / 2 for a in (2200, 2600))
    j = (t >= 1000) & (t < 1195)
    return (tr, max(0, yn.max() - 1) * 100, res, np.sum((u >= UMAX) | (u <= UMIN)) * Ts,
            ((y - r)[j].min(), (y - r)[j].max()))


if __name__ == '__main__':
    import argparse
    from pathlib import Path
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--fator', type=float, default=16.0, help='polos do observador = fator × polos do processo')
    ap.add_argument('--cooler-tau', type=float, default=100.0, help='constante de tempo do cooler [s] (0 = degrau)')
    ap.add_argument('--csv', help='pasta onde gravar os CSVs simulados')
    a = ap.parse_args()
    P = projeto(fator_obs=a.fator)
    np.set_printoptions(precision=5, suppress=True)
    print('Ts', P['Ts'], ' zero da planta discreta', round(P['zz'], 5), ' e^(-Ts/Tz)', round(np.exp(-P['Ts'] / Tz), 5))
    print('K', P['K'], ' Kz %.5f  Ki %.4f  Nb %.2f' % (P['Kz'], P['Ki'], P['Nb']))
    print('polos MF', np.sort(np.linalg.eigvals(P['Acl']).real))
    print('L (senoide)', P['L'], ' |polos|', np.sort(np.abs(np.linalg.eigvals(P['Ao'] - np.outer(P['L'], P['Co'][0])))))
    print('L (degrau + senoide)', P['LD'], ' |polos|', np.sort(np.abs(np.linalg.eigvals(P['AoD'] - np.outer(P['LD'], P['CoD'][0])))))
    L = simula(P, obs=2, ruido=0.0, ref=lambda t: PO + 2 * (t >= 100), t_fim=600)
    t, y, r, u, dh, w = L.T; j = t >= 100; yn = (y[j] - PO) / 2; tt = t[j]
    print('degrau de 2 °C (degrau + senoide): Tr = %.1f s, Mp = %.2f %%, u máx = %.0f' %
          (tt[np.argmax(yn >= .9)] - tt[np.argmax(yn >= .1)], max(0, yn.max() - 1) * 100, u.max()))
    for on in (0, 1, 2):
        L = simula(P, obs=on, ref=ref_fig4, pert=pert_fig4(), cooler_tau=a.cooler_tau)
        tr, mp, res, sat, queda = metricas(L, P['Ts'])
        print(f'ensaio f simulado, observador {NOME_OBS[on]:17s}: Tr(10 °C) = {tr:.1f} s, Mp = {mp:.1f} %, '
              f'degrau de W: queda {queda[0]:+.2f} / repique {queda[1]:+.2f} °C, erro na senoide ±{res:.2f} °C, '
              f'u saturado {sat:.0f} s')
        if a.csv:
            Path(a.csv).mkdir(parents=True, exist_ok=True)
            arq = Path(a.csv) / f'proj2cdig_sim_obs{on}.csv'
            with open(arq, 'w') as f:
                f.write('t_s,k,modo,u,w,tp,ta,ref,aw,dhat,obs,pc_time\n')
                for k, (t, y, r, u, dh, _) in enumerate(L):
                    wc = 0 if t < 1000 else (910 + 110 * np.sin(w0 * (t - 1800)) if 1800 <= t < 3000 else 900)
                    f.write(f'{t:.3f},{k},OBS,{round(u)},{round(wc)},{y:.3f},27.000,{r:.2f},1,{dh:.1f},{on},0\n')
            print('  gravado', arq)
