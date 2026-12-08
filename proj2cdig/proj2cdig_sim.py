"""proj2cdig_sim.py — conferência independente (Python) do projeto do Prj2 (roteiro novo, dez/2026).

Mesmas contas das seções 2 a 5 do proj2cdig_m.m, para quem não estiver com o MATLAB à mão:
  * modelo discreto do professor: Ts = Td/2, forma modal por Euler, atraso de 2 amostras na saída;
  * controlador: canal I (xi += r − y) + realimentação de estados; polos e^(−Ts/Tp2) (cancelado por Nb),
    1 − Ts/Tz (sobre o zero), par complexo (ζ, ωn ajustados para Mp e Tr no Y/R discreto) e 0;
  * observadores: só senoide (b 1) e degrau + senoide (b 2), gerador na forma do professor;
  * ensaio da Fig. 4 com planta CONTÍNUA, atraso, saturação, anti-windup, ruído e perturbação triangular;
    métricas do roteiro: tr, Mp, ts no degrau de 2800 s e ISE de 2100 a 3000 s.

Uso:
    python proj2cdig_sim.py                 # projeto + ensaio simulado com b 0, b 1 e b 2
    python proj2cdig_sim.py --fator 6       # polos do observador 6× os polos-base (padrão 14)
    python proj2cdig_sim.py --csv pasta/    # grava CSVs no formato do logger (testa o proj2cdig_analise.py)
Dependências: numpy, scipy.
"""
import numpy as np
from scipy.linalg import expm
from scipy.optimize import fsolve

# Modelo 70/30 do PRBS de 05/12 (bancada remontada; proj1cdig/outputs/Z/modelo_70_30.mat, fit 95,2 %).
# Bancada antiga (PRBS de 12/11): 0.00220058, 321.046, 441.956, 32.769, 5.486
Kp, Tz, Tp1, Tp2, Td = 0.0031399793, 168.85, 218.53, 27.80, 2.674
PO, w0 = 50.0, 0.065
UMAX, UMIN = 21000.0, 0.0
Am = (Tz - Tp1) / (Tp2 - Tp1); Bm = 1 - Am

def acker(A, B, poles):
    n = A.shape[0]
    Co = np.hstack([np.linalg.matrix_power(A, i) @ B for i in range(n)])
    c = np.real(np.poly(poles))
    phi = sum(c[i] * np.linalg.matrix_power(A, n - i) for i in range(n + 1))
    e = np.zeros((1, n)); e[0, -1] = 1
    return np.real(e @ np.linalg.solve(Co, phi))

def zoh(A, B, T):
    n, m = A.shape[0], B.shape[1]
    M = np.zeros((n + m, n + m)); M[:n, :n] = A; M[:n, n:] = B
    E = expm(M * T); return E[:n, :n], E[:n, n:]

def modelo(Ts):
    A = np.array([[1 - Ts/Tp1, 0, 0, 0], [0, 1 - Ts/Tp2, 0, 0], [Am*Ts/Tp1, Bm*Ts/Tp2, 0, 0], [0, 0, 1, 0]])
    B = np.array([[Kp], [Kp], [0], [0]]); C = np.array([[0, 0, 0, 1.0]])
    return A, B, C

def par(zeta, wn, Ts):
    s = -zeta*wn + 1j*wn*np.sqrt(1 - zeta**2); return np.exp(s*Ts), np.exp(np.conj(s)*Ts)

def controlador(Ts, zeta, wn, z_nb=None):
    A, B, C = modelo(Ts)
    Aa = np.zeros((5, 5)); Aa[:4, :4] = A; Aa[4, :4] = -C; Aa[4, 4] = 1
    Ba = np.vstack([B, [[0]]])
    zz = 1 - Ts/Tz                                  # zero do modelo de Euler
    z_nb = np.exp(-Ts/Tp2) if z_nb is None else z_nb
    p1, p2 = par(zeta, wn, Ts)
    pz = [z_nb, zz, p1, p2, 0.0]
    Ka = acker(Aa, Ba, pz)[0]
    K = Ka[:4]; Ki = -Ka[4]; Nb = Ki/(1 - z_nb)
    Acl = Aa - Ba @ Ka[None, :]
    Br = Ba[:, 0]*Nb + np.array([0, 0, 0, 0, 1.0])
    Cc = np.hstack([C[0], 0])
    return dict(Ts=Ts, A=A, B=B, C=C, K=K, Ki=Ki, Nb=Nb, pz=pz, Acl=Acl, Br=Br, Cc=Cc, zz=zz)

def degrau_linear(P, n=200):
    x = np.zeros(5); y = []
    for k in range(n):
        y.append(P['Cc'] @ x); x = P['Acl'] @ x + P['Br']*1.0
    return np.arange(n)*P['Ts'], np.array(y)

def metr(t, y, yf=1.0, y0=0.0):
    yn = (y - y0)/(yf - y0)
    i10 = np.argmax(yn >= .1); i90 = np.argmax(yn >= .9)
    # interpolação linear
    def cruz(i, lv): return t[i-1] + (lv - yn[i-1])/(yn[i]-yn[i-1])*(t[i]-t[i-1]) if i > 0 else t[i]
    tr = cruz(i90, .9) - cruz(i10, .1)
    mp = max(0, yn.max() - 1)*100
    fora = np.where(np.abs(yn - 1) > 0.02)[0]
    ts = t[fora[-1]+1] - t[0] if len(fora) and fora[-1]+1 < len(t) else np.nan
    return tr, mp, ts

def observador(P, fator, degrau=False, s_pair=None, r_osc='padrao'):
    """Polos: fator × [−1/Tp2, −1/Tz, −1/Tp1, −|Re par|] (+ −1,5/Tp1 no de degrau) e o par do oscilador em
    r_osc·e^(±j·w0·Ts) (R_OSC = 0,9). r_osc=None: regra do professor (o par também é fator × par do controlador)."""
    if r_osc == 'padrao':
        r_osc = R_OSC
    Ts = P['Ts']; A, B, C = P['A'], P['B'], P['C']
    c = 2*np.cos(w0*Ts)
    Phs = np.array([[c, -1], [1, 0]])              # forma do professor: s1(k+1) = 2cos s1 − s2, s2(k+1) = s1
    if degrau:
        Phg = np.zeros((3, 3)); Phg[0, 0] = 1; Phg[1:, 1:] = Phs; Cg = np.array([[1, 1, 0]])
    else:
        Phg = Phs; Cg = np.array([[1, 0]])
    ng = Phg.shape[0]
    Ao = np.zeros((4+ng, 4+ng)); Ao[:4, :4] = A; Ao[:4, 4:] = B @ Cg; Ao[4:, 4:] = Phg
    Bo = np.vstack([B, np.zeros((ng, 1))]); Co = np.hstack([C, np.zeros((1, ng))])
    sp = s_pair
    if r_osc is None:
        base = [-1/Tp2, -1/Tz, -1/Tp1, sp, np.conj(sp), -abs(sp.real)] + ([-1/Tp1*1.5] if degrau else [])
        po = np.exp(fator*np.array(base)*Ts)
    else:
        base = [-1/Tp2, -1/Tz, -1/Tp1, -abs(sp.real)] + ([-1/Tp1*1.5] if degrau else [])
        po = np.r_[np.exp(fator*np.array(base)*Ts), r_osc*np.exp(1j*w0*Ts*np.array([1, -1]))]
    L = acker(Ao.T, Co.T, po).T[:, 0]
    Dp = np.hstack([np.zeros(4), Cg[0]])           # d̂(k) = Dp·ξ̂(k)
    return dict(Ao=Ao, Bo=Bo[:, 0], Co=Co[0], L=L, Dp=Dp, po=po)

def tri(t):  # triangular de amplitude 1, período 2π/w0, começa em 0 subindo
    T = 2*np.pi/w0; ph = (t % T)/T
    return np.where(ph < .25, 4*ph, np.where(ph < .75, 2 - 4*ph, 4*ph - 4))

def simula(P, OS, OD, obs=1, t_fim=3600, ruido=0.05, ref=None, pert=None, u0=None, planta=None,
           nf=10, seed=1, cooler_tau=0.0, aw=True):
    rng = np.random.default_rng(seed)
    kp, tz, tp1, tp2, td = planta if planta else (Kp, Tz, Tp1, Tp2, Td)
    a = (tz - tp1)/(tp2 - tp1); b = 1 - a
    Ap = np.diag([-1/tp1, -1/tp2]); Bp = np.array([[kp], [kp]]); Cp = np.array([a/tp1, b/tp2])
    Ts = P['Ts']; dt = Ts/nf; Phd, Gmd = zoh(Ap, Bp, dt)
    nd = int(round(td/dt)); ubuf = [0.0]*nd
    Ta = 27.0; y0 = PO - Ta
    ref = ref or (lambda t: PO); pert = pert or (lambda t: 0.0)
    x = np.zeros(2); xs = np.zeros(OS['Ao'].shape[0]); xd = np.zeros(OD['Ao'].shape[0])
    xi = 0.0; ud = 0.0; dfilt = 0.0; log = []
    for i in range(int(t_fim/dt)):
        t = i*dt
        if i % nf == 0:
            y = Cp @ x + rng.normal(0, ruido); r = ref(t) - Ta - y0; e = r - y
            O, xh = (OD, xd) if obs == 2 else (OS, xs)
            dh = O['Dp'] @ xh; dc = dh if obs else 0.0
            v = P['Nb']*r + P['Ki']*xi - P['K'] @ xh[:4]
            uu = v - dc
            ua = 10200.0 + uu                          # u0 do equilíbrio (desvio zero na partida)
            hi, lo = ua > UMAX, ua < UMIN
            if not (aw and ((hi and e > 0) or (lo and e < 0))): xi += e
            ua = min(max(ua, UMIN), UMAX); ud = ua - 10200.0
            xs = OS['Ao'] @ xs + OS['Bo']*ud + OS['L']*(y - OS['Co'] @ xs)
            xd = OD['Ao'] @ xd + OD['Bo']*ud + OD['L']*(y - OD['Co'] @ xd)
            log.append((t, y + Ta + y0, ref(t), ua, dh, pert(t)))
        ubuf.append(ud); udl = ubuf.pop(0)
        dd = pert(t)
        if cooler_tau > 0: dfilt += dt/cooler_tau*(dd - dfilt); dd = dfilt
        x = Phd @ x + Gmd[:, 0]*(udl + dd)
    return np.array(log)


MP, TR, TS_MAX = 10.0, 25.0, 100.0
AMP_DC, AMP_W = 5.75, 1.05  # como o proj2cdig_m.m (faixa 750..950 do cooler, modelo 70/30)
R_OSC = None                  # OBS_R_OSC = []: regra do professor (06/12); a bancada antiga usava 0.9
NOME_OBS = ('desligado', 'só senoide', 'degrau + senoide')


def projeto_spec(Ts=None, mp=MP, tr=TR):
    """Ajusta ζ e ωn para Mp e Tr no Y/R discreto (como o fminsearch da seção 3 do .m)."""
    Ts = Td/2 if Ts is None else Ts
    z0 = -np.log(mp/100)/np.sqrt(np.pi**2 + np.log(mp/100)**2); w0_ = (1 - .4167*z0 + 2.917*z0**2)/tr
    def f(v):
        r = metr(*degrau_linear(controlador(Ts, *v), 400)); return [r[0] - tr, r[1] - mp]
    z, wn = fsolve(f, [z0, w0_])
    return controlador(Ts, z, wn), z, wn


def ref_fig4(t): return PO + (5.0 if int(t//400) % 2 == 1 else -5.0)


def pert_fig4(t):
    if t < 1000: return 0.0
    if 1800 <= t < 3000: return -(AMP_DC + AMP_W*float(tri(t - 1800)))/Kp
    return -AMP_DC/Kp


def metricas_ensaio(L, Ts):
    t, y, r, u, dh, w = L.T
    yf = np.convolve(y, np.ones(3)/3, 'same'); yf[0] = y[:2].mean(); yf[-1] = y[-2:].mean()
    j = (t >= 2800) & (t < 3000); tr, mp, ts = metr(t[j], yf[j], PO + 5, PO - 5)
    ji = (t >= 2100) & (t < 3000); ise = np.sum((r[ji] - y[ji])**2)*Ts
    tri_ = max(np.ptp((yf - r)[(t >= a) & (t < a + 300)])/2 for a in (2100, 2500))
    jw = (t >= 1000) & (t < 1195); q = (y - r)[jw]
    return dict(tr=tr, Mp=mp, ts=ts, ISE=ise, tri=tri_, queda=q.min(), repique=q.max(),
                sat=np.sum((u >= UMAX) | (u <= UMIN))*Ts)


if __name__ == '__main__':
    import argparse
    from pathlib import Path
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--fator', type=float, default=14.0, help='polos do observador = fator × polos-base')
    ap.add_argument('--cooler-tau', type=float, default=0.0, help='atraso de 1ª ordem do cooler [s] (0 = ideal)')
    ap.add_argument('--csv', help='pasta onde gravar os CSVs simulados')
    a = ap.parse_args()
    P, z, wn = projeto_spec()
    sp = -z*wn + 1j*wn*np.sqrt(1 - z*z)
    OS = observador(P, a.fator, False, sp); OD = observador(P, a.fator, True, sp)
    np.set_printoptions(precision=5, suppress=True)
    print(f'Ts = {P["Ts"]:.4f} s; zeta = {z:.4f}, wn = {wn:.5f} rad/s')
    print('polos', np.round(P['pz'], 5))
    print('K', P['K'], ' Ki %.4f  Nb %.3f' % (P['Ki'], P['Nb']))
    tr, mp, ts = metr(*degrau_linear(P, 400))
    print(f'Y/R discreto: tr {tr:.2f} s, Mp {mp:.2f} %, ts {ts:.1f} s')
    print('L (senoide)', OS['L']); print('L (degrau + senoide)', OD['L'])
    for o in (0, 1, 2):
        L = simula(P, OS, OD, obs=o, ref=ref_fig4, pert=pert_fig4, cooler_tau=a.cooler_tau)
        m = metricas_ensaio(L, P['Ts'])
        print(f"b {o} ({NOME_OBS[o]:16s}): tr {m['tr']:5.1f} s  Mp {m['Mp']:5.1f} %  ts {m['ts']:6.1f} s  "
              f"ISE {m['ISE']:6.0f}  triangular ±{m['tri']:.2f} °C  W {m['queda']:+.2f}/{m['repique']:+.2f} °C  "
              f"saturado {m['sat']:.0f} s")
        if a.csv:
            Path(a.csv).mkdir(parents=True, exist_ok=True)
            arq = Path(a.csv)/f'proj2cdig_sim_obs{o}.csv'
            with open(arq, 'w') as f:
                f.write('t_s,k,modo,u,w,tp,ta,ref,aw,dhat,obs,pc_time\n')
                for k, (t, y, r, u, dh, _) in enumerate(L):
                    wc = 0 if t < 1000 else (910 + 110*float(tri(t - 1800)) if 1800 <= t < 3000 else 900)
                    f.write(f'{t:.3f},{k},OBS,{round(u)},{round(wc)},{y:.3f},27.000,{r:.2f},1,{dh:.1f},{o},0\n')
            print('  gravado', arq)
