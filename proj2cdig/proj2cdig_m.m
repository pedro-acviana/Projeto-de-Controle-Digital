% proj2cdig_m.m — Prj2CDig: PI por realimentação de estados + observador de perturbação senoidal
% ENE0167 Controle Digital · UnB · grupo 2
%
% Baseado no Prj2CDig_m.m do Prof. Adolfo (Referencias/Prj2CDig), adaptado para:
%   * usar o modelo P2DZ já identificado no Prj1 (proj1cdig/outputs/E/modelo_identificado.mat),
%     sem refazer a identificação;
%   * atuador em contagens de 16 bits (U_MAX = 21000), PO = 50 °C, w0 = 0,065 rad/s, Tr = 30 s;
%   * polos do controlador pela receita do roteiro (p1 cancelado por Nb, p2 sobre o zero, p3 = Tr);
%   * conferir Tr, Mp e a rejeição da senoide numa réplica LTI do Prj2CDig.slx antes do Simulink;
%   * rodar o Prj2CDig.slx (cópia nesta pasta) com o observador ligado e desligado.
%
% Rode seção por seção (Ctrl+Enter) a partir da pasta proj2cdig/.
% Seções 0–8: Fase 1, projeto contínuo (passo 1 do roteiro), réplica LTI e Prj2CDig.slx.
% Seções 9–10: Fase 2, projeto discreto (Ts = Td, atraso, saturação, anti-windup, ruído) e as linhas
%   OBS_* do firmware. As seções 9–10 não usam o Simulink (rodam depois das seções 0–5).
% Conferência em Python das seções 9–10: proj2cdig_sim.py.
%
% Variáveis que o Prj2CDig.slx lê do workspace (NÃO renomear):
%   Kp Tp1 Tp2 A B (escalares da forma modal)  Ta PO w0  K(1:2) Ki Nb L(1:4)
%   x1i x2i (processo)  x1ei x2ei (observador)  xs1i xs2i (gerador)  xii (integrador)
%   AMP_W AMP_DC (perturbação; ligadas aos blocos Step1/Step2 pela seção 8)

clear; close all; clc

%% 0. Parâmetros  <<< TROQUE AQUI >>>
NOME_OBS = {'desligado', 'ligado'};   % NOME_OBS{on + 1}: rótulo das figuras e prints
ARQ_MODELO = '../proj1cdig/outputs/E/modelo_identificado.mat';
ARQ_PRBS   = '../proj1cdig/outputs/E/proj1cdig_coleta_2026-11-12_02-49-21.csv';   % só para Ta

PO   = 50;          % ponto de operação [°C]
Tr   = 30;          % tempo de subida 10–90 % desejado [s], resposta de 1ª ordem (Mp = 0)
w0   = 0.065;       % frequência da perturbação senoidal [rad/s] (período 96,7 s)
umax = 21000;       % = U_MAX do firmware [contagens de 16 bits]
umin = 0;
U0_MEDIDO = 10200;  % u que deixa Tp estável em 50 °C na bancada

% Perturbação no Simulink: W entra no processo somada a Ta, em °C equivalentes na entrada
% (W constante = w °C desloca Tp em w °C em regime; equivale a w/Kp contagens de u).
% Fase 0 (29/11/2026, malha aberta a ~50 °C): wc 900 derruba Tp 5,6 °C em regime → AMP_DC = 5,6.
% AMP_W: se o cooler senoidal (ws, faixa 800..1020) causa ±a °C em Tp em malha aberta,
% use AMP_W = a / |Gn(j·w0)|, com Gn = G/Kp (a seção 6 imprime |Gn(j·w0)| ≈ 0,31).
% O .slx não modela a dinâmica do cooler: calibre AMP_W pela amplitude MEDIDA, não pela curva estática.
AMP_W  = 2;         % amplitude da senoide em W [°C] (1800 a 3000 s): estimativa (±0,6 °C em malha
                    % aberta) até medir a com "ws"  <<< substituir pela medida
AMP_DC = 5.6;       % degrau constante de W a partir de 1000 s [°C] (wc 900, Fase 0)

OBS_FATOR = 16;     % polos do observador = OBS_FATOR × polos do processo. O script do professor usa 12;
                    % 16 saiu do refino do passo 5 (tabela de compromisso no fim da seção 9; plano, 4.8)
OBS_FATORES = [12 16 20];   % fatores comparados na tabela de compromisso da seção 9
OBS_ON    = [1 0];  % simulações da seção 8: observador ligado e desligado
SALVAR_FIG = true; % true grava as figuras das seções 8 e 9 em outputs/fase1/ e outputs/fase2/

%% 1. Modelo identificado no Prj1 (PRBS de 12/11/2026)
%                    1 + Tz s
%   G(s) = Kp ------------------- e^(-Td s),   y = Tp − Ta,  u em contagens
%             (1 + Tp1 s)(1 + Tp2 s)
M = load(ARQ_MODELO, 'Kp', 'Tz', 'Tp1', 'Tp2', 'Td');   % o .mat também tem K/Ts do PI do Prj1: não carregar
Kp = M.Kp; Tz = M.Tz; Tp1 = M.Tp1; Tp2 = M.Tp2; Td = M.Td;
if Tp2 > Tp1, [Tp1, Tp2] = deal(Tp2, Tp1); end          % Tp1 = polo lento
G  = tf(Kp*[Tz 1], conv([Tp1 1], [Tp2 1]), 'InputDelay', Td);
fprintf('Modelo: Kp = %.7f °C/cont  Tz = %.2f s  Tp1 = %.2f s  Tp2 = %.2f s  Td = %.3f s\n', ...
        Kp, Tz, Tp1, Tp2, Td);

% Temperatura ambiente: média medida na coleta PRBS (entra no .slx como Ta constante)
Ta = 26.8;
if isfile(ARQ_PRBS)
    T  = readtable(ARQ_PRBS, 'TextType', 'string');
    Ta = mean(T.ta(T.modo == "PRBS"), 'omitnan');
end
fprintf('Ta = %.2f °C (média da coleta PRBS)\n', Ta);
fprintf('Modelo absoluto do .slx (Tp = Ta + Kp·u em regime): u no P.O. = %.0f cont. (medido: %d)\n', ...
        (PO - Ta)/Kp, U0_MEDIDO);

%% 2. Espaço de estados na forma modal (como o script do professor)
%   G(s)/Kp = A/(Tp1 s + 1) + B/(Tp2 s + 1)
%   x' = Ap x + Bp u,   y = Cp x,   Ap = diag(-1/Tp1, -1/Tp2),  Bp = [Kp; Kp],  Cp = [A/Tp1  B/Tp2]
% A e B (escalares) são lidos pelo .slx: as matrizes ficam com nomes Ap, Bp, Cp.
A = (Tz - Tp1)/(Tp2 - Tp1);
B = 1 - A;
Ap = [-1/Tp1 0; 0 -1/Tp2];  Bp = [Kp; Kp];  Cp = [A/Tp1  B/Tp2];
fprintf('\nForma modal: A = %.5f  B = %.5f\n', A, B);
erro_tf = norm(tf(ss(Ap, Bp, Cp, 0)) - tf(Kp*[Tz 1], conv([Tp1 1], [Tp2 1])), inf);
fprintf('  confere com G(s) sem atraso: ||diferença||∞ = %.1e\n', erro_tf);

%% 3. Controlador: realimentação de estados + canal PI (Nb na referência, Ki no erro)
%   Estado aumentado [x; xi], xi' = r − y.   u = Nb·r + Ki·xi − K·x
%   p1 = −2,2/(3 Tr): cancelado pelo zero do canal PI (Nb s + Ki), com Nb = −Ki/p1
%   p2 = −1/Tz      : sobre o zero do processo, cancela-se com ele
%   p3 = 3·p1 = −2,2/Tr: único polo que sobra → Y/R = 1/(τ s + 1), τ = Tr/2,2
Aa = [Ap      zeros(2,1);
      -Cp     0        ];
Ba = [Bp; 0];
p1 = -2.2/(3*Tr);
pc = [p1, -1/Tz, 3*p1];
Ka = acker(Aa, Ba, pc);
K  = Ka(1:2);
Ki = -Ka(3);
Nb = -Ki/p1;
fprintf('\nPolos do controlador: %s\n', mat2str(pc, 4));
fprintf('K  = [%.4f  %.3f]   (esperado ≈ [1.31 29.6])\n', K);
fprintf('Ki = %.3f            (esperado ≈ 36.7)\n', Ki);
fprintf('Nb = %.1f            (esperado ≈ 1503)\n', Nb);
fprintf('  u logo após degrau de r: %.0f cont./°C → degrau de 5 °C: u0 + %.0f\n', Nb, 5*Nb);

%% 4. Malha fechada r → y (contínua, sem atraso): Tr, Mp, ganho DC
Amf = Aa - Ba*Ka;
Bmf = [Bp*Nb; 1];
Tyr = ss(Amf, Bmf, [Cp 0], 0);
Tyr_min = minreal(zpk(Tyr), 1e-6);
S = stepinfo(Tyr);
fprintf('\nY/R após cancelamentos: %s', evalc('disp(Tyr_min)'));
fprintf('Tr = %.2f s (esp. %g s)   Mp = %.2f %% (esp. 0 %%)   ganho DC = %.4f   ts(2%%) = %.1f s\n', ...
        S.RiseTime, Tr, S.Overshoot, dcgain(Tyr), S.SettlingTime);
figure('Name', 'Degrau de referência (contínuo)');
step(Tyr, tf(1, [Tr/2.2 1]), '--', 150); grid on
legend('Y/R projetado', '1/(\tau s + 1), \tau = Tr/2,2', 'Location', 'southeast')
title(sprintf('Degrau unitário de r: Tr = %.1f s, Mp = %.1f %%', S.RiseTime, S.Overshoot))

%% 5. Observador aumentado: processo + gerador de senoide em w0
%   Gerador: xs' = As xs,  d = Cs xs = xs1 (perturbação na entrada do processo, em contagens)
%   Ao = [Ap  Bp·Cs; 0  As],  Co = [Cp 0 0]
As = [0 1; -w0^2 0];
Cs = [1 0];
Ao = [Ap          Bp*Cs;
      zeros(2)    As   ];
Bo = [Bp; 0; 0];
Co = [Cp 0 0];
fprintf('\nPosto da observabilidade de (Ao, Co): %d de %d\n', rank(obsv(Ao, Co)), size(Ao, 1));
po = OBS_FATOR*[-1/Tp1, -1/Tp2, -1/Tp1, -1/Tp1];
L  = acker(Ao', Co', po)';                     % polo triplo: o acker avisa "more than 10% in error",
                                                % mas os autovalores conferidos abaixo batem
fprintf('Polos do observador (%g× os do processo): %s\n', OBS_FATOR, mat2str(po, 4));
fprintf('L = [%s]''\n', sprintf(' %.5g', L));
fprintf('  polos de Ao − L·Co conferidos: %s\n', mat2str(sort(eig(Ao - L*Co)).', 4));

%% 6. Réplica LTI do Prj2CDig.slx: rejeição da senoide com observador ligado e desligado
% Igual ao diagrama: o processo recebe u + Ta + W/Kp (W e Ta somam na entrada, em °C); o observador
% recebe v = Nb r + Ki xi − K x̂ (antes de subtrair d̂) e NÃO tem o acoplamento Bp·Cs. Com u = v − d̂,
% a dinâmica do erro de estimação é exatamente Ao − L·Co (troca de sinal do estado do gerador).
% Estados: [x(2); xi; x̂(2); ŝ(2)]   entradas: [r; Ta; W]   saídas: [y; u; d̂]
Gn_w0 = abs(evalfr(tf([Tz 1], conv([Tp1 1], [Tp2 1])), 1i*w0));
fprintf('\n|Gn(j·w0)| = %.4f → senoide de W com amplitude %g °C dá ±%.2f °C em Tp em malha aberta\n', ...
        Gn_w0, AMP_W, AMP_W*Gn_w0);
fprintf('  (equivale a ±%.0f contagens de u; degrau AMP_DC = %g °C equivale a %.0f cont.)\n', ...
        AMP_W/Kp, AMP_DC, AMP_DC/Kp);
L12 = L(1:2);  L34 = L(3:4);  E = [1; 1];
for on = [1 0]
    Acl = [Ap,          Bp*Ki,  -Bp*K,                   -on*Bp*Cs;
           -Cp,         0,      zeros(1,2),              zeros(1,2);
           L12*Cp,      Bp*Ki,  Ap - Bp*K - L12*Cp,      zeros(2);
           L34*Cp,      zeros(2,1), -L34*Cp,             As];
    Bcl = [Bp*Nb  E  E;
           1      0  0;
           Bp*Nb  zeros(2,1) zeros(2,1);
           zeros(2,3)];
    Ccl = [Cp           0       zeros(1,2)   zeros(1,2);
           zeros(1,2)   Ki      -K           -on*Cs;
           zeros(1,5)                        Cs];
    Dcl = [0 0 0; Nb 0 0; 0 0 0];                % u = Nb·r + ... (passagem direta de r)
    sys = ss(Acl, Bcl, Ccl, Dcl);
    sys.InputName = {'r', 'Ta', 'W'};  sys.OutputName = {'y', 'u', 'dhat'};
    if on, sys_on = sys; else, sys_off = sys; end
    % Com o observador desligado o gerador ŝ continua no modelo, mas não volta para u nem para y: são dois
    % polos em ±j·w0 que não aparecem em y/W. Avaliar y/W direto em j·w0 divide por zero (dá Inf ou um
    % número qualquer); sminreal tira os estados que não afetam y e u antes da conta.
    sys_yu = sminreal(sys({'y', 'u'}, :));
    Hyw = evalfr(sys_yu('y', 'W'), 1i*w0);
    fprintf('Observador %s: estável = %d, |Y/W(j·w0)| = %.2e → ±%.3f °C de Tp em regime\n', ...
            NOME_OBS{on + 1}, isstable(sys_yu), abs(Hyw), abs(Hyw)*AMP_W);
end
Hdw = evalfr(sys_on('dhat', 'W'), 1i*w0);
fprintf('d̂/W em w0 (ligado): |·|·Kp = %.4f, fase = %.2f° (ideal: 1 e 0°, d̂ = W/Kp)\n', ...
        abs(Hdw)*Kp, angle(Hdw)*180/pi);
fprintf('Degrau de r (réplica): Tr = %.2f s, Mp = %.2f %%\n', ...
        stepinfo(sys_on('y', 'r')).RiseTime, stepinfo(sys_on('y', 'r')).Overshoot);

%% 7. Condições iniciais: equilíbrio no P.O. (r = PO, W = 0, Ta medida)
% Sem isso o .slx parte de Tp = 0 °C e o transitório inicial esconde o resto. O equilíbrio muda
% com o observador ligado/desligado (d̂ tem offset de Ta, que o observador não modela), por isso
% um vetor para cada caso; a seção 8 copia o certo para x1i, x2i, xii, x1ei, x2ei, xs1i, xs2i.
xeq = struct();
for on = [1 0]
    if on, sys = sys_on; else, sys = sys_off; end
    xe  = -sys.A \ (sys.B*[PO; Ta; 0]);
    ye  = sys.C*xe + sys.D*[PO; Ta; 0];
    xeq.(sprintf('on%d', on)) = xe;
    fprintf('Equilíbrio no P.O., observador %s: y = %.2f °C, u = %.0f cont., d̂ = %.0f cont.\n', NOME_OBS{on + 1}, ye);
end
fprintf('  (d̂ ≠ 0 em regime: offset de Ta, que o observador não modela; o integrador absorve o resto)\n');
x1i = 0; x2i = 0; xii = 0; x1ei = 0; x2ei = 0; xs1i = 0; xs2i = 0;   % a seção 8 sobrescreve

%% 8. Simulink: Prj2CDig.slx com observador ligado e desligado
% Cópia do modelo do professor nesta pasta. Alterações só em memória (o .slx não é salvo):
%   Step2 (degrau em 1000 s) = −AMP_DC, Step1 (senoide de 1800 a 3000 s) = −AMP_W,
%   "Manual Switch" (nome com quebra de linha no .slx) escolhe se d̂ é subtraído de u (sw = 0 ligado, 1 desligado).
% Referência: onda quadrada PO ± 5 °C, 0,00125 Hz (começa em PO − 5, troca a cada 400 s). Cada troca
% é um degrau de 10 °C (salto de Nb·10 ≈ 15000 em u): u sai de [0, umax], e o .slx não tem saturação.
mdl = 'Prj2CDig';
load_system(mdl);
set_param([mdl '/Step2'], 'After',  '-AMP_DC');
set_param([mdl '/Step1'], 'Before', '-AMP_W');
res = struct();
for on = OBS_ON
    set_param([mdl '/Manual ' newline 'Switch'], 'sw', num2str(1 - on));
    xe = xeq.(sprintf('on%d', on));
    x1i  = xe(1);  x2i  = xe(2);  xii  = xe(3);
    x1ei = xe(4);  x2ei = xe(5);  xs1i = xe(6);  xs2i = xe(7);
    out = sim(mdl, 'ReturnWorkspaceOutputs', 'on', 'MaxStep', '1');
    sd  = out.ScopeData;                         % entrada 1: [Us, e_sin]; entrada 2: [Ta, W, R, Y]
    t = sd.time;  U = sd.signals(1).values;  Y = sd.signals(2).values;
    r = struct('t', t, 'u', U(:,1), 'dhat', U(:,2), 'w', Y(:,2), 'r', Y(:,3), 'y', Y(:,4));
    % Tr e Mp no degrau da quadrada em 400 s (PO−5 → PO+5; a quadrada começa em −5)
    r0 = r.r(find(t < 400, 1, 'last'));  r1 = r.r(find(t > 400, 1));
    j = t >= 400 & t < 800;  tj = t(j) - 400;  yn = (r.y(j) - r0)/(r1 - r0);
    Tr_sim = tj(find(yn >= 0.9, 1)) - tj(find(yn >= 0.1, 1));
    Mp_sim = max(0, (max(yn) - 1))*100;
    % Senoide: janela de 2400 a 3000 s (a quadrada troca em 2400 e 2800: usa 2480–2790, após o transitório)
    js = t >= 2480 & t <= 2790;
    amp = (max(r.y(js) - r.r(js)) - min(r.y(js) - r.r(js)))/2;
    fprintf('\nSimulink, observador %s: Tr = %.1f s, Mp = %.1f %%, erro senoidal ±%.3f °C, u ∈ [%.0f, %.0f]\n', ...
            NOME_OBS{on + 1}, Tr_sim, Mp_sim, amp, min(r.u), max(r.u));
    if max(r.u) > umax || min(r.u) < umin
        fprintf('  aviso: u sai de [%d, %d] (o .slx não satura; anti-windup entra na Fase 2)\n', umin, umax);
    end
    res.(sprintf('on%d', on)) = r;

    figure('Name', sprintf('Prj2CDig contínuo, observador %s', NOME_OBS{on + 1}));
    subplot(311); plot(t, r.r, 'k--', t, r.y); grid on; ylabel('T_p [°C]')
    legend('r', 'y', 'Location', 'best')
    title(sprintf('Simulink contínuo, observador %s (AMP\\_W = %g °C)', ...
          NOME_OBS{on + 1}, AMP_W))
    subplot(312); plot(t, r.u); yline(umax, 'r--'); grid on; ylabel('u [cont.]')
    subplot(313); plot(t, -r.w/Kp, t, r.dhat); grid on; ylabel('[cont.]'); xlabel('t [s]')
    legend('perturbação −W/Kp', 'saída do observador (e\_sin)', 'Location', 'best')
    % e_sin é o sinal do .slx que soma em u: compare só a parte que oscila com −W/Kp (o nível médio
    % é um offset do observador, que não tem modo constante; o integrador o compensa)
    if SALVAR_FIG
        if ~isfolder('outputs/fase1'), mkdir('outputs/fase1'); end
        exportgraphics(gcf, sprintf('outputs/fase1/proj2cdig_continuo_obs%d.png', on), 'Resolution', 150);
    end
end
if all(isfield(res, {'on0', 'on1'}))
    figure('Name', 'Observador ligado × desligado');
    plot(res.on0.t, res.on0.y - res.on0.r, res.on1.t, res.on1.y - res.on1.r); grid on
    xline([1000 1800 3000], ':', {'degrau W', 'senoide', 'fim senoide'})
    ylabel('y − r [°C]'); xlabel('t [s]')
    legend('observador desligado', 'observador ligado', 'Location', 'southoutside', 'Orientation', 'horizontal')
    ylim([-2 2])    % os picos de ±10 °C das trocas da quadrada saem do quadro: o que importa é a senoide
    title('Erro de seguimento: rejeição da perturbação senoidal')
    if SALVAR_FIG
        exportgraphics(gcf, 'outputs/fase1/proj2cdig_continuo_comparacao.png', 'Resolution', 150);
    end
end
% Para rodar à mão depois deste script: sim Prj2CDig (o modelo fica carregado com AMP_W/AMP_DC).

%% 9. Fase 2: projeto discreto com Ts = Td, atraso de 1 amostra e anti-windup (passos 2 a 5)
% Mesma receita da seção 3, agora no plano z (não é emulação do contínuo):
%   * planta modal discretizada por ZOH com Ts = Td: o atraso vira exatamente 1 amostra, que entra
%     como um estado a mais, zv = u(k−1);
%   * estado aumentado do controlador [x1 x2 | zv | xi], com xi(k+1) = xi(k) + Ts·(r − y);
%   * polos em z: z1 = e^(p1·Ts) (cancelado pelo zero do canal PI, Nb), zz = zero da planta discreta
%     (≈ e^(−Ts/Tz), cancela-se com ele), z3 = e^(3·p1·Ts) (o que sobra → 1ª ordem) e 0 (atraso);
%   * canal PI: Nb·r + Ki·Ts/(z − 1)·(r − y) tem zero em z = 1 − Ki·Ts/Nb → Nb = Ki·Ts/(1 − z1).
% Dois observadores preditores (entrada conhecida = u aplicado, saturado, em k−1), como no firmware:
%   * só senoide (b 1), estado [x1 x2 s1 s2]: gerador discretizado exatamente (Phis = expm(As·Ts));
%   * degrau + senoide (b 2, padrão), estado [x1 x2 s0 s1 s2], d = s0 + s1, s0(k+1) = s0(k): o modo
%     constante evita que um degrau do cooler seja "explicado" como começo de senoide (plano, 4.8).
% A compensação usa a PREDIÇÃO d̂(k+1) (o u calculado em k só chega à planta em k+1).
% Detalhe que decide a rejeição: o estado do atraso realimentado por Kz é a parte NOMINAL de u(k−1),
% zv = u_ap(k−1) + d̂ (sem a compensação); se a compensação voltasse por Kz, sobraria senoide.
Ts   = round(Td*1000)/1000;                 % = OBS_TS_MS/1000 do firmware
sysd = c2d(ss(Ap, Bp, Cp, 0), Ts, 'zoh');
Phi  = sysd.A;  Gam = sysd.B;
zz   = zero(sysd);
fprintf('\n=== Fase 2: projeto discreto, Ts = Td = %.3f s ===\n', Ts);
fprintf('Phi = diag(%.6f, %.6f)  Gam = [%.6f; %.6f]\n', Phi(1,1), Phi(2,2), Gam);
fprintf('Zero da planta discreta: %.5f   (e^(−Ts/Tz) = %.5f)\n', zz, exp(-Ts/Tz));

Ad = [Phi        Gam   zeros(2,1);
      zeros(1,2) 0     0;
      -Ts*Cp     0     1];
Bd = [0; 0; 1; 0];
z1 = exp(p1*Ts);  z3 = exp(3*p1*Ts);
pz = [z1, zz, z3, 0];
Kd  = acker(Ad, Bd, pz);
Kx  = Kd(1:2);  Kz = Kd(3);  Kid = -Kd(4);
Nbd = Kid*Ts/(1 - z1);
fprintf('Polos do controlador em z: %s\n', mat2str(pz, 5));
fprintf('K = [%.5f  %.5f]   Kz = %.5f   Ki = %.4f   Nb = %.2f\n', Kx, Kz, Kid, Nbd);
fprintf('  (contínuo da seção 3: K = [%.4f %.3f], Ki = %.3f, Nb = %.1f)\n', K, Ki, Nb);

% Malha fechada r → y (modelo discreto exato, sem saturação)
Acl_d = Ad - Bd*Kd;
Br_d  = Bd*Nbd + [0; 0; 0; Ts];
Tyr_d = ss(Acl_d, Br_d, [Cp 0 0], 0, Ts);
Sd = stepinfo(Tyr_d);
fprintf('Y/R discreto: ganho DC = %.4f, Tr = %.2f s (esp. %g), Mp = %.2f %% (esp. 0)\n', ...
        dcgain(Tyr_d), Sd.RiseTime, Tr, Sd.Overshoot);
fprintf('  polos de MF: %s\n', mat2str(sort(eig(Acl_d)).', 5));

% Observador preditor aumentado só com a senoide (b 1)
Phis = expm(As*Ts);
Aod = [Phi         Gam*Cs;
       zeros(2)    Phis  ];
Bod = [Gam; 0; 0];
Cod = [Cp 0 0];
pod = exp(OBS_FATOR*[-1/Tp1, -1/Tp2, -1/Tp1, -1/Tp1]*Ts);
Ld  = acker(Aod', Cod', pod)';
Dps = [0 0 Cs*Phis];                        % d̂(k+1) = Dps·x̂
fprintf('Observador só senoide (%g× os polos do processo): polos %s\n', OBS_FATOR, mat2str(pod, 4));
fprintf('L = [%s]''   polos conferidos: %s\n', sprintf(' %.5g', Ld), ...
        mat2str(sort(abs(eig(Aod - Ld*Cod))).', 4));

% Observador preditor aumentado com degrau + senoide (b 2): um estado e um polo a mais
Phid = blkdiag(1, Phis);  Cd = [1 1 0];
AodD = [Phi          Gam*Cd;
        zeros(3,2)   Phid  ];
BodD = [Gam; 0; 0; 0];
CodD = [Cp 0 0 0];
podD = exp(OBS_FATOR*[-1/Tp1, -1/Tp2, -1/Tp1, -1/Tp1, -1/Tp1]*Ts);
LdD  = acker(AodD', CodD', podD)';          % polo quádruplo: o acker avisa, os polos conferidos batem
DpD  = [0 0 Cd*Phid];                       % d̂(k+1) = ŝ0 + Phis(1,:)·[ŝ1; ŝ2]
fprintf('Observador degrau + senoide: posto da observabilidade %d de 5, polos %s\n', ...
        rank(obsv(AodD, CodD)), mat2str(podD, 4));
fprintf('L = [%s]''   polos conferidos: %s\n', sprintf(' %.5g', LdD), ...
        mat2str(sort(abs(eig(AodD - LdD*CodD))).', 4));

% ---- Simulação do ensaio da Fig. 4 (comando f do firmware): b 0, b 1 e b 2 ----
% Planta CONTÍNUA (passo fino dt = Ts/10, atraso de Td = 10 passos) + controlador discreto como no
% firmware: variáveis de desvio, saturação 0..umax, integração condicional, ruído de medida, os dois
% observadores rodando juntos (o b escolhe qual compensa; b 0 usa o x̂ do só senoide, como a Fig. 3).
% Perturbação na entrada, em contagens: −AMP_DC/Kp a partir de 1000 s e senoide −AMP_W/Kp·sin
% de 1800 a 3000 s (AMP_W e AMP_DC da seção 0, em °C equivalentes como no .slx).
% A simulação está na função sim_obs, no fim do arquivo.
NOME_B = {'desligado', 'só senoide', 'degrau + senoide'};   % NOME_B{b + 1}
RUIDO  = 0.05;                     % desvio-padrão do ruído de Tp na bancada [°C] (Fase 0)
T_FIM  = 3600;
D = struct('Ts', Ts, 'nf', 10, 'Ap', Ap, 'Bp', Bp, 'Cp', Cp, 'Td', Td, ...
           'u0', (PO - Ta)/Kp, 'y0', PO - Ta, 'Ta', Ta, 'umin', umin, 'umax', umax, ...
           'Kx', Kx, 'Kz', Kz, 'Ki', Kid, 'Nb', Nbd, ...
           'Aos', Aod, 'Bos', Bod, 'Cos', Cod, 'Ls', Ld, 'Dps', Dps, ...
           'AoD', AodD, 'BoD', BodD, 'CoD', CodD, 'LD', LdD, 'DpD', DpD);
refq = @(t) PO + 5*(2*mod(floor(t/400), 2) - 1);              % começa em PO − 5, troca a cada 400 s
pert = @(t) -(AMP_DC/Kp)*(t >= 1000) ...
            - (AMP_W/Kp)*sin(w0*(t - 1800)).*(t >= 1800 & t < 3000);
rng(1);  ruido = RUIDO*randn(1, ceil(T_FIM/Ts) + 1);
sim2 = cell(1, 3);
for bm = 0:2
    L_ = sim_obs(D, bm, refq, pert, ruido, T_FIM, 1);
    sim2{bm + 1} = L_;
    m = metricas_ensaio(L_, PO, Ts, umin, umax);
    fprintf(['Ensaio simulado, b %d (%s): Tr(10 °C) = %.1f s, Mp = %.1f %%, degrau de W: queda %+.2f °C e ' ...
             'repique %+.2f °C, erro na senoide ±%.2f °C, d̂ com cooler constante %.0f (real %.0f), saturado %.0f s\n'], ...
            bm, NOME_B{bm + 1}, m.Tr, m.Mp, m.queda, m.repique, m.sen, m.dc, -AMP_DC/Kp, m.sat);
end
fprintf('  (com ruído de %.2f °C; o degrau de 10 °C satura u: Tr e Mp de projeto vêm do degrau pequeno abaixo)\n', RUIDO);

% Degrau pequeno (2 °C) sem perturbação e sem ruído, com b 2: confere Tr e Mp sem saturar (Etapa 2)
L_ = sim_obs(D, 2, @(t) PO + 2*(t >= 100), @(t) 0, zeros(1, 200), 600, 1);
td = L_(:,1);  jj = td >= 100;  yn = (L_(jj,2) - PO)/2;  tj = td(jj) - 100;
fprintf('Degrau de 2 °C (b 2, degrau + senoide): Tr = %.1f s, Mp = %.2f %%, u máximo = %.0f\n', ...
        tj(find(yn >= 0.9, 1)) - tj(find(yn >= 0.1, 1)), max(0, max(yn) - 1)*100, max(L_(:,4)));

figure('Name', 'Fase 2: ensaio da Fig. 4 simulado (discreto, com atraso, saturação e ruído)', ...
       'Position', [100 100 1400 800]);
for bm = 0:2
    L_ = sim2{bm + 1};
    subplot(3, 3, 1 + bm); plot(L_(:,1), L_(:,3), 'k--', L_(:,1), L_(:,2)); grid on
    ylabel('T_p [°C]'); title(sprintf('observador %s', NOME_B{bm + 1})); legend('r', 'y', 'Location', 'best')
    subplot(3, 3, 4 + bm); plot(L_(:,1), L_(:,4)); yline(umax, 'r--'); grid on; ylabel('u [cont.]')
    subplot(3, 3, 7 + bm); plot(L_(:,1), L_(:,6), L_(:,1), L_(:,5)); grid on
    ylabel('[cont.]'); xlabel('t [s]'); legend('perturbação', 'd̂(k+1)', 'Location', 'best')
end
sgtitle(sprintf('Discreto (Ts = %.3f s), observador com polos %g× os do processo, AMP\\_W = %g °C', ...
        Ts, OBS_FATOR, AMP_W))
if SALVAR_FIG
    if ~isfolder('outputs/fase2'), mkdir('outputs/fase2'); end
    exportgraphics(gcf, 'outputs/fase2/proj2cdig_discreto_ensaio.png', 'Resolution', 150);
end

% Erro y − r dos três casos (o que interessa: degrau de W em 1000 s e senoide de 1800 a 3000 s)
figure('Name', 'Fase 2: erro de seguimento, b 0 × b 1 × b 2', 'Position', [100 100 1100 520]);
hold on
for bm = 0:2, plot(sim2{bm + 1}(:,1), sim2{bm + 1}(:,2) - sim2{bm + 1}(:,3)); end
hold off; grid on; ylim([-4 3])
xline([1000 1800 3000], ':', {'degrau W', 'senoide', 'fim senoide'})
ylabel('y − r [°C]'); xlabel('t [s]')
legend(strcat('observador', {' '}, NOME_B), 'Location', 'southoutside', 'Orientation', 'horizontal')
title(sprintf(['Discreto, observador %g×: rejeição do degrau e da senoide ' ...
               '(picos das trocas de referência fora do quadro)'], OBS_FATOR))
if SALVAR_FIG
    exportgraphics(gcf, 'outputs/fase2/proj2cdig_discreto_comparacao.png', 'Resolution', 150);
end

% ---- Tabela de compromisso dos polos do observador degrau + senoide (b 2) — passos 5 e 8 ----
% Roteiro, passo 5: refinar a posição dos polos do observador na simulação; passo 8: justificar o
% compromisso. Para cada fator: ensaio f simulado (degrau de W e senoide), ruído de medida passado a u
% (σ de u com r constante e sem perturbação) e sobrepasso do degrau de 2 °C com o ganho real ±20 %
% diferente do modelo (sem ruído). Polos rápidos rejeitam melhor e erram menos com o modelo, mas
% passam mais ruído para u.
fprintf('\nCompromisso do observador degrau + senoide (b 2):\n');
fprintf('  fator | queda / repique W | senoide | σ(u) ruído | σ(Tp) ruído | Mp Kp+20%% | Mp Kp−20%%\n');
for f = OBS_FATORES
    Df = D;
    Df.LD = acker(AodD', CodD', exp(f*[-1/Tp1, -1/Tp2, -1/Tp1, -1/Tp1, -1/Tp1]*Ts))';
    m = metricas_ensaio(sim_obs(Df, 2, refq, pert, ruido, T_FIM, 1), PO, Ts, umin, umax);
    Lr = sim_obs(Df, 2, @(t) PO, @(t) 0, ruido, 1500, 1);
    jr = Lr(:,1) >= 500;
    mp = zeros(1, 2);  ganhos = [1.2 0.8];
    for i = 1:2
        Lg = sim_obs(Df, 2, @(t) PO + 2*(t >= 100), @(t) 0, zeros(1, 200), 700, ganhos(i));
        mp(i) = max(0, (max(Lg(:,2)) - (PO + 2))/2*100);
    end
    marca = '';  if f == OBS_FATOR, marca = '  ← adotado'; end
    fprintf('  %4g× | %+.2f / %+.2f °C  | ±%.2f °C | %4.0f cont. | %.3f °C    | %5.1f %%  | %5.1f %%%s\n', ...
            f, m.queda, m.repique, m.sen, std(Lr(jr,4)), std(Lr(jr,2)), mp(1), mp(2), marca);
end

%% 10. Linhas para o firmware (proj2cdig/firmware/main/proj2cdig_config.h, bloco "modo OBS")
fd = @(v) sprintf('%.8gf', v);
fx = @(v) [repmat('(', 1, v < 0), fd(v), repmat(')', 1, v < 0)];   % negativos entre parênteses
fprintf('\n/* ---- cole no proj2cdig_config.h (gerado pelo proj2cdig_m.m, seção 10) ---- */\n');
fprintf('#define OBS_TS_MS          %d          /* Ts = Td */\n', round(Ts*1000));
fprintf('#define OBS_TS_S           %s\n', fd(Ts));
fprintf('#define OBS_PHI1           %s\n#define OBS_PHI2           %s\n', fx(Phi(1,1)), fx(Phi(2,2)));
fprintf('#define OBS_GAM1           %s\n#define OBS_GAM2           %s\n', fx(Gam(1)), fx(Gam(2)));
fprintf('#define OBS_C1             %s\n#define OBS_C2             %s\n', fx(Cp(1)), fx(Cp(2)));
fprintf('#define OBS_PHIS11         %s\n#define OBS_PHIS12         %s\n', fx(Phis(1,1)), fx(Phis(1,2)));
fprintf('#define OBS_PHIS21         %s\n#define OBS_PHIS22         %s\n', fx(Phis(2,1)), fx(Phis(2,2)));
fprintf('#define OBS_K1             %s\n#define OBS_K2             %s\n', fx(Kx(1)), fx(Kx(2)));
fprintf('#define OBS_KZ             %s\n#define OBS_KI             %s\n#define OBS_NB             %s\n', ...
        fx(Kz), fx(Kid), fx(Nbd));
fprintf('#define OBS_L1             %s\n#define OBS_L2             %s\n', fx(Ld(1)), fx(Ld(2)));
fprintf('#define OBS_L3             %s\n#define OBS_L4             %s\n', fx(Ld(3)), fx(Ld(4)));
for i = 1:5
    fprintf('#define OBS_LD%d            %s\n', i, fx(LdD(i)));
end


%% Funções locais (o MATLAB exige que fiquem no fim do script)
function L = sim_obs(D, bm, refq, pert, ruido, T_FIM, ganho_real)
% Ensaio simulado como no firmware: planta contínua (passo Ts/nf, atraso Td, ganho real = ganho_real·Kp)
% e controlador discreto com os dois observadores; bm = comando b (0, 1 ou 2).
% Saída L = [t, Tp, r, u aplicado, d̂(k+1), perturbação], uma linha por amostra.
dt = D.Ts/D.nf;
sysf = c2d(ss(D.Ap, ganho_real*D.Bp, eye(2), 0), dt, 'zoh');
Phf = sysf.A;  Gmf = sysf.B;
nd = round(D.Td/dt);
x  = -D.Ap\(ganho_real*D.Bp)*D.u0;   % processo em equilíbrio com u0 (com o ganho real)
y0 = D.Cp*x;                          % desvio zero na partida, como no firmware (y0 = Tp de entrada)
xs = zeros(4,1); xd = zeros(5,1); xi = 0; zu = 0; zv = 0; ud = 0;
buf = zeros(1, nd + 1);               % desvio de u em trânsito no atraso (Td = nd passos)
nk = floor(T_FIM/D.Ts);
L = nan(nk, 6);
for k = 0:nk-1
    t = k*D.Ts;
    y = D.Cp*x - y0 + ruido(min(k+1, numel(ruido)));
    r = refq(t) - D.Ta - D.y0;
    e = r - y;
    if bm == 2, xh = xd; dpred = D.DpD*xd; else, xh = xs; dpred = D.Dps*xs; end
    dc = (bm > 0)*dpred;
    uu = D.u0 + D.Nb*r + D.Ki*xi - D.Kx*xh(1:2) - D.Kz*zv - dc;
    if ~((uu > D.umax && e > 0) || (uu < D.umin && e < 0)), xi = xi + D.Ts*e; end
    ua = min(max(uu, D.umin), D.umax);  ud = ua - D.u0;
    xs = D.Aos*xs + D.Bos*zu + D.Ls*(y - D.Cos*xs);
    xd = D.AoD*xd + D.BoD*zu + D.LD*(y - D.CoD*xd);
    zu = ud;  zv = ud + dc;
    L(k+1,:) = [t, y + D.Ta + D.y0, refq(t), ua, dpred, pert(t)];
    for j = 1:D.nf
        buf = [buf(2:end) ud];
        x = Phf*x + Gmf*(D.u0 + buf(1) + pert(t + (j-1)*dt)/ganho_real);  % perturbação em °C de regime
    end
end
end

function m = metricas_ensaio(L, PO, Ts, umin, umax)
% Métricas do ensaio f: Tr/Mp na troca de 400 s, queda e repique após o degrau de W (1000–1195 s, antes
% da troca de referência de 1200 s), erro na senoide (janelas 2200–2400 e 2600–2800 s), d̂ médio com o
% cooler constante (1600–1800 s) e tempo saturado.
t = L(:,1); y = L(:,2); r = L(:,3); u = L(:,4); e = y - r;
jj = t >= 400 & t < 800;  tj = t(jj) - 400;  yn = (y(jj) - (PO - 5))/10;
m.Tr = tj(find(yn >= 0.9, 1)) - tj(find(yn >= 0.1, 1));
m.Mp = max(0, max(yn) - 1)*100;
jw = t >= 1000 & t < 1195;
m.queda = min(e(jw));  m.repique = max(e(jw));
m.sen = 0;
for a0 = [2200 2600]
    js = t >= a0 & t < a0 + 200;
    m.sen = max(m.sen, (max(e(js)) - min(e(js)))/2);
end
m.dc  = mean(L(t >= 1600 & t < 1800, 5));
m.sat = sum(u >= umax | u <= umin)*Ts;
end

