% proj2cdig_m.m — Prj2CDig: controle digital PI anti-windup por realimentação de estados com
% observador de perturbações senoidais, atenuando a perturbação TRIANGULAR do cooler
% ENE0167 Controle Digital · UnB · grupo 2
%
% Roteiro novo (Referencias/Prj2CDig.pdf, dez/2026) e Prj2CDig_m.m do Prof. Adolfo, adaptados para:
%   * o modelo P2DZ do PRBS de 05/12/2026 (bancada com MOSFET IRLZ44N e pasta térmica), identificado
%     pelo proj1cdig_m.m com partição 70/30 (proj1cdig/outputs/Z/modelo_70_30.mat);
%   * a MESMA estrutura discreta do professor (Prj2CDig.slx): Ts = Td/2, forma modal discretizada por
%     Euler e o atraso de 2 amostras na SAÍDA (estados x3 e x4), canal PI com xi(k+1) = xi(k) + e(k);
%   * especificações do grupo 2: P.O. 50 °C, w0 = 0,065 rad/s, Mp = 10 %, Tr = 25 s, ts < 100 s,
%     atenuação da triangular < 0,3 °C;
%   * atuador em contagens de 16 bits (U_MAX = 21000) e as unidades do firmware.
%
% Rode seção por seção (Ctrl+Enter) a partir da pasta proj2cdig/, ou tudo com Run.
%   0–2  parâmetros, modelo e modelo discreto do professor
%   3    controlador (polos: Nb cancela e^(−Ts/Tp2), um sobre o zero, par complexo, 0)
%   4    observadores (só senoide = o do roteiro; degrau + senoide = extra, comando b 2)
%   5    ensaio da Fig. 4 simulado, como no firmware: tr, Mp, ts em 2800 s e ISE de 2100 a 3000 s
%   6    tabela de compromisso dos polos do observador (passos 5 e 9 do roteiro)
%   7    o mesmo projeto rodando no Prj2CDig.slx do professor (se o arquivo estiver nesta pasta)
%   8    linhas OBS_* para o proj2cdig_config.h do firmware
%   9    equações e matrizes em LaTeX para o relatório (outputs/C/proj2cdig_matrizes.tex)
% Conferência independente em Python: proj2cdig_sim.py.
%
% Variáveis que o Prj2CDig.slx do professor lê do workspace (NÃO renomear):
%   Ta PO Kp Tp1 Tp2 Am Bm Ts w0 AmpW0 Sat K(1:4) Ki Nb L(1:4) Lo(1:2) x1i x2i xii

clear; close all; clc

%% 0. Parâmetros  <<< TROQUE AQUI >>>
ARQ_MODELO = '../proj1cdig/outputs/Z/modelo_70_30.mat';   % 70/30 (05/12); o anterior (5/95) é modelo_identificado.mat
ARQ_PRBS   = '../proj1cdig/outputs/Z/proj2cdig_prbs2_2026-12-05_04-03-23.csv';   % só para Ta

PO   = 50;          % ponto de operação [°C]
MP   = 10;          % sobrepasso desejado [%]           (grupo 2)
TR   = 25;          % tempo de subida 10–90 % [s]       (grupo 2)
TS_MAX = 100;       % tempo de acomodação (2 %) máximo [s]
w0   = 0.065;       % frequência da perturbação [rad/s] (período 96,7 s)
umax = 21000;       % = U_MAX do firmware [contagens de 16 bits]
umin = 0;
U0_MEDIDO = 6300;   % u que mantém Tp em ~50 °C na bancada atual (u0 do PRBS de 05/12, Ta ≈ 28 °C);
                    % só aparece no fprintf da seção 1. O modelo pede ~6900: o ganho estático a 50 °C
                    % é ~10 % maior que Kp (Kp é de pequenos sinais)

% Perturbação W: em °C equivalentes na entrada (W constante = w °C desloca Tp em w °C em regime;
% equivale a w/Kp contagens de u), como no .slx do professor.
% Fase 0 (29/11/2026, malha aberta a ~50 °C): wc 900 derruba Tp 5,6 °C em regime → AMP_DC = 5,6.
% AMP_DC e AMP_W foram medidos na bancada anterior à troca do MOSFET e à pasta térmica (05/12) e
% mantidos: só dimensionam a perturbação na simulação, não entram no projeto de K e L.
% AMP_W: amplitude da TRIANGULAR em W. Se o cooler em "wt" causa ±a °C em Tp em malha aberta,
% AMP_W ≈ a / (0,81·|Gn(j·w0)|) (0,81 = 8/π², fundamental da triangular; a seção 2 imprime |Gn(j·w0)|).
AMP_W  = 1.05;      % faixa 750..950 (wp 850 100, padrão do firmware desde 03/12): fundamental de Tp de
                    % ±0,39 °C em malha aberta (deduzida do teste de resíduo com b 0, onde a malha amplifica 4,7×).
                    % A faixa 577..1023 (AMP_W 6,5) foi descartada: o cooler não é linear nela e as harmônicas
                    % (2ª a 4ª, ~15 %) deixavam ±1,0 °C de resíduo (medido). Ver proj2cdig_harmonicas.py.
AMP_DC = 5.75;       % degrau constante de W a partir de 1000 s [°C] (wc 900, Fase 0)
RUIDO  = 0.09;      % desvio-padrão do ruído de Tp [°C] (Fase 0: 0,06; 0,075 com o cooler girando)

OBS_FATOR   = 14;          % polos do observador = OBS_FATOR × polos-base (seção 4). Professor: 6.
                           % 14 saiu da tabela de compromisso da seção 6, refeita com o modelo 70/30
                           % (08/12): 6× deixa ±0,76 °C de resíduo e Mp de 105 % com Kp −20 %; 14× tem o
                           % menor ruído em u (151 cont.) e Mp de 10,6–10,7 % com Kp ±20 %
OBS_R_OSC   = [];          % [] = regra do professor (ADOTADA): os 6 polos do observador são OBS_FATOR ×
                           % [−1/Tp2, −1/Tz, −1/Tp1, par do controlador, −|Re(par)|], mapeados por e^(s·Ts);
                           % o par do oscilador fica em 0,1988 ± j0,3972 (|z| = 0,444).
                           % Alternativa, não adotada: um número r põe o par do oscilador em r·e^(±j·w0·Ts)
                           % (seção 4). Com 0,95 e o modelo 70/30, o degrau do cooler dava −8,4/+13 °C e o Mp
                           % ia a 64 % e 210 % com Kp ±20 %; 0,9 foi usado com o modelo anterior (03/12)
OBS_FATORES = [6 10 14 18];   % fatores comparados na tabela da seção 6
SALVAR_FIG  = true;        % grava as figuras em DIR_OUT
DIR_OUT     = 'outputs/C'; % figuras e .tex gerados por este script

%% 1. Modelo identificado (PRBS de 05/12/2026, 9,1 h, partição 70/30, fit 95,2 %)
%                    1 + Tz s
%   G(s) = Kp ------------------- e^(-Td s),   y = Tp − Ta,  u em contagens
%             (1 + Tp1 s)(1 + Tp2 s)
M = load(ARQ_MODELO, 'Kp', 'Tz', 'Tp1', 'Tp2', 'Td');   % o .mat também tem K/Ts do PI do Prj1: não carregar
Kp = M.Kp; Tz = M.Tz; Tp1 = M.Tp1; Tp2 = M.Tp2; Td = M.Td;
if Tp2 > Tp1, [Tp1, Tp2] = deal(Tp2, Tp1); end          % Tp1 = polo lento
fprintf('Modelo: Kp = %.7f °C/cont  Tz = %.2f s  Tp1 = %.2f s  Tp2 = %.2f s  Td = %.3f s\n', ...
        Kp, Tz, Tp1, Tp2, Td);

Ta = 26.8;                                % reserva, se o CSV do PRBS não estiver na pasta; com ele, Ta = 28,36 °C
                                          % (média da coleta de 05/12; entra no .slx do professor)
if isfile(ARQ_PRBS)
    T  = readtable(ARQ_PRBS, 'TextType', 'string');
    Ta = mean(T.ta(T.modo == "PRBS"), 'omitnan');
end
fprintf('Ta = %.2f °C; u no P.O. pelo modelo = %.0f cont. (medido: %d)\n', Ta, (PO - Ta)/Kp, U0_MEDIDO);

%% 2. Modelo discreto do professor: Ts = Td/2, Euler na forma modal, atraso de 2 amostras na saída
%   G(s)/Kp = Am/(Tp1 s + 1) + Bm/(Tp2 s + 1)
%   x1(k+1) = (1 − Ts/Tp1) x1 + Kp u        x3(k+1) = Am·Ts/Tp1·x1 + Bm·Ts/Tp2·x2   (y sem atraso)
%   x2(k+1) = (1 − Ts/Tp2) x2 + Kp u        x4(k+1) = x3                           y(k) = x4(k)
% (x1 e x2 ficam em escala 1/Ts em relação à forma modal contínua; é o que o Prj2CDig.slx usa)
Am = (Tz - Tp1)/(Tp2 - Tp1);   Bm = 1 - Am;
Ts = Td/2;
Ad = [1-Ts/Tp1  0          0  0
      0         1-Ts/Tp2   0  0
      Am*Ts/Tp1 Bm*Ts/Tp2  0  0
      0         0          1  0];
Bd = [Kp; Kp; 0; 0];
Cd = [0 0 0 1];
zz = 1 - Ts/Tz;                         % zero do modelo de Euler (≈ e^(−Ts/Tz))
fprintf('\n=== Modelo discreto: Ts = Td/2 = %.4f s (atraso = 2 amostras) ===\n', Ts);
fprintf('Am = %.5f  Bm = %.5f  polos de Euler %.5f e %.5f (ZOH exato: %.5f e %.5f)\n', ...
        Am, Bm, Ad(1,1), Ad(2,2), exp(-Ts/Tp1), exp(-Ts/Tp2));
fprintf('Zero do modelo: %.5f (= 1 − Ts/Tz; zeros de ss: %s)\n', zz, mat2str(zero(ss(Ad, Bd, Cd, 0, Ts)).', 5));
% Euler × contínuo: resposta ao degrau de u (diferença máxima relativa ao ganho)
Gc = ss([-1/Tp1 0; 0 -1/Tp2], [Kp; Kp], [Am/Tp1 Bm/Tp2], 0);
Gz = c2d(Gc, Ts, 'zoh');  nk = round(600/Ts);
ye = filter_ss(Ad, Bd, Cd, ones(1, nk + 2));  ye = ye(3:end);          % tira os 2 atrasos
yz = filter_ss(Gz.A, Gz.B, Gz.C, ones(1, nk));
fprintf('Euler × ZOH exato (degrau de u, 600 s): diferença máxima = %.2f %% do ganho\n', ...
        100*max(abs(ye - yz))/Kp);
Gn_w0 = abs(evalfr(Gc, 1i*w0))/Kp;
fprintf('|Gn(j·w0)| = %.3f → triangular de amplitude %g °C em W dá ±%.2f °C em Tp em malha aberta\n', ...
        Gn_w0, AMP_W, 8/pi^2*AMP_W*Gn_w0);

%% 3. Controlador aumentado (canal I) por alocação de polos  [passo 3 do roteiro]
% Estado [x1 x2 x3 x4 | xi], xi(k+1) = xi(k) + r(k) − y(k);  u = Nb·r + Ki·xi − K·x̂
% Polos em z (5 = 2 do processo + 2 do atraso + 1 do canal I):
%   z_nb = e^(−Ts/Tp2)  cancelado pelo zero do canal PI:  Nb·(z − 1) + Ki = 0 → Nb = Ki/(1 − z_nb)
%   zz   = 1 − Ts/Tz    sobre o zero do processo
%   par complexo        define Mp e Tr (ζ e ωn ajustados para Mp = MP e Tr = TR no Y/R discreto)
%   0                   do atraso
% Sobra Y/R de 2ª ordem (com o atraso), como pede o roteiro.
Aa = [Ad zeros(4,1); -Cd 1];
Ba = [Bd; 0];
z_nb = exp(-Ts/Tp2);
zeta0 = -log(MP/100)/sqrt(pi^2 + log(MP/100)^2);              % 2ª ordem pura: ponto de partida
wn0   = (1 - 0.4167*zeta0 + 2.917*zeta0^2)/TR;
custo = @(v) erro_spec(v, Aa, Ba, Cd, Ts, z_nb, zz, MP, TR);
v = fminsearch(custo, [zeta0 wn0], optimset('TolX', 1e-8, 'TolFun', 1e-10, 'Display', 'off'));
zeta = v(1);  wn = v(2);
[Ka, Nb, pz] = projeta_controlador(Aa, Ba, Ts, z_nb, zz, zeta, wn);
K  = Ka(1:4);  Ki = -Ka(5);
Acl = Aa - Ba*Ka;  Br = Ba*Nb + [0; 0; 0; 0; 1];  Ccl = [Cd 0];
[tY, yY] = resp_degrau(Acl, Br, Ccl, Ts, 400);
[trY, mpY, tsY] = metricas_degrau(tY, yY, 0, 1);
sp = -zeta*wn + 1i*wn*sqrt(1 - zeta^2);                       % par no plano s (base do observador)
fprintf('\n=== Controlador (canal I + realimentação de estados) ===\n');
fprintf('Par complexo: zeta = %.4f, wn = %.5f rad/s (2ª ordem pura daria zeta = %.3f, wn = %.4f)\n', ...
        zeta, wn, zeta0, wn0);
fprintf('Polos em z: %s\n', mat2str(pz, 5));
fprintf('K = [%s]   Ki = %.4f   Nb = %.3f\n', sprintf(' %.5g', K), Ki, Nb);
fprintf('Y/R discreto: Tr = %.2f s (esp. %g)  Mp = %.2f %% (esp. %g)  ts(2%%) = %.1f s (esp. < %g)  ganho DC = %.4f\n', ...
        trY, TR, mpY, MP, tsY, TS_MAX, yY(end));
fprintf('Degrau de referência de 10 °C: salto imediato de u = Nb·10 = %.0f cont.\n', 10*Nb);

%% 4. Observadores aumentados  [passo 4 do roteiro]
% Só senoide (o do roteiro, comando b 1): estado [x1 x2 x3 x4 | s1 s2], d = s1, gerador na forma do
% professor: s1(k+1) = 2cos(w0·Ts)·s1 − s2,  s2(k+1) = s1.
% Degrau + senoide (extra, comando b 2): estado [x1 x2 x3 x4 | s0 s1 s2], d = s0 + s1, s0(k+1) = s0.
% Polos: OBS_FATOR × [−1/Tp2, −1/Tz, −1/Tp1, −|Re(par)|] (+ −1,5/Tp1 para o modo constante), mapeados por
% e^(s·Ts), e o par do oscilador em OBS_R_OSC·e^(±j·w0·Ts). (Regra do professor, OBS_R_OSC = []: o par do
% oscilador também é OBS_FATOR × o par do controlador.)
% Compensação: u = v − d̂(k). Aqui o atraso está na saída, então u(k) e d(k) entram juntos no modelo.
% A entrada conhecida do observador é o u APLICADO (saturado) — o .slx do professor usa o u antes da
% saturação; no firmware e na seção 5 usamos o aplicado, que não erra durante a saturação.
[Aos, Bos, Cos, Ls, Dps, pos] = projeta_observador(Ad, Bd, Cd, Ts, w0, OBS_FATOR, Tp1, Tp2, Tz, sp, false, OBS_R_OSC);
[AoD, BoD, CoD, LD, DpD, poD] = projeta_observador(Ad, Bd, Cd, Ts, w0, OBS_FATOR, Tp1, Tp2, Tz, sp, true, OBS_R_OSC);
fprintf('\n=== Observadores (%g× os polos-base; oscilador com |z| = %s) ===\n', OBS_FATOR, num2str(OBS_R_OSC));
fprintf('Só senoide: posto da observabilidade %d de 6; |polos| %s\n', rank(obsv(Aos, Cos)), ...
        mat2str(sort(abs(eig(Aos - Ls*Cos))).', 4));
fprintf('  L = [%s]''\n', sprintf(' %.5g', Ls));
fprintf('Degrau + senoide: posto %d de 7; |polos| %s\n', rank(obsv(AoD, CoD)), ...
        mat2str(sort(abs(eig(AoD - LD*CoD))).', 4));
fprintf('  L = [%s]''\n', sprintf(' %.5g', LD));

%% 5. Ensaio da Fig. 4 simulado, como no firmware (comando f)  [passos 5 e 8 do roteiro]
% Planta CONTÍNUA (passo Ts/10, atraso de Td) + controlador e observadores discretos, variáveis de
% desvio, saturação 0..umax, integração condicional, ruído de medida.
% Perfil: referência quadrada PO ± 5 °C a cada 400 s (começa em PO − 5); W constante (−AMP_DC) a partir
% de 1000 s; TRIANGULAR de amplitude AMP_W em torno de −AMP_DC de 1800 a 3000 s.
% Métricas do roteiro: tr, Mp e ts no degrau de referência de 2800 s (45 → 55 °C), medidos até 3000 s
% sobre Tp filtrado (média de 3 amostras: tira o ruído do sensor, não o sobrepasso), e
% ISE = Σ (r − y)²·Ts de 2100 a 3000 s.
NOME_B = {'desligado', 'só senoide', 'degrau + senoide'};   % NOME_B{b + 1}
T_FIM  = 3600;
D = struct('Ts', Ts, 'nf', 10, 'Td', Td, 'Kp', Kp, 'Tp1', Tp1, 'Tp2', Tp2, 'Tz', Tz, ...
           'u0', (PO - Ta)/Kp, 'y0', PO - Ta, 'Ta', Ta, 'umin', umin, 'umax', umax, ...
           'K', K, 'Ki', Ki, 'Nb', Nb, ...
           'Aos', Aos, 'Bos', Bos, 'Cos', Cos, 'Ls', Ls, 'Dps', Dps, ...
           'AoD', AoD, 'BoD', BoD, 'CoD', CoD, 'LD', LD, 'DpD', DpD);
refq = @(t) PO + 5*(2*mod(floor(t/400), 2) - 1);
pert = @(t) -(AMP_DC/Kp)*(t >= 1000) - (AMP_W/Kp)*tri_w0(t - 1800, w0).*(t >= 1800 & t < 3000);
rng(1);  ruido = RUIDO*randn(1, ceil(T_FIM/Ts) + 1);
sim2 = cell(1, 3);  met = cell(1, 3);
fprintf('\n=== Ensaio da Fig. 4 simulado (ruído %.2f °C, AMP_W = %g °C, triangular) ===\n', RUIDO, AMP_W);
for bm = 0:2
    sim2{bm + 1} = sim_obs(D, bm, refq, pert, ruido, T_FIM, 1);
    m = metricas_ensaio(sim2{bm + 1}, PO, Ts, umin, umax);  met{bm + 1} = m;
    fprintf(['b %d (%-16s): tr = %5.1f s  Mp = %5.1f %%  ts = %5.1f s  ISE = %6.0f  ' ...
             'triangular ±%.2f °C  degrau de W %+.2f/%+.2f °C  saturado %3.0f s\n'], ...
            bm, NOME_B{bm + 1}, m.tr, m.Mp, m.ts, m.ISE, m.tri, m.queda, m.repique, m.sat);
end
fprintf('Especificação: tr ≈ %g s, Mp ≈ %g %%, ts < %g s, triangular < 0,3 °C\n', TR, MP, TS_MAX);
fprintf(['(b 0: o par complexo, wn = %.3f rad/s, fica perto de w0 = %.3f rad/s e a malha AMPLIFICA a\n' ...
         ' triangular; o observador é o que traz o resíduo para baixo de 0,3 °C)\n'], wn, w0);

figure('Name', 'Prj2: ensaio da Fig. 4 simulado', 'Position', [60 60 1400 820]);
for bm = 0:2
    L_ = sim2{bm + 1};
    subplot(3, 3, 1 + bm); plot(L_(:,1), L_(:,3), 'k--', L_(:,1), L_(:,2)); grid on
    ylabel('T_p [°C]'); title(sprintf('observador %s', NOME_B{bm + 1}))
    xline([2100 2800 3000], ':', 'HandleVisibility', 'off');  legend('r', 'y', 'Location', 'best')
    subplot(3, 3, 4 + bm); plot(L_(:,1), L_(:,4)); yline(umax, 'r--'); grid on; ylabel('u [cont.]')
    subplot(3, 3, 7 + bm); plot(L_(:,1), L_(:,6), L_(:,1), L_(:,5)); grid on
    ylabel('[cont.]'); xlabel('t [s]'); legend('perturbação d', 'd estimada', 'Location', 'best')
end
sgtitle(sprintf('Ts = Td/2 = %.3f s, observador %g×, AMP\\_W = %g °C (triangular)', Ts, OBS_FATOR, AMP_W))
if SALVAR_FIG
    if ~isfolder(DIR_OUT), mkdir(DIR_OUT); end
    exportgraphics(gcf, fullfile(DIR_OUT, 'proj2cdig_ensaio_simulado.png'), 'Resolution', 150);
end

% Zoom no degrau de 2800 s (onde se medem tr, Mp e ts) e erro na janela do ISE
figure('Name', 'Prj2: degrau de 2800 s e erro', 'Position', [80 80 1200 480]);
subplot(1, 2, 1); hold on
for bm = 0:2
    L_ = sim2{bm + 1};  j = L_(:,1) >= 2750 & L_(:,1) <= 3000;
    plot(L_(j,1), movmean(L_(j,2), 3));
end
plot([2750 2800 2800 3000], [45 45 55 55], 'k--'); hold off; grid on
yline([PO+5-0.2, PO+5+0.2], ':'); yline(PO + 5 + MP/100*10, '--', sprintf('Mp %g %%', MP));
xlabel('t [s]'); ylabel('T_p filtrado [°C]'); title('Degrau de referência de 2800 s (tr, Mp, ts)')
legend([strcat('observador', {' '}, NOME_B), {'r'}], 'Location', 'southeast')
subplot(1, 2, 2); hold on
for bm = 0:2, L_ = sim2{bm + 1}; plot(L_(:,1), L_(:,2) - L_(:,3)); end
hold off; grid on; ylim([-3 3]); xlim([1000 3600])
xline([1800 2100 3000], ':', {'triangular', 'ISE', 'fim'}); xlabel('t [s]'); ylabel('y − r [°C]')
title('Erro (picos das trocas de referência fora do quadro)')
legend(strcat('observador', {' '}, NOME_B), 'Location', 'southoutside', 'Orientation', 'horizontal')
if SALVAR_FIG
    exportgraphics(gcf, fullfile(DIR_OUT, 'proj2cdig_degrau_2800.png'), 'Resolution', 150);
end

%% 6. Compromisso dos polos do observador só senoide (b 1)  [passos 5 e 9 do roteiro]
% Para cada fator: ensaio da seção 5, ruído passado a u (σ de u com r constante e sem perturbação) e
% sobrepasso de um degrau de 10 °C sem perturbação nem ruído com o ganho real ±20 % do modelo.
fprintf('\nCompromisso do observador só senoide (b 1):\n');
fprintf('  fator |  tr    Mp     ts  |  ISE  | triang. | σ(u) ruído | Mp Kp+20%% | Mp Kp−20%%\n');
for f = OBS_FATORES
    Df = D;
    [Df.Aos, Df.Bos, Df.Cos, Df.Ls, Df.Dps] = projeta_observador(Ad, Bd, Cd, Ts, w0, f, Tp1, Tp2, Tz, sp, false, OBS_R_OSC);
    m = metricas_ensaio(sim_obs(Df, 1, refq, pert, ruido, T_FIM, 1), PO, Ts, umin, umax);
    Lr = sim_obs(Df, 1, @(t) PO, @(t) 0, ruido, 1500, 1);  jr = Lr(:,1) >= 500;
    mp = zeros(1, 2);  ganhos = [1.2 0.8];
    for i = 1:2
        Lg = sim_obs(Df, 1, @(t) PO - 5 + 10*(t >= 300), @(t) 0, 0, 700, ganhos(i));
        jg = Lg(:,1) >= 300;
        [~, mp(i)] = metricas_degrau(Lg(jg,1), Lg(jg,2), PO - 5, PO + 5);
    end
    marca = '';  if f == OBS_FATOR, marca = '  ← adotado'; end
    fprintf('  %4g× | %4.1f s %4.1f %% %5.1f s | %5.0f | ±%.2f °C | %4.0f cont. | %6.1f %%  | %6.1f %%%s\n', ...
            f, m.tr, m.Mp, m.ts, m.ISE, m.tri, std(Lr(jr,4)), mp(1), mp(2), marca);
end

%% 7. O mesmo projeto no Prj2CDig.slx do professor (Figura 3 do roteiro)
% Copie Referencias/Prj2CDig.slx para esta pasta. O modelo é absoluto (com Ta) e parte do frio, como no
% roteiro; a perturbação é a do .slx (W = −AMP_DC em 1000 s, triangular de amplitude AMP_W de 1800 a
% 3000 s). Diferenças em relação à seção 5: o modelo do professor alimenta o observador com o u antes
% da saturação e da compensação, e o anti-windup dele congela o integrador sempre que satura.
% As 4 combinações (anti-windup e observador ligados/desligados) ficam nos scopes; o ISE aparece no
% bloco Display "ISE".
if isfile('Prj2CDig.slx')
    mdl = 'Prj2CDig';
    open_system(mdl);
    Sat = umax;  L = Ls(1:4);  Lo = Ls(5:6);              % nomes que o .slx lê
    AmpW0 = 2*w0/pi;  xii = 1;                            % triangular de -1 a 1: integral da quadrada
                                                          % (que começa negativa) partindo de +1
    x1i = Tp1*Ta;  x2i = Tp2*Ta;                          % processo parte de Tp = Ta
    set_param([mdl '/Step2'], 'After',  '-AMP_DC');
    set_param([mdl '/Step1'], 'Before', '-AMP_W');
    set_param([mdl '/Manual Switch1'], 'sw', '0');       % 0 = triangular (1 = senoide)
    % como no script do professor: 4 simulações, a última com anti-windup e observador ligados
    NOME_SN = {'sem', 'com'};
    for aw_on = [0 1]
        for obs_on = [0 1]
            set_param([mdl '/Anti-WindUp'], 'sw', num2str(1 - aw_on));   % 0 = com anti-windup
            set_param([mdl '/ObsW'], 'sw', num2str(1 - obs_on));         % 0 = com observador
            fprintf('Prj2CDig.slx: anti-windup %d, observador %d\n', aw_on, obs_on);
            titulo = [NOME_SN{aw_on + 1} ' anti-windup, ' NOME_SN{obs_on + 1} ' observador'];
            sc = get_param([mdl '/Prj2CDig'], 'ScopeConfiguration');      % 2 painéis: título nos dois
            for dsp = 1:2, sc.ActiveDisplay = dsp;  sc.Title = titulo;  end
            sc = get_param([mdl '/Prj2_Ta_W'], 'ScopeConfiguration');  sc.Title = titulo;
            sim(mdl);
            if ~(aw_on && obs_on)
                input('  >> veja os scopes "Prj2CDig" e "Prj2_Ta_W", anote o ISE e aperte Enter para a próxima', 's');
            end
        end
    end
    fprintf('(scopes com anti-windup e observador ligados; o ISE está no bloco Display "ISE")\n');
else
    fprintf('\n(Prj2CDig.slx não está nesta pasta: seção 7 pulada. Copie de Referencias/.)\n');
end

%% 8. Linhas para o firmware (proj2cdig/firmware/main/proj2cdig_config.h, bloco "modo OBS")
fd = @(v) sprintf('%.8gf', v);
fx = @(v) [repmat('(', 1, v < 0), fd(v), repmat(')', 1, v < 0)];   % negativos entre parênteses
fprintf('\n/* ---- cole no proj2cdig_config.h (gerado pelo proj2cdig_m.m, seção 8) ---- */\n');
fprintf('#define OBS_TS_MS          %d          /* Ts = Td/2 */\n', round(Ts*1000));
fprintf('#define OBS_TS_S           %s\n', fd(round(Ts*1000)/1000));
fprintf('#define OBS_A1             %s\n#define OBS_A2             %s\n', fx(Ad(1,1)), fx(Ad(2,2)));
fprintf('#define OBS_C1             %s\n#define OBS_C2             %s\n', fx(Ad(3,1)), fx(Ad(3,2)));
fprintf('#define OBS_KP             %s\n', fx(Kp));
fprintf('#define OBS_2COS           %s\n', fx(2*cos(w0*Ts)));
for i = 1:4, fprintf('#define OBS_K%d             %s\n', i, fx(K(i))); end
fprintf('#define OBS_KI             %s\n#define OBS_NB             %s\n', fx(Ki), fx(Nb));
for i = 1:6, fprintf('#define OBS_L%d             %s\n', i, fx(Ls(i))); end
for i = 1:7, fprintf('#define OBS_LD%d            %s\n', i, fx(LD(i))); end

%% 9. Matrizes e equações para o relatório (LaTeX)
% Gera outputs/C/proj2cdig_matrizes.tex (vírgula decimal, 4 algarismos significativos) e mostra no
% Command Window. No Overleaf: \input{proj2cdig_matrizes} (precisa do amsmath, que o modelo IFAC já
% carrega). Uma equação por bloco, para caber numa coluna do modelo IFAC; se a A_o não couber,
% envolver em \resizebox{\columnwidth}{!}{$ ... $}.
CASAS   = 4;        % algarismos significativos
VIRGULA = true;     % true = vírgula decimal ({,}); false = ponto
tx  = @(M) mat_tex(M, CASAS, VIRGULA);
lst = @(v) juntar(arrayfun(@(p) mat_tex(p, CASAS, VIRGULA), v(:).', 'UniformOutput', false), ',\; ');
lstc = @(v) juntar(arrayfun(@(p) cplx_tex(p, CASAS, VIRGULA), v(:).', 'UniformOutput', false), ',\; ');
eq  = @(x) {'\begin{equation}'; x; '\end{equation}'};
Tx = [
 {'% Gerado pelo proj2cdig_m.m (seção 9). Não editar à mão: mudou o projeto, rode o .m de novo.'
  ['% T_s = T_d/2 = ' num2str(Ts) ' s; observador com polos ' num2str(OBS_FATOR) 'x os polos-base, oscilador com |z| = ' num2str(OBS_R_OSC) '.']
  ''
  '% ---- Processo discreto (Euler na forma modal, atraso de 2 amostras na saída) ----'}
 eq('x(k+1) = A\,x(k) + B\,\big[u(k) + d(k)\big], \qquad y(k) = C\,x(k)')
 eq(['A = ' tx(Ad)])
 eq(['B = ' tx(Bd.') '^T, \quad C = ' tx(Cd)])
 {''
  '% ---- Controlador: canal I + realimentação de estados (variáveis de desvio) ----'}
 eq('u(k) = N_b\,r(k) + K_i\,x_i(k) - K\,\hat{x}(k) - \hat{d}(k)')
 eq('x_i(k+1) = x_i(k) + r(k) - y(k)')
 eq(['K = ' tx(K)])
 eq(['K_i = ' tx(Ki) ', \quad N_b = ' tx(Nb)])
 {'% Polos: e^{-T_s/T_{p2}} (cancelado por N_b), zero do processo, par complexo (Mp, Tr) e 0'}
 eq(['z = \{' lstc(pz) '\}'])
 eq(['\zeta = ' tx(zeta) ', \quad \omega_n = ' tx(wn) '\ \mathrm{rad/s}'])
 {''
  '% ---- Gerador da perturbação senoidal (forma do professor) ----'}
 eq('s(k+1) = \Phi_s\,s(k), \qquad d(k) = s_1(k), \qquad \Phi_s = \begin{bmatrix} 2\cos(\omega_0 T_s) & -1 \\ 1 & 0 \end{bmatrix}')
 eq(['\Phi_s = ' tx([2*cos(w0*Ts) -1; 1 0]) ', \quad \omega_0 = ' tx(w0) '\ \mathrm{rad/s}'])
 {''
  '% ---- Observador preditor aumentado (só senoide), estado [x1 x2 x3 x4 s1 s2] estimado ----'}
 eq('\hat{\xi}(k+1) = A_o\,\hat{\xi}(k) + B_o\,u(k) + L\big[y(k) - C_o\,\hat{\xi}(k)\big]')
 eq('A_o = \begin{bmatrix} A & B\,\begin{bmatrix} 1 & 0 \end{bmatrix} \\ 0 & \Phi_s \end{bmatrix}, \quad B_o = \begin{bmatrix} B \\ 0 \end{bmatrix}, \quad C_o = \begin{bmatrix} C & 0 \end{bmatrix}')
 {'% A_o numérica (6x6): se não couber na coluna, envolver em \resizebox{\columnwidth}{!}{$ ... $}'}
 eq(['A_o = ' tx(Aos)])
 eq(['L = ' tx(Ls.') '^T'])
 eq(['\mathrm{eig}(A_o - L\,C_o) = \{' lstc(sort(eig(Aos - Ls*Cos), 'descend')) '\}'])
];
fprintf('\n');  fprintf('%s\n', Tx{:});
if ~isfolder(DIR_OUT), mkdir(DIR_OUT); end
arq_tex = fullfile(DIR_OUT, 'proj2cdig_matrizes.tex');
fid = fopen(arq_tex, 'w', 'n', 'UTF-8');
fprintf(fid, '%s\n', Tx{:});  fclose(fid);
fprintf('\nGravado em %s\n', arq_tex);


%% Funções locais (o MATLAB exige que fiquem no fim do script)
function y = filter_ss(A, B, C, u)
% Simula x(k+1) = A x + B u, y = C x a partir de x = 0.
x = zeros(size(A, 1), 1);  y = zeros(1, numel(u));
for k = 1:numel(u), y(k) = C*x; x = A*x + B*u(k); end
end

function w = tri_w0(t, w0)
% Triangular de amplitude 1 e período 2π/w0, começando em 0 e subindo (como o cooler em "wt").
ph = mod(t*w0/(2*pi), 1);
w = (ph < 0.25).*(4*ph) + (ph >= 0.25 & ph < 0.75).*(2 - 4*ph) + (ph >= 0.75).*(4*ph - 4);
end

function [Ka, Nb, pz] = projeta_controlador(Aa, Ba, Ts, z_nb, zz, zeta, wn)
s  = -zeta*wn + 1i*wn*sqrt(1 - zeta^2);
pz = [z_nb, zz, exp(s*Ts), exp(conj(s)*Ts), 0];
Ka = real(acker(Aa, Ba, pz));
Nb = -Ka(5)/(1 - z_nb);                   % Ki = −Ka(5)
end

function c = erro_spec(v, Aa, Ba, Cd, Ts, z_nb, zz, MP, TR)
if v(1) <= 0.05 || v(1) >= 0.99 || v(2) <= 0, c = 1e6; return; end
[Ka, Nb] = projeta_controlador(Aa, Ba, Ts, z_nb, zz, v(1), v(2));
[t, y] = resp_degrau(Aa - Ba*Ka, Ba*Nb + [0; 0; 0; 0; 1], [Cd 0], Ts, 400);
[tr, mp] = metricas_degrau(t, y, 0, 1);
c = ((tr - TR)/TR)^2 + ((mp - MP)/MP)^2;
end

function [t, y] = resp_degrau(A, B, C, Ts, n)
x = zeros(size(A, 1), 1);  y = zeros(n, 1);
for k = 1:n, y(k) = C*x; x = A*x + B; end
t = (0:n-1)'*Ts;
end

function [tr, mp, ts] = metricas_degrau(t, y, y0, yf)
% tr 10–90 % (interpolado), Mp [%] e ts 2 % de um degrau de y0 para yf.
yn = (y(:) - y0)/(yf - y0);  t = t(:);
i10 = find(yn >= 0.1, 1);  i90 = find(yn >= 0.9, 1);
cruz = @(i, nv) t(max(i-1,1)) + (nv - yn(max(i-1,1)))/(yn(i) - yn(max(i-1,1)) + eps)*(t(i) - t(max(i-1,1)));
if isempty(i10) || isempty(i90), tr = NaN; else, tr = cruz(i90, 0.9) - cruz(i10, 0.1); end
mp = max(0, max(yn) - 1)*100;
fora = find(abs(yn - 1) > 0.02, 1, 'last');
if isempty(fora), ts = 0; elseif fora >= numel(t), ts = NaN; else, ts = t(fora + 1) - t(1); end
end

function [Ao, Bo, Co, L, Dp, po] = projeta_observador(A, B, C, Ts, w0, fator, Tp1, Tp2, Tz, sp, degrau, r_osc)
Phs = [2*cos(w0*Ts) -1; 1 0];
if degrau
    Phg = blkdiag(1, Phs);  Cg = [1 1 0];  extra = -1.5/Tp1;
else
    Phg = Phs;  Cg = [1 0];  extra = [];
end
ng = size(Phg, 1);
Ao = [A B*Cg; zeros(ng, 4) Phg];
Bo = [B; zeros(ng, 1)];
Co = [C zeros(1, ng)];
if nargin < 12 || isempty(r_osc)
    po = exp(fator*[-1/Tp2, -1/Tz, -1/Tp1, sp, conj(sp), -abs(real(sp)), extra]*Ts);   % regra do professor
else
    po = [exp(fator*[-1/Tp2, -1/Tz, -1/Tp1, -abs(real(sp)), extra]*Ts), r_osc*exp(1j*w0*Ts*[1 -1])];
end
L  = real(acker(Ao', Co', po))';
Dp = [zeros(1, 4) Cg];                    % d̂(k) = Dp·ξ̂(k)
end

function L = sim_obs(D, bm, refq, pert, ruido, T_FIM, ganho_real)
% Ensaio simulado como no firmware: planta contínua (passo Ts/nf, atraso Td, ganho real = ganho_real·Kp)
% e controlador discreto com os dois observadores rodando juntos; bm = comando b (0, 1 ou 2).
% Saída L = [t, Tp, r, u aplicado, d̂, perturbação], uma linha por amostra.
Am = (D.Tz - D.Tp1)/(D.Tp2 - D.Tp1);  Bm = 1 - Am;
Ap = [-1/D.Tp1 0; 0 -1/D.Tp2];  Bp = ganho_real*D.Kp*[1; 1];  Cp = [Am/D.Tp1 Bm/D.Tp2];
dt = D.Ts/D.nf;
sysf = c2d(ss(Ap, Bp, eye(2), 0), dt, 'zoh');  Phf = sysf.A;  Gmf = sysf.B;
nd = round(D.Td/dt);
x  = -Ap\Bp*D.u0;                     % processo em equilíbrio com u0 (com o ganho real)
y0 = Cp*x;                            % desvio zero na partida, como no firmware
xs = zeros(size(D.Aos, 1), 1);  xd = zeros(size(D.AoD, 1), 1);  xi = 0;  ud = 0;
buf = zeros(1, nd + 1);               % desvio de u em trânsito no atraso (Td = nd passos)
nk = floor(T_FIM/D.Ts);
L = nan(nk, 6);
for k = 0:nk-1
    t = k*D.Ts;
    y = Cp*x - y0;
    if numel(ruido) > 1, y = y + ruido(min(k+1, numel(ruido))); end
    r = refq(t) - D.Ta - D.y0;
    e = r - y;
    if bm == 2, xh = xd; dh = D.DpD*xd; else, xh = xs; dh = D.Dps*xs; end
    dc = (bm > 0)*dh;
    uu = D.u0 + D.Nb*r + D.Ki*xi - D.K*xh(1:4) - dc;
    if ~((uu > D.umax && e > 0) || (uu < D.umin && e < 0)), xi = xi + e; end
    ua = min(max(uu, D.umin), D.umax);  ud = ua - D.u0;
    xs = D.Aos*xs + D.Bos*ud + D.Ls*(y - D.Cos*xs);
    xd = D.AoD*xd + D.BoD*ud + D.LD*(y - D.CoD*xd);
    L(k+1,:) = [t, y + D.Ta + D.y0, refq(t), ua, dh, pert(t)];
    for j = 1:D.nf
        buf = [buf(2:end) ud];
        x = Phf*x + Gmf*(D.u0 + buf(1) + pert(t + (j-1)*dt)/ganho_real);  % W em °C de regime
    end
end
end

function m = metricas_ensaio(L, PO, Ts, umin, umax)
% Métricas do roteiro (passo 8): tr, Mp, ts no degrau de 2800 s, medidos até 3000 s sobre Tp
% filtrado (média de 3 amostras); ISE de 2100 a 3000 s; mais o resíduo da triangular (janelas
% 2100–2400 e 2500–2800 s, sem troca de referência), a queda/repique no degrau de W (1000–1195 s)
% e o tempo saturado.
t = L(:,1); y = L(:,2); r = L(:,3); u = L(:,4); yf = movmean(y, 3); e = yf - r;
j = t >= 2800 & t < 3000;
[m.tr, m.Mp, m.ts] = metricas_degrau(t(j), yf(j), PO - 5, PO + 5);
ji = t >= 2100 & t < 3000;
m.ISE = sum((r(ji) - y(ji)).^2)*Ts;
m.tri = 0;
for a0 = [2100 2500]
    js = t >= a0 & t < a0 + 300;
    m.tri = max(m.tri, (max(e(js)) - min(e(js)))/2);
end
jw = t >= 1000 & t < 1195;
m.queda = min(y(jw) - r(jw));  m.repique = max(y(jw) - r(jw));
m.sat = sum(u >= umax | u <= umin)*Ts;
end

function s = mat_tex(M, n, virgula)
% Matriz (ou escalar) em LaTeX: bmatrix, n algarismos significativos, vírgula decimal opcional.
if isscalar(M), s = num_tex(M, n, virgula); return; end
linhas = cell(size(M, 1), 1);
for i = 1:size(M, 1)
    linhas{i} = juntar(arrayfun(@(v) num_tex(v, n, virgula), M(i,:), 'UniformOutput', false), ' & ');
end
s = ['\begin{bmatrix} ' juntar(linhas, ' \\ ') ' \end{bmatrix}'];
end

function s = cplx_tex(v, n, virgula)
% Número possivelmente complexo em LaTeX (a ± jb).
if abs(imag(v)) < 1e-9, s = num_tex(real(v), n, virgula); return; end
sinal = '+';  if imag(v) < 0, sinal = '-'; end
s = [num_tex(real(v), n, virgula) ' ' sinal ' j' num_tex(abs(imag(v)), n, virgula)];
end

function s = juntar(c, sep)
% Como strjoin, mas sem interpretar barras invertidas no separador (o strjoin transforma '\\' em '\').
s = c{1};
for i = 2:numel(c), s = [s sep c{i}]; end %#ok<AGROW>
end

function s = num_tex(v, n, virgula)
if abs(v) < 1e-12, s = '0'; return; end
s = sprintf(['%.' num2str(n) 'g'], v);
k = strfind(s, 'e');
if ~isempty(k)                                  % 1.234e-05 → 1.234 \cdot 10^{-5}
    s = [s(1:k-1) ' \cdot 10^{' num2str(str2double(s(k+1:end))) '}'];
end
if virgula, s = strrep(s, '.', '{,}'); end
end
