/*
 * proj2cdig_config.h — tudo o que muda de grupo para grupo ou depois de cada etapa.
 * Prj2CDig · ENE0167 Controle Digital · UnB
 * Igual ao proj1cdig_config.h (modos e comandos do Prj1 continuam valendo), mais:
 *   - Fase 0: faixa do cooler (COOLER_*) e o nível constante COOLER_CONST;
 *   - Fase 3: modo OBS (realimentação de estados + canal PI + observador da senoide), seção no fim.
 *
 * Unidade do atuador: CONTAGENS do PWM de 16 bits do aquecedor (0..65535 = 0..12 V médio),
 * como pede o roteiro atualizado (passo 2: "PRBS implementado via PWM 16 bits").
 * Kp identificado (21/10/2026, sem isopor): parte rápida Kp·Tz/Tp1 ≈ 0,0017 °C/contagem; PI ≈ 2000 contagens/°C.
 * O cooler continua em 10 bits (0..1023): ele é perturbação, não precisa de resolução.
 */
#pragma once
#include "hal/adc_types.h"

/* ---------------- Pinos (ESP32-WROOM-32 DevKit, os "Dxx" da placa) ---------------- */
#define PIN_ADC_TP         35     /* D35 = ADC1_CH7: LM35 do processo (colado nos resistores) */
#define PIN_ADC_TA         34     /* D34 = ADC1_CH6: LM35 do ambiente */
#define PIN_PWM_HEATER     25     /* D25 → MOSFET IRLZ44N do aquecedor (desde 05/12) */
#define PIN_PWM_COOLER     26     /* D26 → transistor do cooler */
/* Não use para PWM: 34–39 (só entrada), 6–11 (flash), 0/2/5/12/15 (definem o boot), 1/3 (USB-serial). */

/* ---------------- ADC interno ---------------- */
#define ADC_ATENUACAO       ADC_ATTEN_DB_2_5  /* faixa útil ~100–1250 mV = 10–125 °C (0 dB iria só até ~95 °C) */
#define ADC_JANELA_MS       400    /* média de 400 ms por amostra: cancela 50 e 60 Hz */
#define ADC_LEITURAS_POR_MS 4      /* × 2 canais → ~1600 leituras de cada sensor por amostra */

/* Calibração de dois pontos (preencher na Fase 0, passo 0.6):
 *   T = CAL_GAIN * (V_mV / 10) + CAL_OFFSET   [°C]
 * Deixe 1.0 / 0.0 até calibrar. */
#define CAL_TP_GAIN        1.0f
#define CAL_TP_OFFSET      0.0f
#define CAL_TA_GAIN        1.0f
#define CAL_TA_OFFSET      0.0f

/* ---------------- Atuadores ---------------- */
#define HEATER_BITS        16     /* aquecedor: 16 bits exige f <= 80 MHz / 65536 = 1,22 kHz */
#define HEATER_FULL        65535
#define HEATER_FREQ_HZ     1000
#define PWM_BITS           10     /* cooler */
#define PWM_FULL           1023
#define COOLER_FREQ_HZ     25000

/* Limite do aquecedor. 3 × 150 Ω em paralelo a 12 V: 0,96 W em cada resistor a 100 %.
 * Ensaios de 21/10: U_MAX dentro da "janela" do anti-windup:
 *   - acima do u de regime no pior caso (60 °C com o cooler em 680: ~18000–19000; com 17000
 *     o ensaio parou em 55,9 °C), para a referência ser alcançável;
 *   - abaixo do u de pico que o PI pede no degrau de 10 °C (~30000–32000), para saturar nos
 *     transitórios e o efeito do anti-windup aparecer (com 34000 nunca saturava).
 * 21000 = 32 % de duty = 0,31 W por resistor (1,23 × a potência nominal de 1/4 W).
 * Este é o "Sat" REAL da bancada: use o MESMO valor em Sat no MATLAB/Simulink. */
#define U_MAX              21000  /* 32,0 % de 65535 */
#define U_MIN              0

/* Segurança: desliga o aquecedor se Tp passar disto. */
#define T_TRIP_C           95.0f

/* ---------------- Grupo (tabela do roteiro, §1) ---------------- */
/* Grupo 2: P.O. 50 °C, w0 0,065 rad/s (período 96,7 s). Prj1: Mp 10 %, tp 25 s. Prj2: Mp 10 %, Tr 25 s, ts < 100 s. */
#define GROUP_PO_C         50.0f
#define GROUP_W0_RAD_S     0.065f

/* ---------------- Perturbação (cooler) ---------------- */
/* Escala 0..1023 (10 bits). Fase 0 (coleta de 29/11/2026, u = 10200, Ta ≈ 30 °C, malha aberta):
 *     wc      700    800    900    1000   1023
 *     ΔTp    −1,1   −4,5   −5,6   −12,4  −12,6 °C   (em regime)
 *     t63    ~180   ~220   ~190    ~60    ~60 s    (700–900: ~1 min até o motor ganhar rotação)
 * A senoide (período 97 s) precisa da região rápida, perto do topo: 800..1023 (estimativa ±0,3 a
 * 1 °C em malha aberta). CONFIRMAR com "ws" em malha aberta; ajustar sem regravar com
 * "wp <off> <amp> [cte]" e depois copiar os valores finais para cá. */
#define COOLER_OFFSET      850    /* triangular/senoide = COOLER_OFFSET ± COOLER_AMP */
#define COOLER_AMP         100    /* 750..950 (03/12/2026). A faixa 577..1023 dava harmônicas fortes
                                     (cooler não linear) e ±1,0 °C de resíduo com o observador */
#define COOLER_CONST       900    /* perturbação constante: ΔTp ≈ −5,6 °C, ~2550 contagens de u */

/* ---------------- Identificação (PRBS) ---------------- */
#define PRBS_DEFAULT_U0    6300  /* u0 medido na Etapa F (20/10, sem isopor): Tp ≈ 49,8 °C (15,6 % de duty) */
#define PRBS_DEFAULT_DU    2000   /* ±5 °C em regime (ganho local ~0,0025); coleta de 20–21/10: 45,9–56,1 °C */
#define PRBS_DEFAULT_BIT_S 60     /* duração de cada nível; LFSR de 9 bits → 2^9-1 = 511 bits = 8,5 h */
#define PRBS_DEFAULT_T_AQUEC_S 2000 /* tempo em u0 antes do PRBS, para sair do ambiente e
                                       estabilizar no P.O. (= transit = 2000 do script do professor) */

/* ---------------- Controlador PI discreto ---------------- */
/* C(z) = PI_K * (z - PI_Z0) / (z - 1), período CTRL_TS_MS. Projeto do proj1cdig_m.m (21/10/2026)
 * sobre o modelo identificado sem isopor (Tp − Ta): Kp = 0,00320 °C/cont, Tz = 821,9 s,
 * Tp1 = 1553,9 s, Tp2 = 34,46 s, Td = 5,257 s (fit 86 %). LGR discreto (ZOH, atraso de 2 amostras)
 * + refino: Mp = 10,1 %, tp = 23,7 s em simulação. */
#define CTRL_TS_MS         1387   /* Ts = Td/2 */
#define PI_K               1273.8773f /* contagens/°C */
#define PI_Z0              0.92773f

/* ---------------- Ensaio do roteiro (passo 8, Figura 5) — comando "e" ----------------
 * Referência em onda quadrada entre P.O. e P.O. + ENSAIO_AMPL_C, meio período ENSAIO_MEIO_PERIODO_S.
 * Cooler: desligado até T_CONST1, constante (máximo da senoide) até T_TRI, triangular até
 * T_CONST2, constante até T_FIM. ISE = soma de e²·Ts entre ISE_T0 e ISE_T1 (roteiro: 2100–3000 s). */
#define ENSAIO_AMPL_C          10.0f
#define ENSAIO_MEIO_PERIODO_S  400
#define ENSAIO_T_CONST1_S      1000
#define ENSAIO_T_TRI_S         1800
#define ENSAIO_T_CONST2_S      2600
#define ENSAIO_T_FIM_S         3600
#define ISE_T0_S               2100
#define ISE_T1_S               3000

/* ======================================================================= */
/* Prj2 — modo OBS (comandos n, b, f). Valores impressos pela seção 8 do    */
/* proj2cdig_m.m (projeto das seções 3 e 4): ao mudar o projeto, copie de    */
/* lá as linhas OBS_* e regrave.                                            */
/* ======================================================================= */
/* Roteiro novo (dez/2026): Ts = Td/2, resposta de 2ª ordem (grupo 2: Mp 10 %, Tr 25 s, ts < 100 s),
 * atenuação da perturbação triangular < 0,3 °C. Estrutura do Prj2CDig.slx do professor: modelo modal
 * do PRBS de 05/12/2026, bancada com MOSFET IRLZ44N e pasta térmica (Kp 0,0031400 °C/cont,
 * Tz 168,85 s, Tp1 218,53 s, Tp2 27,80 s, Td 2,674 s; partição 70/30, fit 95,2 %), discretizado por
 * Euler, atraso de 2 amostras na saída (estados x3 e x4).
 * Polos do controlador em z: e^(−Ts/Tp2) = 0,9530 (cancelado por NB), 1 − Ts/Tz = 0,9921 (sobre o zero),
 * par complexo 0,9407 ± j0,0745 (ζ 0,5913, ωn 0,07332 rad/s → Mp 10 %, Tr 25 s no Y/R discreto) e 0.
 * Observador: regra do professor com fator 14 (OBS_FATOR = 14 e OBS_R_OSC = [] no .m): |z| 0,510,
 * 0,895, 0,918 e 0,444 (três polos), par do oscilador em 0,1988 ± j0,3972.
 * Ensaio de 1 h na bancada (06/12, b 1): tr 26,1 s, Mp 10,3 %, resíduo da triangular ±0,30 °C. */
#define OBS_TS_MS          1337          /* Ts = Td/2 */
#define OBS_TS_S           1.337f
/* modelo discreto: x1' = A1 x1 + KP (u + d), x2' = A2 x2 + KP (u + d), x3' = C1 x1 + C2 x2, x4' = x3, y = x4 */
#define OBS_A1             0.99388186f
#define OBS_A2             0.95190748f
#define OBS_C1             0.0015937057f
#define OBS_C2             0.035564975f
#define OBS_KP             0.0031399793f
/* gerador da senoide (forma do professor): s1' = 2cos(w0 Ts) s1 − s2, s2' = s1 */
#define OBS_2COS           1.9924523f
/* controle: u = u0 + NB r + KI xi − (K1 x̂1 + K2 x̂2 + K3 x̂3 + K4 x̂4) − d̂,  xi(k+1) = xi + r − y */
#define OBS_K1             (-11.48228f)
#define OBS_K2             (-269.0318f)
#define OBS_K3             7277.735f
#define OBS_K4             3.6485211f
#define OBS_KI             3.6485211f
#define OBS_NB             77.703507f
/* observador só senoide (b 1): estado [x1 x2 x3 x4 s1 s2], d = s1 */
#define OBS_L1             3007.7154f
#define OBS_L2             (-89.892156f)
#define OBS_L3             1.2987096f
#define OBS_L4             0.77345868f
#define OBS_L5             1971.0234f
#define OBS_L6             1671.3811f
/* observador degrau + senoide (b 2, extra): estado [x1 x2 x3 x4 s0 s1 s2], d = s0 + s1, s0' = s0 */
#define OBS_LD1            (-42074.702f)
#define OBS_LD2            1940.7156f
#define OBS_LD3            1.5125351f
#define OBS_LD4            0.89402842f
#define OBS_LD5            32436.052f
#define OBS_LD6            (-2815.5564f)
#define OBS_LD7            (-3316.7167f)

#define OBS_MODO_PADRAO    1             /* b ao ligar a placa: 0 desligado, 1 só senoide, 2 degrau + senoide */

/* ---------------- Ensaio da Fig. 4 do roteiro Prj2 — comando "f" ----------------
 * Referência em onda quadrada P.O. − AMPL / P.O. + AMPL (começa embaixo), meio período 400 s.
 * Cooler: desligado até T_CONST1, constante (COOLER_CONST) até T_PER, perturbação periódica
 * (ENSAIO2_W_PERIODICA, COOLER_OFFSET ± COOLER_AMP, w0) até T_CONST2, constante até T_FIM.
 * Métricas (passo 8 do roteiro): tr, Mp, ts no degrau de E2_T_DEGRAU_S (45 → 55 °C), medidos até
 * E2_T_MED_FIM_S; ISE de E2_ISE_T0_S a E2_ISE_T1_S. */
#define ENSAIO2_AMPL_C         5.0f
#define ENSAIO2_MEIO_PERIODO_S 400
#define ENSAIO2_T_CONST1_S     1000
#define ENSAIO2_T_PER_S        1800
#define ENSAIO2_T_CONST2_S     3000
#define ENSAIO2_T_FIM_S        3600
#define ENSAIO2_W_PERIODICA    W_TRI     /* triangular (roteiro novo); W_SIN para senoide */
#define E2_T_DEGRAU_S          2800
#define E2_T_MED_FIM_S         3000
#define E2_ISE_T0_S            2100
#define E2_ISE_T1_S            3000
