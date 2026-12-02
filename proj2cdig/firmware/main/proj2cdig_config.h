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
#define PIN_PWM_HEATER     25     /* D25 → transistor do aquecedor   <<< CONFIRA ONDE ESTÁ LIGADO */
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
/* Grupo 2: P.O. 50 °C, w0 0,065 rad/s (período 96,7 s). Prj1: Mp 10 %, tp 25 s. Prj2: 1ª ordem, Tr 30 s. */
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
#define COOLER_OFFSET      910    /* senoide/triangular = COOLER_OFFSET ± COOLER_AMP */
#define COOLER_AMP         110    /* 800..1020 */
#define COOLER_CONST       900    /* perturbação constante: ΔTp ≈ −5,6 °C, ~2550 contagens de u */

/* ---------------- Identificação (PRBS) ---------------- */
#define PRBS_DEFAULT_U0    10200  /* u0 medido na Etapa F (20/10, sem isopor): Tp ≈ 49,8 °C (15,6 % de duty) */
#define PRBS_DEFAULT_DU    2100   /* ±5 °C em regime (ganho local ~0,0025); coleta de 20–21/10: 45,9–56,1 °C */
#define PRBS_DEFAULT_BIT_S 60     /* duração de cada nível; LFSR de 9 bits → 2^9-1 = 511 bits = 8,5 h */
#define PRBS_DEFAULT_T_AQUEC_S 2000 /* tempo em u0 antes do PRBS, para sair do ambiente e
                                       estabilizar no P.O. (= transit = 2000 do script do professor) */

/* ---------------- Controlador PI discreto ---------------- */
/* C(z) = PI_K * (z - PI_Z0) / (z - 1), período CTRL_TS_MS. Projeto do proj1cdig_m.m (21/10/2026)
 * sobre o modelo identificado sem isopor (Tp − Ta): Kp = 0,00320 °C/cont, Tz = 821,9 s,
 * Tp1 = 1553,9 s, Tp2 = 34,46 s, Td = 5,257 s (fit 86 %). LGR discreto (ZOH, atraso de 2 amostras)
 * + refino: Mp = 10,1 %, tp = 23,7 s em simulação. */
#define CTRL_TS_MS         2743   /* Ts = Td/2 */
#define PI_K               1854.8462f /* contagens/°C */
#define PI_Z0              0.92680f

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
/* Prj2 — modo OBS (comandos n, b, f). Valores impressos pela seção 10 do   */
/* proj2cdig_m.m (projeto discreto da seção 9): ao mudar o projeto, copie    */
/* de lá as linhas OBS_* e regrave.                                         */
/* ======================================================================= */
/* Modelo (PRBS de 12/11/2026, y = Tp − Ta): Kp = 0,00220058 °C/cont, Tz = 321,05 s,
 * Tp1 = 441,96 s, Tp2 = 32,77 s, Td = 5,486 s. Forma modal, ZOH com Ts = Td (atraso = 1 amostra).
 * Polos do controlador em z: e^(p1·Ts) (cancelado por NB), zero da planta (cancela), e^(3·p1·Ts), 0
 * (p1 = −2,2/(3·Tr), Tr = 30 s). Observadores: 16 × os polos do processo, mapeados por e^(s·Ts)
 * (o script do professor usa 12; 16 saiu do refino do passo 5, ver a tabela da seção 9 e o plano, 4.8).
 * Simulação (seção 9): Tr ≈ 27,4 s e Mp = 0 no degrau de 2 °C; senoide em w0 rejeitada; degrau do
 * cooler: queda −1,6 °C e repique +1,5 °C com b 2, −2,4/+1,0 com b 1, −1,7/+0,5 com b 0. */
#define OBS_TS_MS          5486          /* Ts = Td */
#define OBS_TS_S           5.486f
/* planta discreta: x(k+1) = diag(PHI1, PHI2)·x(k) + [GAM1; GAM2]·(u(k−1) + d(k)),  y = C1·x1 + C2·x2 */
#define OBS_PHI1           0.98766373f
#define OBS_PHI2           0.84585055f
#define OBS_GAM1           0.011997761f
#define OBS_GAM2           0.011115953f
#define OBS_C1             0.00066859308f
#define OBS_C2             0.021499091f
/* gerador da senoide em w0, discretizado exatamente: s(k+1) = PHIS·s(k), d = s1 */
#define OBS_PHIS11         0.93709264f
#define OBS_PHIS12         5.3704736f
#define OBS_PHIS21         (-0.022690251f)
#define OBS_PHIS22         0.93709264f
/* controle: u = u0 + NB·r + KI·xi − K1·x̂1 − K2·x̂2 − KZ·zv − d̂(k+1),   xi(k+1) = xi + Ts·(r − y) */
#define OBS_K1             1.300549f
#define OBS_K2             25.894272f
#define OBS_KZ             0.30717973f
#define OBS_KI             30.676304f
#define OBS_NB             1340.9649f
/* observador preditor só senoide (b 1), estado [x1 x2 s1 s2], d = s1 */
#define OBS_L1             402.01451f
#define OBS_L2             42.357245f
#define OBS_L3             1015.7859f
#define OBS_L4             (-75.184989f)
/* observador preditor degrau + senoide (b 2), estado [x1 x2 s0 s1 s2], d = s0 + s1, s0(k+1) = s0(k).
 * O modo constante evita que o degrau do cooler seja tomado por início de senoide (plano, seção 4.8). */
#define OBS_LD1            (-3183.5892f)
#define OBS_LD2            162.24317f
#define OBS_LD3            1862.2822f
#define OBS_LD4            1502.3893f
#define OBS_LD5            (-35.415113f)

#define OBS_MODO_PADRAO    2             /* b ao ligar a placa: 0 desligado, 1 só senoide, 2 degrau + senoide */

/* ---------------- Ensaio da Fig. 4 do roteiro Prj2 — comando "f" ----------------
 * Referência em onda quadrada P.O. − AMPL / P.O. + AMPL (começa embaixo), meio período 400 s.
 * Cooler: desligado até T_CONST1, constante (COOLER_CONST) até T_SIN, senoide (COOLER_OFFSET ±
 * COOLER_AMP, w0) até T_CONST2, constante até T_FIM. */
#define ENSAIO2_AMPL_C         5.0f
#define ENSAIO2_MEIO_PERIODO_S 400
#define ENSAIO2_T_CONST1_S     1000
#define ENSAIO2_T_SIN_S        1800
#define ENSAIO2_T_CONST2_S     3000
#define ENSAIO2_T_FIM_S        3600
