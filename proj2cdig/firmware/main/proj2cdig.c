/*
 * proj2cdig.c — firmware do Prj2CDig (PI anti-windup com observador de perturbações senoidais)
 * ENE0167 Controle Digital · UnB · ESP32-WROOM-32 (ADC interno) + 2x LM35 + transistores
 *
 * Cópia do firmware do Prj1 (proj1cdig/firmware), com todos os modos e comandos dele, mais:
 *   Fase 0: faixa do cooler ajustável em tempo real (comando "wp");
 *   Fase 3: modo OBS = realimentação de estados + canal I anti-windup + observador preditor de
 *           perturbação (comandos n, b, f), na estrutura do Prj2CDig.slx do professor (Ts = Td/2,
 *           atraso na saída). Dois observadores rodam juntos: só senoide (b 1, padrão, o do roteiro)
 *           e degrau + senoide (b 2, extra). Projeto: proj2cdig_m.m, seções 3, 4 e 8.
 *
 * Um único firmware para todas as fases. O modo é escolhido por comando no serial
 * (115200 8N1, uma linha por comando). Digite "h" para ver a lista.
 *
 * Saída: linhas CSV começando com "D," — lidas pelo proj2cdig_logger.py.
 *   D,t_s,k,modo,u,w,tp,ta,ref,aw,dhat,obs
 *     t_s  tempo desde o boot [s]         k    índice da amostra no modo atual
 *     modo IDLE|SENS|OPEN|PRBS|CTRL|OBS   u    aquecedor [contagens 0..65535, limite U_MAX]
 *     w    cooler [contagens]             tp,ta temperaturas [°C]
 *     ref  referência [°C] (CTRL e OBS)   aw   anti-windup 1/0
 *     dhat perturbação estimada d̂(k+1) [contagens de u; negativa = resfria] (só OBS)
 *     obs  observador em uso: 0 desligado, 1 só senoide, 2 degrau + senoide (só OBS)
 * Linhas que começam com "#" são mensagens.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_random.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "proj2cdig_config.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ======================================================================= */
/* Estado compartilhado (protegido por g_mtx)                              */
/* ======================================================================= */
typedef enum { M_IDLE, M_SENS, M_OPEN, M_PRBS, M_CTRL, M_OBS } mode_t_;
static const char *MODE_NAME[] = { "IDLE", "SENS", "OPEN", "PRBS", "CTRL", "OBS" };

typedef enum { W_OFF, W_CONST, W_SIN, W_TRI } wmode_t_;

static struct {
    mode_t_  mode;
    bool     restart;      /* comando novo: reinicia contadores do modo */
    int      u_open;       /* OPEN: duty fixo */
    int      prbs_u0, prbs_du, prbs_duracao_bit_s, prbs_tempo_aquecimento_s;
    float    ref;          /* CTRL e OBS */
    bool     aw;           /* anti-windup ligado */
    int      obs_modo;     /* OBS: 0 sem compensação, 1 só senoide, 2 degrau + senoide (comando b) */
    float    K, z0;        /* PI */
    wmode_t_ wmode;
    int      w_const;
    int      w_off, w_amp; /* senoide/triangular = w_off ± w_amp (comando wp) */
    int      w_pert;       /* nível da perturbação constante do ensaio "e" */
    int64_t  w_t0_us;      /* início da perturbação periódica */
    bool     ensaio;       /* ensaio do roteiro em andamento: comando e (em CTRL) ou f (em OBS) */
    float    e_lo, e_hi;   /* níveis da onda quadrada de referência */
    int      e_meio;       /* meio período da onda quadrada [s] */
} g = {
    .mode = M_IDLE, .restart = true,
    .prbs_u0 = PRBS_DEFAULT_U0, .prbs_du = PRBS_DEFAULT_DU,
    .prbs_duracao_bit_s = PRBS_DEFAULT_BIT_S, .prbs_tempo_aquecimento_s = PRBS_DEFAULT_T_AQUEC_S,
    .ref = GROUP_PO_C, .aw = true, .obs_modo = OBS_MODO_PADRAO, .K = PI_K, .z0 = PI_Z0,
    .wmode = W_OFF, .e_meio = ENSAIO_MEIO_PERIODO_S,
    .w_off = COOLER_OFFSET, .w_amp = COOLER_AMP, .w_pert = COOLER_CONST,
};
static SemaphoreHandle_t g_mtx;
#define LOCK()   xSemaphoreTake(g_mtx, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(g_mtx)

static volatile int g_w_now = 0;   /* duty atual do cooler, para o log */
static const char *OBS_NOME[] = { "desligado", "so senoide", "degrau + senoide" };

/* ======================================================================= */
/* PWM                                                                     */
/* ======================================================================= */
static void pwm_init(void)
{
    ledc_timer_config_t th = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .timer_num = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_16_BIT, .freq_hz = HEATER_FREQ_HZ,   /* aquecedor: 16 bits */
        .clk_cfg = LEDC_AUTO_CLK };
    ESP_ERROR_CHECK(ledc_timer_config(&th));
    ledc_timer_config_t tc = th;
    tc.timer_num = LEDC_TIMER_1; tc.freq_hz = COOLER_FREQ_HZ;
    tc.duty_resolution = LEDC_TIMER_10_BIT;                                  /* cooler: 10 bits a 25 kHz */
    ESP_ERROR_CHECK(ledc_timer_config(&tc));

    ledc_channel_config_t ch = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0, .intr_type = LEDC_INTR_DISABLE,
        .gpio_num = PIN_PWM_HEATER, .duty = 0, .hpoint = 0 };
    ESP_ERROR_CHECK(ledc_channel_config(&ch));
    ch.channel = LEDC_CHANNEL_1; ch.timer_sel = LEDC_TIMER_1; ch.gpio_num = PIN_PWM_COOLER;
    ESP_ERROR_CHECK(ledc_channel_config(&ch));
}

static int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

static void heater_set(int u)
{
    u = clampi(u, U_MIN, U_MAX);              /* limite físico, sempre */
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, u);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

static void cooler_set(int w)
{
    w = clampi(w, 0, PWM_FULL);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, w);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
    g_w_now = w;
}

/* ======================================================================= */
/* ADC interno da ESP32 (ADC1: continua funcionando com o WiFi ligado)      */
/* ======================================================================= */
/* O "filtro" da bancada (75 Ω + 1 µF) é o damper da Fig. 13 do datasheet do LM35: protege o
 * sensor contra a capacitância do fio, mas quase não filtra (canto em ~2 kHz). A filtragem é
 * digital: cada amostra é a média de ADC_JANELA_MS ms de leituras. 400 ms contém um número
 * inteiro de ciclos de 50 e de 60 Hz, que se cancelam na média; e a fase de cada rajada é
 * sorteada para o PWM do aquecedor não ficar "congelado" sempre no mesmo ponto.            */
static adc_oneshot_unit_handle_t s_adc;
static adc_channel_t s_ch_tp, s_ch_ta;
static float s_mv_a = 1250.0f / 4095.0f, s_mv_b = 0.0f;   /* mV = a·raw + b */
static bool s_adc_ok = false;
static const float s_cal[4] = { CAL_TP_GAIN, CAL_TP_OFFSET, CAL_TA_GAIN, CAL_TA_OFFSET };
static esp_err_t adc_init(void)
{
    adc_unit_t u1, u2;
    esp_err_t e = adc_oneshot_io_to_channel(PIN_ADC_TP, &u1, &s_ch_tp);
    if (e == ESP_OK) e = adc_oneshot_io_to_channel(PIN_ADC_TA, &u2, &s_ch_ta);
    if (e != ESP_OK) return e;
    if (u1 != ADC_UNIT_1 || u2 != ADC_UNIT_1) return ESP_ERR_INVALID_ARG;   /* ADC2 conflita com WiFi */
    adc_oneshot_unit_init_cfg_t uc = { .unit_id = ADC_UNIT_1, .ulp_mode = ADC_ULP_MODE_DISABLE };
    if ((e = adc_oneshot_new_unit(&uc, &s_adc)) != ESP_OK) return e;
    adc_oneshot_chan_cfg_t cc = { .atten = ADC_ATENUACAO, .bitwidth = ADC_BITWIDTH_12 };
    if ((e = adc_oneshot_config_channel(s_adc, s_ch_tp, &cc)) != ESP_OK) return e;
    if ((e = adc_oneshot_config_channel(s_adc, s_ch_ta, &cc)) != ESP_OK) return e;

    /* Calibração de fábrica (eFuse), que no ESP32 é uma reta: extraímos a e b para aplicar
     * na MÉDIA em ponto flutuante, sem perder a resolução que a média ganhou. */
    bool fabrica = false;
#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_line_fitting_config_t lc = {
        .unit_id = ADC_UNIT_1, .atten = ADC_ATENUACAO, .bitwidth = ADC_BITWIDTH_12,
#if CONFIG_IDF_TARGET_ESP32
        .default_vref = 1100,
#endif
    };
    adc_cali_handle_t cal = NULL;
    if (adc_cali_create_scheme_line_fitting(&lc, &cal) == ESP_OK) {
        int v0 = 0, v1 = 0;
        adc_cali_raw_to_voltage(cal, 500, &v0);
        adc_cali_raw_to_voltage(cal, 3500, &v1);
        s_mv_a = (v1 - v0) / 3000.0f;
        s_mv_b = v0 - s_mv_a * 500.0f;
        adc_cali_delete_scheme_line_fitting(cal);
        fabrica = true;
    }
#endif
    if (fabrica) printf("#ADC calibracao de fabrica: mV = %.5f*raw %+.2f\n", s_mv_a, s_mv_b);
    else         printf("#ADC sem calibracao de fabrica: reta nominal (a calibracao de 2 pontos corrige)\n");
    s_adc_ok = true;
    return ESP_OK;
}

static void read_temps(float *tp, float *ta)
{
    int64_t sp = 0, sa = 0;
    int np = 0, na = 0;
    if (s_adc_ok) {
        TickType_t t = xTaskGetTickCount();
        for (int i = 0; i < ADC_JANELA_MS; i++) {
            esp_rom_delay_us(esp_random() % 850);          /* fase sorteada ao longo do período de 1 ms do PWM de 1 kHz */
            for (int j = 0; j < ADC_LEITURAS_POR_MS; j++) {
                int r;
                if (adc_oneshot_read(s_adc, s_ch_tp, &r) == ESP_OK) { sp += r; np++; }
                if (adc_oneshot_read(s_adc, s_ch_ta, &r) == ESP_OK) { sa += r; na++; }
            }
            xTaskDelayUntil(&t, pdMS_TO_TICKS(1));
        }
    }
    float vp = np ? s_mv_a * ((float)sp / np) + s_mv_b : NAN;
    float va = na ? s_mv_a * ((float)sa / na) + s_mv_b : NAN;
    *tp = s_cal[0] * (vp / 10.0f) + s_cal[1];
    *ta = s_cal[2] * (va / 10.0f) + s_cal[3];
}

/* ======================================================================= */
/* PRBS — LFSR de 9 bits, x^9 + x^5 + 1, sequência-m de 511 bits           */
/* ======================================================================= */
static uint16_t s_lfsr = 0x1A5;
static int prbs_next_bit(void)
{
    int b = ((s_lfsr >> 0) ^ (s_lfsr >> 4)) & 1;
    s_lfsr = (s_lfsr >> 1) | (b << 8);
    return s_lfsr & 1;
}

/* ======================================================================= */
/* PI discreto anti-windup                                                  */
/*   C(z) = K (z - z0)/(z - 1) = K + K(1 - z0)/(z - 1)                       */
/*   u(k)   = K e(k) + I(k)                                                  */
/*   I(k+1) = I(k) + K(1 - z0) e(k)     (congelado se saturado e AW ligado)  */
/* ======================================================================= */
typedef struct { float I; } pi_t;

static int pi_step(pi_t *pi, float e, float K, float z0, bool aw, bool *sat)
{
    float u = K * e + pi->I;
    bool hi = u > U_MAX, lo = u < U_MIN;
    *sat = hi || lo;
    /* integração condicional: só para de integrar se o erro empurra mais para a saturação */
    bool freeze = aw && ((hi && e > 0) || (lo && e < 0));
    if (!freeze) pi->I += K * (1.0f - z0) * e;
    if (hi) u = U_MAX;
    if (lo) u = U_MIN;
    return (int)lroundf(u);
}

/* ======================================================================= */
/* Modo OBS: realimentação de estados + canal I + observador de perturbação */
/* Mesma estrutura do Prj2CDig.slx do professor (roteiro novo):             */
/*   Ts = Td/2; modelo modal discretizado por Euler; atraso de 2 amostras na */
/*   SAÍDA (x3 = y sem atraso, x4 = y atrasado, y = x4):                     */
/*     x1(k+1) = A1 x1 + KP (u + d)     x3(k+1) = C1 x1 + C2 x2              */
/*     x2(k+1) = A2 x2 + KP (u + d)     x4(k+1) = x3                         */
/* Variáveis de desvio em torno do ponto de entrada no modo (u0, y0 = Tp):   */
/*   y = Tp − y0, r = ref − y0;  Ta não entra na lei (perturbação lenta).    */
/* Controle: u = u0 + NB r + KI xi − K·x̂ − d̂(k),  xi(k+1) = xi(k) + r − y    */
/*   (integração condicional: congela se satura empurrando o erro).         */
/* Dois observadores preditores rodando juntos (trocar b não reinicia):     */
/*   S (b 0 e b 1): [x1..x4 | s1 s2], d = s1,       s1' = 2cos s1 − s2, s2' = s1 */
/*   D (b 2):       [x1..x4 | s0 s1 s2], d = s0 + s1, s0' = s0                 */
/* Entrada conhecida = u APLICADO (saturado) em k; como o atraso está na     */
/* saída, u(k) e d(k) entram juntos e a compensação usa d̂(k).                */
/* ======================================================================= */
typedef struct { float x1, x2, x3, x4, s1, s2; } obs_sen_t;        /* observador S */
typedef struct { float x1, x2, x3, x4, s0, s1, s2; } obs_deg_t;    /* observador D */
typedef struct { obs_sen_t S; obs_deg_t D; float xi, u0, y0, dhat; bool init; } obs_t;

static void upd_sen(obs_sen_t *o, float y, float ud)
{
    float in = y - o->x4;                                   /* inovação */
    float ue = ud + o->s1;                                  /* u aplicado + d̂ na entrada do modelo */
    obs_sen_t n;
    n.x1 = OBS_A1 * o->x1 + OBS_KP * ue + OBS_L1 * in;
    n.x2 = OBS_A2 * o->x2 + OBS_KP * ue + OBS_L2 * in;
    n.x3 = OBS_C1 * o->x1 + OBS_C2 * o->x2 + OBS_L3 * in;
    n.x4 = o->x3 + OBS_L4 * in;
    n.s1 = OBS_2COS * o->s1 - o->s2 + OBS_L5 * in;
    n.s2 = o->s1 + OBS_L6 * in;
    *o = n;
}

static void upd_deg(obs_deg_t *o, float y, float ud)
{
    float in = y - o->x4;
    float ue = ud + o->s0 + o->s1;
    obs_deg_t n;
    n.x1 = OBS_A1 * o->x1 + OBS_KP * ue + OBS_LD1 * in;
    n.x2 = OBS_A2 * o->x2 + OBS_KP * ue + OBS_LD2 * in;
    n.x3 = OBS_C1 * o->x1 + OBS_C2 * o->x2 + OBS_LD3 * in;
    n.x4 = o->x3 + OBS_LD4 * in;
    n.s0 = o->s0 + OBS_LD5 * in;
    n.s1 = OBS_2COS * o->s1 - o->s2 + OBS_LD6 * in;
    n.s2 = o->s1 + OBS_LD7 * in;
    *o = n;
}

static int obs_step(obs_t *o, float tp, float ref, bool aw, int modo, bool *sat)
{
    if (o->init) { o->y0 = tp; o->init = false; }     /* primeira leitura do modo: y = 0 */
    float y = tp - o->y0, r = ref - o->y0, e = r - y;
    float kx, dpred;
    if (modo == 2) {
        kx = OBS_K1 * o->D.x1 + OBS_K2 * o->D.x2 + OBS_K3 * o->D.x3 + OBS_K4 * o->D.x4;
        dpred = o->D.s0 + o->D.s1;
    } else {
        kx = OBS_K1 * o->S.x1 + OBS_K2 * o->S.x2 + OBS_K3 * o->S.x3 + OBS_K4 * o->S.x4;
        dpred = o->S.s1;
    }
    float dc = modo ? dpred : 0.0f;
    float u = o->u0 + OBS_NB * r + OBS_KI * o->xi - kx - dc;
    bool hi = u > U_MAX, lo = u < U_MIN;
    *sat = hi || lo;
    bool freeze = aw && ((hi && e > 0) || (lo && e < 0));   /* integração condicional, como no Prj1 */
    if (!freeze) o->xi += e;
    if (hi) u = U_MAX;
    if (lo) u = U_MIN;
    int ui = (int)lroundf(u);
    float ud = (float)ui - o->u0;                           /* u aplicado (desvio) */
    upd_sen(&o->S, y, ud);
    upd_deg(&o->D, y, ud);
    o->dhat = dpred;
    return ui;
}

/* Métricas do roteiro (passo 8) no degrau de referência do ensaio f: tr (10–90 %), Mp e ts (2 %),
 * medidos de E2_T_DEGRAU_S até E2_T_MED_FIM_S sobre Tp filtrado (média de 3 amostras: tira o ruído
 * do sensor, não o sobrepasso). */
#define E2_NMAX 160
static void metricas_degrau2(const float *t, const float *y, int n, float r0, float r1,
                             float *tr, float *mp, float *ts)
{
    float yn[E2_NMAX];
    for (int i = 0; i < n; i++) {
        int a = i > 0 ? i - 1 : i, b = i < n - 1 ? i + 1 : i;   /* nas pontas, média de 2 */
        float m = 0;
        for (int j = a; j <= b; j++) m += y[j];
        yn[i] = (m / (float)(b - a + 1) - r0) / (r1 - r0);
    }
    float t10 = NAN, t90 = NAN, mx = -1e9f; int fora = -1;
    for (int i = 0; i < n; i++) {
        if (isnan(t10) && yn[i] >= 0.1f) t10 = i ? t[i-1] + (0.1f - yn[i-1]) / (yn[i] - yn[i-1]) * (t[i] - t[i-1]) : t[i];
        if (isnan(t90) && yn[i] >= 0.9f) t90 = i ? t[i-1] + (0.9f - yn[i-1]) / (yn[i] - yn[i-1]) * (t[i] - t[i-1]) : t[i];
        if (yn[i] > mx) mx = yn[i];
        if (fabsf(yn[i] - 1.0f) > 0.02f) fora = i;
    }
    *tr = t90 - t10;
    *mp = mx > 1.0f ? (mx - 1.0f) * 100.0f : 0.0f;
    *ts = (fora < 0) ? 0.0f : (fora + 1 < n) ? t[fora + 1] - t[0] : NAN;
}

/* ======================================================================= */
/* Tarefa do cooler: atualiza a perturbação a cada 200 ms, independente de Ts */
/* ======================================================================= */
static void cooler_task(void *arg)
{
    for (;;) {
        LOCK();
        wmode_t_ m = g.wmode; int wc = g.w_const; int64_t t0 = g.w_t0_us;
        int off = g.w_off, amp = g.w_amp;
        UNLOCK();
        double t = (esp_timer_get_time() - t0) / 1e6;
        double th = GROUP_W0_RAD_S * t;
        int w = 0;
        switch (m) {
        case W_OFF:   w = 0; break;
        case W_CONST: w = wc; break;
        case W_SIN:   w = off + (int)lround(amp * sin(th)); break;
        case W_TRI:   w = off + (int)lround(amp * (2.0 / M_PI) * asin(sin(th))); break;
        }
        cooler_set(w);
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

/* ======================================================================= */
/* Tarefa principal: amostragem, modos, log                                 */
/* ======================================================================= */
static void control_task(void *arg)
{
    pi_t pi = { 0 };
    obs_t ob = { 0 };
    int u = 0, k = 0, prbs_u = 0, prbs_bit = 0;
    int64_t t_ens0 = 0; int fase = -1; float ise = 0; bool ise_ok = false;   /* ensaio do roteiro */
    static float e2_t[E2_NMAX], e2_y[E2_NMAX]; int e2_n = 0; bool e2_ok = false;  /* ensaio f */
    TickType_t last = xTaskGetTickCount();

    for (;;) {
        LOCK();
        mode_t_ m = g.mode;
        bool restart = g.restart; g.restart = false;
        int u_open = g.u_open;
        int u0 = g.prbs_u0, du = g.prbs_du, duracao_bit_s = g.prbs_duracao_bit_s, tempo_aquecimento_s = g.prbs_tempo_aquecimento_s;
        float ref = g.ref, K = g.K, z0 = g.z0; bool aw = g.aw; int obs_modo = g.obs_modo;
        bool ensaio = g.ensaio; float e_lo = g.e_lo, e_hi = g.e_hi; int e_meio = g.e_meio;
        UNLOCK();

        int period_ms = (m == M_CTRL) ? CTRL_TS_MS : (m == M_OBS) ? OBS_TS_MS : 1000;   /* Ti = 1 s; Ts no controle */

        if (restart) {
            k = 0;
            last = xTaskGetTickCount();
            if (m == M_CTRL) pi.I = (float)u;   /* partida sem solavanco: começa no u atual */
            if (m == M_PRBS) { prbs_bit = 1; prbs_u = u0; }
            if (m == M_CTRL && ensaio) { t_ens0 = esp_timer_get_time(); fase = -1; ise = 0; ise_ok = false; }
            if (m == M_OBS) {                    /* partida sem solavanco: desvio em torno do u atual */
                memset(&ob, 0, sizeof ob);
                ob.u0 = (float)u; ob.init = true;
                if (ensaio) { t_ens0 = esp_timer_get_time(); fase = -1; ise = 0; e2_n = 0; e2_ok = false; }
            }
        }

        float tp, ta;
        read_temps(&tp, &ta);

        switch (m) {
        case M_IDLE:
        case M_SENS:
            u = 0; break;
        case M_OPEN:
            u = u_open; break;
        case M_PRBS: {
            int t = k;                           /* k em segundos (período 1 s) */
            if (t < tempo_aquecimento_s) prbs_u = u0;
            else if ((t - tempo_aquecimento_s) % duracao_bit_s == 0) {
                prbs_bit = prbs_next_bit();
                prbs_u = prbs_bit ? u0 + du : u0 - du;
            }
            if (t >= tempo_aquecimento_s + 511 * duracao_bit_s) {     /* sequência completa: volta ao P.O. */
                prbs_u = u0;
                if (t == tempo_aquecimento_s + 511 * duracao_bit_s) printf("#PRBS concluido em k=%d\n", k);
            }
            u = prbs_u;
            break; }
        case M_CTRL: {
            bool sat;
            double te = -1;
            if (ensaio) {                        /* ensaio do roteiro: referência e cooler pelo relógio */
                te = (esp_timer_get_time() - t_ens0) / 1e6;
                if (te >= ENSAIO_T_FIM_S) {
                    ref = e_lo;
                    LOCK(); g.ensaio = false; g.ref = e_lo; g.wmode = W_OFF; UNLOCK();
                    printf("#ENSAIO concluido: ISE(%d-%d s) = %.1f\n", ISE_T0_S, ISE_T1_S, ise);
                    ensaio = false;
                } else {
                    ref = (((int)(te / e_meio)) % 2 == 0) ? e_lo : e_hi;
                    int f = te < ENSAIO_T_CONST1_S ? 0 : te < ENSAIO_T_TRI_S ? 1 : te < ENSAIO_T_CONST2_S ? 2 : 3;
                    LOCK();
                    g.ref = ref;
                    if (f != fase) {
                        g.w_t0_us = esp_timer_get_time();
                        if (f == 0) g.wmode = W_OFF;
                        else if (f == 2) g.wmode = W_TRI;
                        else { g.wmode = W_CONST; g.w_const = g.w_pert; }
                    }
                    UNLOCK();
                    if (f != fase) {
                        static const char *NOME[] = { "cooler desligado", "perturbacao constante",
                                                      "perturbacao triangular", "perturbacao constante" };
                        printf("#ENSAIO t=%.0f s: %s\n", te, NOME[f]);
                        fase = f;
                    }
                }
            }
            if (isnan(tp)) break;                /* sem leitura: mantém u */
            float e = ref - tp;
            if (ensaio && te >= ISE_T0_S && te < ISE_T1_S) ise += e * e * (period_ms / 1000.0f);
            if (ensaio && te >= ISE_T1_S && !ise_ok) {
                ise_ok = true;
                printf("#ISE(%d-%d s) = %.1f\n", ISE_T0_S, ISE_T1_S, ise);
            }
            u = pi_step(&pi, e, K, z0, aw, &sat);
            break; }
        case M_OBS: {
            bool sat;
            double te = -1;
            if (ensaio) {                        /* ensaio da Fig. 4 do roteiro Prj2 (comando f) */
                te = (esp_timer_get_time() - t_ens0) / 1e6;
                if (te >= ENSAIO2_T_FIM_S) {
                    ref = e_lo;
                    LOCK(); g.ensaio = false; g.ref = e_lo; g.wmode = W_OFF; UNLOCK();
                    printf("#ENSAIO2 concluido (observador %s)\n", OBS_NOME[obs_modo]);
                    ensaio = false; te = -1;
                } else {
                    ref = (((int)(te / e_meio)) % 2 == 0) ? e_lo : e_hi;
                    int f = te < ENSAIO2_T_CONST1_S ? 0 : te < ENSAIO2_T_PER_S ? 1 : te < ENSAIO2_T_CONST2_S ? 2 : 3;
                    LOCK();
                    g.ref = ref;
                    if (f != fase) {
                        g.w_t0_us = esp_timer_get_time();
                        if (f == 0) g.wmode = W_OFF;
                        else if (f == 2) g.wmode = ENSAIO2_W_PERIODICA;
                        else { g.wmode = W_CONST; g.w_const = g.w_pert; }
                    }
                    UNLOCK();
                    if (f != fase) {
                        static const char *NOME[] = { "cooler desligado", "perturbacao constante",
                                                      "perturbacao periodica (w0)", "perturbacao constante" };
                        printf("#ENSAIO2 t=%.0f s: %s\n", te, NOME[f]);
                        fase = f;
                    }
                }
            }
            if (isnan(tp)) break;                /* sem leitura: mantém u (o observador não avança) */
            u = obs_step(&ob, tp, ref, aw, obs_modo, &sat);
            if (te >= 0) {                       /* métricas do roteiro: ISE e degrau de 2800 s */
                float e = ref - tp;
                if (te >= E2_ISE_T0_S && te < E2_ISE_T1_S) ise += e * e * OBS_TS_S;
                if (te >= E2_T_DEGRAU_S && te < E2_T_MED_FIM_S && e2_n < E2_NMAX) {
                    e2_t[e2_n] = (float)te; e2_y[e2_n] = tp; e2_n++;
                }
                if (te >= E2_T_MED_FIM_S && !e2_ok) {
                    e2_ok = true;
                    float tr = NAN, mp = NAN, ts = NAN;
                    if (e2_n > 3) metricas_degrau2(e2_t, e2_y, e2_n, e_lo, e_hi, &tr, &mp, &ts);
                    printf("#METRICAS degrau de %d s (%.0f->%.0f C, Tp media de 3): tr=%.1f s Mp=%.1f %% ts=%.1f s"
                           " | ISE(%d-%d s)=%.1f | observador %s\n",
                           E2_T_DEGRAU_S, e_lo, e_hi, tr, mp, ts, E2_ISE_T0_S, E2_ISE_T1_S, ise, OBS_NOME[obs_modo]);
                }
            }
            break; }
        }

        /* proteção térmica */
        if (!isnan(tp) && tp > T_TRIP_C && u > 0) {
            u = 0;
            LOCK(); g.mode = M_IDLE; g.restart = true; UNLOCK();
            printf("#TRIP Tp=%.2f > %.1f: aquecedor desligado, modo IDLE\n", tp, T_TRIP_C);
        }
        heater_set(u);

        if (m != M_IDLE)
            printf("D,%.3f,%d,%s,%d,%d,%.3f,%.3f,%.2f,%d,%.1f,%d\n",
                   esp_timer_get_time() / 1e6, k, MODE_NAME[m], clampi(u, U_MIN, U_MAX),
                   g_w_now, tp, ta, (m == M_CTRL || m == M_OBS) ? ref : NAN, aw ? 1 : 0,
                   (m == M_OBS) ? ob.dhat : NAN, (m == M_OBS) ? obs_modo : 0);
        k++;
        xTaskDelayUntil(&last, pdMS_TO_TICKS(period_ms));
    }
}

/* ======================================================================= */
/* Comandos                                                                 */
/* ======================================================================= */
static void help(void)
{
    printf("#--- proj2cdig (Fase 3): comandos (uma linha cada) ---\n"
           "# x                      para tudo (aquecedor e cooler em 0)\n"
           "# s                      so le sensores, aquecedor em 0 (log 1 s)\n"
           "# o <u>                  malha aberta, aquecedor fixo em u (0..%d)\n"
           "# p [u0 du duracao_bit_s tempo_aquecimento_s]\n"
           "#                        PRBS: fica tempo_aquecimento_s em u0, depois alterna\n"
           "#                        u0+du / u0-du, cada nivel durando duracao_bit_s\n"
           "# c [ref]                malha fechada PI, Ts=%d ms (ref padrao %.1f)\n"
           "# r <ref>                degrau de referencia (em CTRL)\n"
           "# a <0|1>                anti-windup desligado/ligado\n"
           "# e [r_baixa r_alta meio_periodo_s]\n"
           "#                        ensaio do roteiro (Fig. 5): onda quadrada (padrao P.O. / P.O.+10,\n"
           "#                        400 s) + perturbacao constante e triangular, 3600 s, calcula o ISE\n"
           "# k <K> <z0>             troca o PI sem regravar\n"
           "# w0 | wc <w> | ws | wt  cooler: off | constante | senoide | triangular\n"
           "# wp <off> <amp> [cte]   faixa da senoide/triangular (off +- amp, 0..%d) e, opcional,\n"
           "#                        o nivel constante do ensaio e; vale ate reiniciar\n"
           "# --- Prj2 ---\n"
           "# n [ref]                modo OBS: estados + canal PI + observador, Ts=%d ms (ref padrao %.1f)\n"
           "#                        parte do u atual (sem solavanco): entre nele com Tp estavel\n"
           "# b <0|1|2>              compensacao de d: 0 desligada, 1 so senoide, 2 degrau + senoide\n"
           "# f [r_baixa r_alta meio_periodo_s]\n"
           "#                        ensaio da Fig. 4 do Prj2 em OBS: quadrada (padrao %.0f/%.0f, 400 s),\n"
           "#                        cooler constante em %d s, triangular de %d a %d s, fim em %d s;\n"
           "#                        imprime tr, Mp, ts (degrau de 2800 s) e ISE (2100-3000 s)\n"
           "# h                      esta ajuda\n",
           U_MAX, CTRL_TS_MS, GROUP_PO_C, PWM_FULL,
           OBS_TS_MS, GROUP_PO_C, GROUP_PO_C - ENSAIO2_AMPL_C, GROUP_PO_C + ENSAIO2_AMPL_C,
           ENSAIO2_T_CONST1_S, ENSAIO2_T_PER_S, ENSAIO2_T_CONST2_S, ENSAIO2_T_FIM_S);
}

static void print_state(void)
{
    LOCK();
    printf("#ESTADO modo=%s ref=%.2f K=%.4f z0=%.5f aw=%d obs=%d(%s) prbs=[%d %d %d %d] wmode=%d ens=%d wp=[%d %d %d]\n",
           MODE_NAME[g.mode], g.ref, g.K, g.z0, g.aw, g.obs_modo, OBS_NOME[g.obs_modo], g.prbs_u0, g.prbs_du,
           g.prbs_duracao_bit_s, g.prbs_tempo_aquecimento_s, g.wmode, g.ensaio,
           g.w_off, g.w_amp, g.w_pert);
    UNLOCK();
}

static void handle(char *line)
{
    char c = line[0], c2 = line[1];
    char *args = line + 1;
    LOCK();
    if (c && strchr("xsopcrwn", c)) g.ensaio = false;  /* qualquer outro modo/ajuste manual encerra o ensaio */
    switch (c) {
    case 'x': g.mode = M_IDLE; g.restart = true; g.wmode = W_OFF; break;
    case 's': g.mode = M_SENS; g.restart = true; break;
    case 'o': g.u_open = clampi(atoi(args), 0, U_MAX); g.mode = M_OPEN; g.restart = true; break;
    case 'p': {
        int a[4] = { g.prbs_u0, g.prbs_du, g.prbs_duracao_bit_s, g.prbs_tempo_aquecimento_s };
        sscanf(args, "%d %d %d %d", &a[0], &a[1], &a[2], &a[3]);
        if (a[0] + a[1] > U_MAX || a[0] - a[1] < 0 || a[2] < 1 || a[3] < 0) {
            printf("#ERRO PRBS fora da faixa 0..%d\n", U_MAX); break;
        }
        g.prbs_u0 = a[0]; g.prbs_du = a[1]; g.prbs_duracao_bit_s = a[2]; g.prbs_tempo_aquecimento_s = a[3];
        g.mode = M_PRBS; g.restart = true;
        printf("#PRBS u0=%d du=%d duracao_bit=%d s tempo_aquecimento=%d s, duracao total %.2f h\n",
               a[0], a[1], a[2], a[3], (a[3] + 511.0 * a[2]) / 3600.0);
        break; }
    case 'c': { float r; if (sscanf(args, "%f", &r) == 1) g.ref = r;
                g.mode = M_CTRL; g.restart = true; break; }
    case 'r': { float r; if (sscanf(args, "%f", &r) == 1) g.ref = r; break; }
    case 'a': g.aw = atoi(args) != 0; break;
    case 'e': {
        float a[3] = { GROUP_PO_C, GROUP_PO_C + ENSAIO_AMPL_C, ENSAIO_MEIO_PERIODO_S };
        sscanf(args, "%f %f %f", &a[0], &a[1], &a[2]);
        if (a[2] < 10) { printf("#ERRO meio periodo menor que 10 s\n"); break; }
        g.e_lo = a[0]; g.e_hi = a[1]; g.e_meio = (int)a[2]; g.ref = a[0];
        g.ensaio = true; g.wmode = W_OFF; g.mode = M_CTRL; g.restart = true;
        printf("#ENSAIO iniciado: ref %.1f/%.1f C, meio periodo %d s, %d s no total, ISE entre %d e %d s\n",
               a[0], a[1], (int)a[2], ENSAIO_T_FIM_S, ISE_T0_S, ISE_T1_S);
        break; }
    case 'n': { float r; if (sscanf(args, "%f", &r) == 1) g.ref = r;
                g.mode = M_OBS; g.restart = true; break; }
    case 'b': g.obs_modo = clampi(atoi(args), 0, 2); break;
    case 'f': {
        float a[3] = { GROUP_PO_C - ENSAIO2_AMPL_C, GROUP_PO_C + ENSAIO2_AMPL_C, ENSAIO2_MEIO_PERIODO_S };
        sscanf(args, "%f %f %f", &a[0], &a[1], &a[2]);
        if (a[2] < 10) { printf("#ERRO meio periodo menor que 10 s\n"); break; }
        g.e_lo = a[0]; g.e_hi = a[1]; g.e_meio = (int)a[2]; g.ref = a[0];
        g.ensaio = true; g.wmode = W_OFF; g.mode = M_OBS; g.restart = true;
        printf("#ENSAIO2 iniciado: ref %.1f/%.1f C, meio periodo %d s, %d s no total, observador %s;"
               " metricas no degrau de %d s e ISE de %d a %d s\n",
               a[0], a[1], (int)a[2], ENSAIO2_T_FIM_S, OBS_NOME[g.obs_modo], E2_T_DEGRAU_S, E2_ISE_T0_S, E2_ISE_T1_S);
        break; }
    case 'k': { float K, z; if (sscanf(args, "%f %f", &K, &z) == 2) { g.K = K; g.z0 = z; } break; }
    case 'w':
        if (c2 == 'p') {                                   /* wp <off> <amp> [cte]: só muda a faixa */
            int a[3] = { g.w_off, g.w_amp, g.w_pert };
            int n = sscanf(line + 2, "%d %d %d", &a[0], &a[1], &a[2]);
            if (n < 2 || a[1] < 0 || a[0] - a[1] < 0 || a[0] + a[1] > PWM_FULL || a[2] < 0 || a[2] > PWM_FULL) {
                UNLOCK();
                printf("#ERRO wp: use wp <off> <amp> [cte], com 0 <= off-amp e off+amp <= %d\n", PWM_FULL);
                return;
            }
            g.w_off = a[0]; g.w_amp = a[1]; g.w_pert = a[2];
            printf("#COOLER senoide/triangular %d..%d (off %d, amp %d), constante do ensaio %d\n",
                   a[0] - a[1], a[0] + a[1], a[0], a[1], a[2]);
            break;
        }
        g.w_t0_us = esp_timer_get_time();
        if (c2 == '0') g.wmode = W_OFF;
        else if (c2 == 'c') { g.w_const = clampi(atoi(line + 2), 0, PWM_FULL); g.wmode = W_CONST; }
        else if (c2 == 's') g.wmode = W_SIN;
        else if (c2 == 't') g.wmode = W_TRI;
        break;
    case 'h': case '?': UNLOCK(); help(); return;
    default: UNLOCK(); printf("#? comando desconhecido: %s (h = ajuda)\n", line); return;
    }
    UNLOCK();
    print_state();
}

static void uart_task(void *arg)
{
    char line[64]; int n = 0; uint8_t ch;
    for (;;) {
        if (uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(100)) == 1) {
            if (ch == '\r' || ch == '\n') {
                if (n) { line[n] = 0; handle(line); n = 0; }
            } else if (n < (int)sizeof(line) - 1) line[n++] = (char)ch;
        }
    }
}

void app_main(void)
{
    g_mtx = xSemaphoreCreateMutex();
    pwm_init();
    heater_set(0); cooler_set(0);
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0));

    /* o texto "#proj2cdig iniciado" é o que o proj2cdig_logger.py usa para detectar reinício */
    printf("#proj2cdig iniciado (Fase 3). U_MAX=%d Ts_PI=%d ms Ts_OBS=%d ms PO=%.1f w0=%.3f "
           "cooler %d..%d cte %d\n", U_MAX, CTRL_TS_MS, OBS_TS_MS, GROUP_PO_C, GROUP_W0_RAD_S,
           COOLER_OFFSET - COOLER_AMP, COOLER_OFFSET + COOLER_AMP, COOLER_CONST);
    esp_err_t e = adc_init();
    if (e != ESP_OK)
        printf("#ERRO ADC: os GPIO %d e %d precisam ser do ADC1 (32 a 39) (%s)\n",
               PIN_ADC_TP, PIN_ADC_TA, esp_err_to_name(e));
    else
        printf("#ADC ok: Tp no GPIO%d, Ta no GPIO%d\n", PIN_ADC_TP, PIN_ADC_TA);
    printf("#H,t_s,k,modo,u,w,tp,ta,ref,aw,dhat,obs\n");
    help();

    xTaskCreate(control_task, "ctrl", 4096, NULL, 5, NULL);
    xTaskCreate(cooler_task, "cooler", 3072, NULL, 4, NULL);
    xTaskCreate(uart_task, "uart", 3072, NULL, 3, NULL);
}
