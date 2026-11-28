#include "control.h"
#include "motor.h"
#include "board.h"
#include <math.h>

#define RAD_PER_COUNT (6.28318531f / COUNTS_PER_REV)
#define LOG_N 1024u

volatile ctrl_params_t g_par;

static volatile ctrl_mode_t mode = MODE_IDLE;
static volatile ctrl_mode_t req_mode = MODE_IDLE;
static volatile bool mode_req;
static uint32_t t_ms, t_mode;
static double ref;                       /* consigna acumulada en cuentas */
static volatile bool fault_flag;

static sample_t logbuf[LOG_N];
static volatile uint32_t log_w, log_r, dropped;
static uint32_t log_cnt;

void control_init(void)
{
    /* Sintonía final (ver README): planta G(s) = K/(s(tau s+1)), K ~ 48 rad/s/duty, tau ~ 34 ms.
     * PD por asignación de polos (zeta = 1, wn = 35 rad/s) + integral "anti-atasco" (sólo con el eje
     * parado fuera de la banda) + compensación de rozamiento + banda muerta de +-1 cuenta. */
    g_par.pid.kp = 0.87f;
    g_par.pid.ki = 20.0f;
    g_par.pid.kd = 0.0287f;
    g_par.pid.tf = 0.008f;
    g_par.pid.ts = CTRL_TS;
    g_par.pid.umax = 1.0f;
    g_par.pid.ffric = 0.03f;
    g_par.pid.fband = 0.5f * RAD_PER_COUNT;   /* con error 0 no se aplica compensación */
    g_par.pid.izone = 0.1f;
    g_par.pid.dband = 1.5f * RAD_PER_COUNT;   /* |e| <= 1 cuenta (0.77 grados) */
    g_par.pid.vstall = 0.6f;                  /* integra sólo con el eje atascado */
    g_par.step_counts = COUNTS_PER_REV / 2.0f;
    g_par.period_ms = 2000;
    g_par.open_duty = 0.0f;
    g_par.open_ms = 0;
    g_par.log_div = 1;
    motor_enable(false);
    HAL_TIM_Base_Start_IT(&htim6);
}

void control_set_mode(ctrl_mode_t m) { req_mode = m; mode_req = true; }
ctrl_mode_t control_mode(void) { return mode; }
uint32_t control_dropped(void) { return dropped; }

bool control_take_fault(void)
{
    bool f = fault_flag;
    fault_flag = false;
    return f;
}

bool control_pop_sample(sample_t *s)
{
    if (log_r == log_w) return false;
    *s = logbuf[log_r % LOG_N];
    log_r++;
    return true;
}

static void push_sample(float r, int32_t pos, float u, uint8_t flags)
{
    if (g_par.log_div == 0) return;
    if (++log_cnt < g_par.log_div) return;
    log_cnt = 0;
    if (log_w - log_r >= LOG_N) { dropped++; return; }
    sample_t *s = &logbuf[log_w % LOG_N];
    s->t_ms = t_ms - t_mode;
    s->ref = r;
    s->pos = pos;
    s->u_m = (int16_t)(u * 1000.0f);
    s->flags = flags;
    log_w++;
}

void control_tick(void)
{
    t_ms++;
    int32_t pos = encoder_read();

    if (mode_req) {
        mode_req = false;
        mode = req_mode;
        t_mode = t_ms;
        log_cnt = g_par.log_div;   /* registra la primera muestra */
        ref = pos;
        pid_reset((pid_ctrl_t *)&g_par.pid, pos * RAD_PER_COUNT);
        motor_enable(mode != MODE_IDLE);
        HAL_GPIO_WritePin(ENB_PORT, ENB_PIN, GPIO_PIN_RESET);   /* B siempre off salvo diagnóstico */
    }

    /* ignora los primeros 5 ms tras habilitar (subida del pin open-drain) */
    if (t_ms - t_mode > 5 && motor_fault()) fault_flag = true;

    float u = 0.0f;
    uint32_t tm = t_ms - t_mode;
    switch (mode) {
    case MODE_IDLE:
        break;
    case MODE_OPEN:
        if (tm < g_par.open_ms) u = g_par.open_duty;
        else if (tm > g_par.open_ms + 1000u) { mode = MODE_IDLE; motor_enable(false); }
        break;
    case MODE_ENB:
        /* Prueba de diagnóstico: habilita el puente B (sus entradas son las líneas del encoder) */
        motor_enable(false);
        HAL_GPIO_WritePin(ENB_PORT, ENB_PIN, tm < g_par.open_ms ? GPIO_PIN_SET : GPIO_PIN_RESET);
        if (tm > g_par.open_ms + 1000u) mode = MODE_IDLE;
        break;
    case MODE_PID:
        /* escalón de media vuelta en t = 0, P, 2P, ... siempre en el mismo sentido */
        if (tm % g_par.period_ms == 0) ref += g_par.step_counts;
        /* La consigna se acumula con decimales (sin deriva a largo plazo), pero el lazo sigue
         * la cuenta entera más próxima: así el error puede ser exactamente 0 en reposo y no
         * aparece un ciclo límite entre dos cuentas. */
        u = pid_update((pid_ctrl_t *)&g_par.pid, (float)(lround(ref) * RAD_PER_COUNT), pos * RAD_PER_COUNT);
        break;
    }
    motor_set(u);
    uint8_t fl = (HAL_GPIO_ReadPin(ENA_PORT, ENA_PIN) == GPIO_PIN_SET ? 1u : 0u)
               | (HAL_GPIO_ReadPin(ENB_PORT, ENB_PIN) == GPIO_PIN_SET ? 2u : 0u);
    if (mode != MODE_IDLE) push_sample((float)ref, pos, u, fl);
    /* LED LD2 (PA5) a 1 Hz: 500 ms encendido / 500 ms apagado -> indica que el lazo de 1 kHz corre */
    if (t_ms % 500u == 0) HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
}
