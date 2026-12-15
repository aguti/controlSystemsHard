#include "control.h"
#include "motor.h"
#include "board.h"
#include "pendulum.h"
#include <math.h>
#include <stdlib.h>

#define LOG_N     1024u
#define EV_N      32u
#define VWIN      20u        /* ventana de la estimación de velocidad (ms) */

#define SEEK_TIMEOUT_MS   40000u
#define STALL_MS          800u
#define CENTER_TIMEOUT_MS 15000u
#define SETTLE_MS         300u

volatile ctrl_params_t g_par;

static volatile ctrl_mode_t mode = MODE_IDLE;
static volatile ctrl_mode_t req_mode = MODE_IDLE;
static volatile bool mode_req;
static uint32_t t_ms, t_mode, t_phase, t_stall, t_settle;

/* velocidad */
static int32_t pos_hist[VWIN];
static uint32_t ph_i;
static float vel;

/* PI de velocidad */
static float vint;

/* homing */
static volatile home_state_t hs;
static int  h_dir, h_lim1, h_lim2;
static int32_t h_pos1, h_pos2, h_target;
static bool homed;
static int32_t travel[2];

/* homing en lazo abierto */
#define OH_RAMP_MS   300u
#define OH_PAUSE_MS  300u
static volatile ohome_state_t ohs;
static int  oh_dir, oh_limA, oh_limB;
static int8_t oh_sgn;                  /* signo del duty en el tramo actual */
static bool oh_left;                   /* ya ha soltado el final del que sale */
static uint32_t oh_t_rel, oh_T[2];     /* instante en que soltó el final; tiempos A->B y B->A */

/* diagnóstico: conmutaciones de cada pin de encoder (PA0, PA1, PA8, PA9), muestreadas a 1 kHz */
static const uint16_t tg_pin[4] = { GPIO_PIN_0, GPIO_PIN_1, GPIO_PIN_8, GPIO_PIN_9 };
static volatile uint32_t tg_cnt[4];
static uint32_t tg_last;
uint32_t control_toggles(int i) { return tg_cnt[i]; }
uint32_t control_pinlevels(void) { return tg_last; }
void control_toggles_zero(void) { for (int i = 0; i < 4; i++) tg_cnt[i] = 0; }

/* modo RUN */
#define SETTLE_TIMEOUT_MS 60000u
static volatile run_phase_t rph;
static int32_t st_ref;
static uint32_t st_t0, st_begin;
static pstate_t ps_prev;
run_phase_t control_run_phase(void) { return rph; }

/* finales (para informar de cambios) */
static bool lim_prev[2];

static sample_t logbuf[LOG_N];
static volatile uint32_t log_w, log_r, dropped;
static uint32_t log_cnt;
static event_t evbuf[EV_N];
static volatile uint32_t ev_w, ev_r;

static void ev(char code, int32_t a, int32_t b, int32_t c)
{
    if (ev_w - ev_r >= EV_N) return;
    evbuf[ev_w % EV_N] = (event_t){ code, a, b, c };
    ev_w++;
}

void control_init(void)
{
    g_par.umax = 0.5f;
    g_par.kvp = 0.0002f;
    g_par.kvi = 0.002f;
    g_par.kx = 4.0f;
    g_par.vhome = 800.0f;
    g_par.vmax = 1000.0f;
    g_par.backoff = 150;
    g_par.tol = 5;
    g_par.hdir = -1;
    g_par.log_div = 10;
    g_par.open_tail = 500u;
    g_par.settle_ms = 3000u;
    g_par.settle_cnt = 2;
    g_par.run_log_div = 2;
    g_par.sine_ms = 4000u;
    pend_gains_default();
    g_par.oh_duty = 0.3f;
    g_par.oh_timeout = 20000u;
    motor_enable(false);
    limits_init();
    for (int i = 0; i < 2; i++) lim_prev[i] = limit_pressed(i);
    int32_t p = enc_motor();
    for (uint32_t i = 0; i < VWIN; i++) pos_hist[i] = p;
    HAL_TIM_Base_Start_IT(&htim6);
}

void control_set_mode(ctrl_mode_t m) { req_mode = m; mode_req = true; }
ctrl_mode_t control_mode(void) { return mode; }
home_state_t control_home_state(void) { return hs; }
uint32_t control_dropped(void) { return dropped; }
int32_t control_travel(int i) { return travel[i]; }
bool control_homed(void) { return homed; }
ohome_state_t control_ohome_state(void) { return ohs; }
uint32_t control_otravel(int k) { return oh_T[k]; }

bool control_pop_sample(sample_t *s)
{
    if (log_r == log_w) return false;
    *s = logbuf[log_r % LOG_N];
    log_r++;
    return true;
}

bool control_pop_event(event_t *e)
{
    if (ev_r == ev_w) return false;
    *e = evbuf[ev_r % EV_N];
    ev_r++;
    return true;
}

static void push_sample(int32_t pos, float vref, float u, uint8_t flags)
{
    uint32_t div = ((mode == MODE_RUN && rph == R_CTRL) || mode == MODE_SINE) ? g_par.run_log_div : g_par.log_div;
    if (div == 0) return;
    if (++log_cnt < div) return;
    log_cnt = 0;
    if (log_w - log_r >= LOG_N) { dropped++; return; }
    sample_t *s = &logbuf[log_w % LOG_N];
    s->t_ms = t_ms - t_mode;
    s->pos = pos;
    s->pend = enc_pend();
    s->vref = (int16_t)vref;
    s->vel = (int16_t)vel;
    s->u_m = (int16_t)(u * 1000.0f);
    s->flags = flags;
    log_w++;
}

static float clampf(float x, float m) { return x > m ? m : (x < -m ? -m : x); }

static void go_idle(void)
{
    if (mode == MODE_RUN) rph = R_NONE;
    mode = MODE_IDLE;
    motor_enable(false);
}

/* PI de velocidad con anti-windup; devuelve el duty pedido */
static float vel_loop(float vref)
{
    float e = vref - vel;
    vint = clampf(vint + g_par.kvi * e * CTRL_TS, g_par.umax);
    return clampf(g_par.kvp * e + vint, g_par.umax);
}

static void phase(home_state_t s, int32_t pos)
{
    hs = s;
    t_phase = t_ms;
    t_stall = t_ms;
    t_settle = 0;
    vint = 0.0f;
    ev('H', s, pos, 0);
}

/* Detecta que el carro está atascado (contra un tope sin final de carrera, p. ej.) */
static bool stalled(float u, float vref)
{
    if (fabsf(u) < 0.9f * g_par.umax || fabsf(vel) > 0.1f * fabsf(vref)) { t_stall = t_ms; return false; }
    return t_ms - t_stall > STALL_MS;
}

static int pressed_any(void)
{
    if (limit_pressed(0)) return 0;
    if (limit_pressed(1)) return 1;
    return -1;
}

static void home_fail(int32_t why, int32_t pos)
{
    hs = H_FAIL;
    ev('H', H_FAIL, pos, why);
    go_idle();
}

/* Devuelve el duty pedido */
static float home_step(int32_t pos, float *vref)
{
    uint32_t tp = t_ms - t_phase;
    float u = 0.0f;
    int k;
    switch (hs) {
    case H_SEEK1:
    case H_SEEK2:
        *vref = (float)h_dir * g_par.vhome;
        k = pressed_any();
        if (k >= 0) {
            if (hs == H_SEEK1) {
                h_lim1 = k; h_pos1 = pos;
                ev('E', k, pos, h_dir);
                h_dir = -h_dir;
                phase(H_BACK1, pos);
            } else if (k == h_lim1) {
                home_fail(1, pos);          /* el mismo final dos veces: cableado o sentido raro */
            } else {
                h_lim2 = k; h_pos2 = pos;
                ev('E', k, pos, h_dir);
                h_dir = -h_dir;
                phase(H_BACK2, pos);
            }
            return 0.0f;
        }
        u = vel_loop(*vref);
        if (stalled(u, *vref)) { home_fail(2, pos); return 0.0f; }
        if (tp > SEEK_TIMEOUT_MS) { home_fail(3, pos); return 0.0f; }
        return u;
    case H_BACK1:
    case H_BACK2: {
        int lim = (hs == H_BACK1) ? h_lim1 : h_lim2;
        int32_t ref = (hs == H_BACK1) ? h_pos1 : h_pos2;
        *vref = (float)h_dir * g_par.vhome;
        if (!limit_pressed(lim) && labs(pos - ref) >= g_par.backoff) {
            if (hs == H_BACK1) phase(H_SEEK2, pos);
            else {
                h_target = (h_pos1 + h_pos2) / 2;
                phase(H_CENTER, pos);
            }
            return 0.0f;
        }
        u = vel_loop(*vref);
        if (stalled(u, *vref)) { home_fail(4, pos); return 0.0f; }
        if (tp > 5000u) { home_fail(5, pos); return 0.0f; }
        return u;
    }
    case H_CENTER: {
        int32_t e = h_target - pos;
        *vref = clampf(g_par.kx * (float)e, g_par.vmax);
        u = vel_loop(*vref);
        if (labs(e) <= g_par.tol && fabsf(vel) < 50.0f) {
            if (t_settle == 0) t_settle = t_ms;
            if (t_ms - t_settle >= SETTLE_MS) {
                /* el centro pasa a ser x = 0 */
                enc_motor_set(pos - h_target);
                for (uint32_t i = 0; i < VWIN; i++) pos_hist[i] -= h_target;
                travel[h_lim1] = h_pos1 - h_target;
                travel[h_lim2] = h_pos2 - h_target;
                homed = true;
                ev('C', travel[0], travel[1], pos - h_target);
                hs = H_DONE;
                ev('H', H_DONE, pos - h_target, 0);
                if (mode == MODE_RUN) {
                    rph = R_SETTLE;
                    st_ref = enc_pend(); st_t0 = st_begin = t_ms;
                    ev('P', R_SETTLE, 0, 0);
                } else {
                    go_idle();
                }
                return 0.0f;
            }
        } else {
            t_settle = 0;
        }
        if (tp > CENTER_TIMEOUT_MS) { home_fail(6, pos); return 0.0f; }
        return u;
    }
    default:
        go_idle();
        return 0.0f;
    }
}

/* ---------- Homing en lazo abierto (sin encoder) ----------
 * SEEK1: duty constante en hdir hasta pulsar un final (A).  PAUSE.
 * RUN2 : sentido contrario; al soltar A arranca el cronómetro; al pulsar B -> T[0] = A->B.  PAUSE.
 * RUN3 : vuelta; suelta B (cronómetro); al pulsar A -> T[1] = B->A.  PAUSE.
 * CENTER: sale de A en el mismo sentido que RUN2 y, desde que suelta A, avanza T[0]/2.
 */
static void ophase(ohome_state_t s, int8_t sgn)
{
    ohs = s;
    oh_sgn = sgn;
    oh_left = false;
    t_phase = t_ms;
    ev('O', s, (int32_t)(t_ms - t_mode), sgn);
}

static void ohome_fail(int32_t why)
{
    ohs = O_FAIL;
    ev('O', O_FAIL, (int32_t)(t_ms - t_mode), why);
    go_idle();
}

static float oh_duty(void)
{
    uint32_t tp = t_ms - t_phase;
    float d = g_par.oh_duty;
    if (tp < OH_RAMP_MS) d *= 0.3f + 0.7f * (float)tp / OH_RAMP_MS;   /* arranque suave */
    return (float)oh_sgn * clampf(d, g_par.umax);
}

static float ohome_step(void)
{
    uint32_t tp = t_ms - t_phase;
    int k = pressed_any();
    switch (ohs) {
    case O_SEEK1:
        if (k >= 0) { oh_limA = k; ev('e', k, (int32_t)(t_ms - t_mode), oh_sgn); ophase(O_PAUSE1, 0); return 0.0f; }
        if (tp > g_par.oh_timeout) { ohome_fail(3); return 0.0f; }
        return oh_duty();
    case O_PAUSE1:
        if (tp >= OH_PAUSE_MS) ophase(O_RUN2, (int8_t)-oh_dir);
        return 0.0f;
    case O_RUN2:
    case O_RUN3: {
        int from = (ohs == O_RUN2) ? oh_limA : oh_limB;
        if (!oh_left) {
            if (!limit_pressed(from)) { oh_left = true; oh_t_rel = t_ms; }
            else if (tp > 3000u) { ohome_fail(5); return 0.0f; }   /* no consigue separarse del final */
        } else if (k >= 0) {
            if (ohs == O_RUN2) {
                if (k == oh_limA) { ohome_fail(1); return 0.0f; }
                oh_limB = k; oh_T[0] = t_ms - oh_t_rel;
                ev('e', k, (int32_t)(t_ms - t_mode), oh_sgn);
                ev('T', 0, (int32_t)oh_T[0], 0);
                ophase(O_PAUSE2, 0);
            } else {
                if (k != oh_limA) { ohome_fail(1); return 0.0f; }
                oh_T[1] = t_ms - oh_t_rel;
                ev('e', k, (int32_t)(t_ms - t_mode), oh_sgn);
                ev('T', 1, (int32_t)oh_T[1], 0);
                ophase(O_PAUSE3, 0);
            }
            return 0.0f;
        }
        if (tp > g_par.oh_timeout) { ohome_fail(3); return 0.0f; }
        return oh_duty();
    }
    case O_PAUSE2:
        if (tp >= OH_PAUSE_MS) ophase(O_RUN3, (int8_t)oh_dir);
        return 0.0f;
    case O_PAUSE3:
        if (tp >= OH_PAUSE_MS) ophase(O_CENTER, (int8_t)-oh_dir);
        return 0.0f;
    case O_CENTER:
        if (!oh_left) {
            if (!limit_pressed(oh_limA)) { oh_left = true; oh_t_rel = t_ms; }
            else if (tp > 3000u) { ohome_fail(5); return 0.0f; }
        } else if (t_ms - oh_t_rel >= oh_T[0] / 2u) {
            ohs = O_DONE;
            ev('O', O_DONE, (int32_t)(t_ms - t_mode), 0);
            go_idle();
            return 0.0f;
        }
        if (k >= 0 && k != oh_limA) { ohome_fail(1); return 0.0f; }
        return oh_duty();
    default:
        go_idle();
        return 0.0f;
    }
}

void control_tick(void)
{
    t_ms++;
    {
        uint32_t idr = GPIOA->IDR, lv = 0;
        for (int i = 0; i < 4; i++) {
            if (idr & tg_pin[i]) lv |= 1u << i;
            if (((lv ^ tg_last) >> i) & 1u) tg_cnt[i]++;
        }
        tg_last = lv;
    }
    enc_pend_update();
    limits_update();
    int32_t pos = enc_motor();

    /* velocidad: diferencia sobre una ventana de VWIN ms */
    int32_t old = pos_hist[ph_i];
    pos_hist[ph_i] = pos;
    ph_i = (ph_i + 1) % VWIN;
    vel = (float)(pos - old) * (1000.0f / VWIN);

    for (int i = 0; i < 2; i++) {
        bool p = limit_pressed(i);
        if (p != lim_prev[i]) { ev(p ? 'L' : 'R', i, pos, limit_dir(i)); lim_prev[i] = p; }
    }

    if (mode_req) {
        mode_req = false;
        mode = req_mode;
        t_mode = t_ms;
        log_cnt = g_par.log_div;
        vint = 0.0f;
        t_settle = 0;
        t_stall = t_ms;
        motor_enable(mode != MODE_IDLE);
        if (mode == MODE_HOME) {
            h_dir = g_par.hdir >= 0 ? 1 : -1;
            homed = false;
            phase(H_SEEK1, pos);
        }
        if (mode == MODE_RUN) {
            h_dir = g_par.hdir >= 0 ? 1 : -1;
            homed = false;
            rph = R_HOME;
            ev('P', R_HOME, 0, 0);
            phase(H_SEEK1, pos);
        }
        if (mode == MODE_SINE) pend_reset(pos, enc_pend());
        if (mode == MODE_OHOME) {
            oh_dir = g_par.hdir >= 0 ? 1 : -1;
            oh_T[0] = oh_T[1] = 0;
            ophase(O_SEEK1, (int8_t)oh_dir);
        }
    }

    float u = 0.0f, vref = 0.0f;
    uint32_t tm = t_ms - t_mode;
    switch (mode) {
    case MODE_IDLE:
        break;
    case MODE_OPEN:
        if (tm < g_par.open_ms) u = clampf(g_par.open_duty, g_par.umax);
        else if (tm > g_par.open_ms + g_par.open_tail) go_idle();
        break;
    case MODE_VEL:
        vref = g_par.vel_ref;
        if (tm < g_par.vel_ms) u = vel_loop(vref);
        else if (tm > g_par.vel_ms + 500u) go_idle();
        if (stalled(u, vref)) { ev('S', pos, 0, 0); go_idle(); u = 0.0f; }
        break;
    case MODE_GOTO: {
        int32_t e = g_par.goto_pos - pos;
        vref = clampf(g_par.kx * (float)e, g_par.vmax);
        u = vel_loop(vref);
        if (labs(e) <= g_par.tol && fabsf(vel) < 50.0f) {
            if (t_settle == 0) t_settle = t_ms;
            if (t_ms - t_settle >= SETTLE_MS) { ev('G', pos, e, 0); go_idle(); u = 0.0f; }
        } else t_settle = 0;
        if (tm > CENTER_TIMEOUT_MS) { ev('G', pos, e, 1); go_idle(); u = 0.0f; }
        break;
    }
    case MODE_HOME:
        u = home_step(pos, &vref);
        break;
    case MODE_OHOME:
        u = ohome_step();
        break;
    case MODE_SINE: {
        /* aceleración senoidal con arranque y parada suaves (200 ms) */
        float tt = (float)tm * 1e-3f, T = (float)g_par.sine_ms * 1e-3f, env = 1.0f;
        if (tt < 0.2f) env = tt / 0.2f;
        else if (tt > T - 0.2f) env = (T - tt) / 0.2f;
        if (env < 0.0f) env = 0.0f;
        float a = g_par.sine_a * env * sinf(6.2831853f * g_par.sine_f * tt);
        u = pend_accel_step(pos, enc_pend(), a, 4.0f, 3.0f);
        vref = pend_acmd() * 1000.0f;
        if (fabsf(pend_x()) > 0.12f || limit_raw(0) || limit_raw(1)) { ev('S', pos, 1, 0); go_idle(); u = 0.0f; }
        if (tm >= g_par.sine_ms) { go_idle(); u = 0.0f; }
        break;
    }
    case MODE_RUN:
        if (rph == R_HOME) {
            u = home_step(pos, &vref);
        } else if (rph == R_SETTLE) {
            /* carro frenado en el centro; espera a que la varilla deje de oscilar -> está abajo */
            int32_t pc = enc_pend();
            if (labs(pc - st_ref) > g_par.settle_cnt) { st_ref = pc; st_t0 = t_ms; }
            if (t_ms - st_t0 >= g_par.settle_ms) {
                enc_pend_zero();
                pend_reset(pos, 0);
                ps_prev = pend_state();
                rph = R_CTRL;
                log_cnt = g_par.run_log_div;
                t_mode = t_ms;
                ev('P', R_CTRL, pos, 0);
            } else if (t_ms - st_begin > SETTLE_TIMEOUT_MS) {
                ev('P', 99, pc, 0);
                go_idle();
            }
        } else if (rph == R_CTRL) {
            if (limit_raw(0) || limit_raw(1)) {          /* nunca debería llegar a un final */
                ev('Q', PS_FAULT, pos, 32767);
                go_idle();
                break;
            }
            u = pend_step(pos, enc_pend());
            pstate_t ps = pend_state();
            if (ps != ps_prev) {
                ev('Q', ps, pos, (int32_t)(pend_theta() * 57.2958f * 10.0f));
                ps_prev = ps;
            }
            if (ps == PS_FAULT) { go_idle(); u = 0.0f; }
            vref = pend_acmd() * 1000.0f;           /* en el log: aceleración pedida en mm/s^2 */
        }
        break;
    }
    float ua = motor_set(u);
    /* si el final bloquea el duty, el integrador no debe seguir creciendo */
    if (u != 0.0f && ua == 0.0f) vint = 0.0f;

    uint8_t st4 = (mode == MODE_OHOME) ? (uint8_t)ohs : (uint8_t)hs;
    if (mode == MODE_RUN && rph == R_SETTLE) st4 = 8;
    if (mode == MODE_RUN && rph == R_CTRL) st4 = (uint8_t)(8 + pend_state());   /* 9 swing, 10 equilibrio, 11 fallo, 12 frenado */
    uint8_t fl = (limit_pressed(0) ? 1u : 0u) | (limit_pressed(1) ? 2u : 0u) | (uint8_t)(st4 << 4);
    if (mode != MODE_IDLE) push_sample(pos, vref, ua, fl);
    if (t_ms % 500u == 0) HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
}
