#include "pendulum.h"
#include "pend_gains.h"
#include <math.h>
#include <string.h>

#define PI_F 3.14159265f

volatile pgains_t g_pg;

static pstate_t state;
static uint32_t t_state;
static float xh, vh, ph, wh;          /* observadores: x (m), v (m/s), phi (rad), omega (rad/s) */
static float vref;                    /* lazo interno, cuentas/s */
static float a_prev, a_cmd, energy, e_adapt, w_last, th_cur;
static uint8_t fault_reason;
static float xi;                      /* integral de x en equilibrio (m·s) */
static float nz0, nz1;                /* estado del notch (biquad DF2T) */

static void notch_reset(float y)      /* régimen permanente con entrada constante y (ganancia DC = 1) */
{
    nz1 = PG_NB2 * y - PG_NA2 * y;
    nz0 = PG_NB1 * y - PG_NA1 * y + nz1;
}

static float notch_step(float x)
{
    float y = PG_NB0 * x + nz0;
    nz0 = PG_NB1 * x - PG_NA1 * y + nz1;
    nz1 = PG_NB2 * x - PG_NA2 * y;
    return y;
}

static inline float satf(float x, float m) { return x > m ? m : (x < -m ? -m : x); }

void pend_gains_default(void)
{
    g_pg.k[0] = PG_K0; g_pg.k[1] = PG_K1; g_pg.k[2] = PG_K2; g_pg.k[3] = PG_K3; g_pg.k[4] = PG_K4;
    g_pg.k2[0] = PG_K2_0; g_pg.k2[1] = PG_K2_1; g_pg.k2[2] = PG_K2_2; g_pg.k2[3] = PG_K2_3; g_pg.k2[4] = PG_K2_4;
    g_pg.k2_ms = PG_K2_MS;
    g_pg.xi_max = PG_XI_MAX;
    g_pg.notch_on = PG_NOTCH_ON;
    g_pg.kv = PG_KV; g_pg.umax = PG_UMAX;
    g_pg.fc_mode = PG_FC_MODE; g_pg.fc_k = PG_FC_K; g_pg.fc_v = PG_FC_V; g_pg.fc_vst = PG_FC_VST;
    g_pg.dith_a = PG_DITH_A; g_pg.dith_ms = PG_DITH_MS;
    g_pg.ke = PG_KE; g_pg.e_ref = PG_E_REF; g_pg.e_step = PG_E_STEP; g_pg.e_max = PG_E_MAX;
    g_pg.a_swing = PG_A_SWING; g_pg.kpx_sw = PG_KPX_SW; g_pg.kdx_sw = PG_KDX_SW;
    g_pg.x_soft = PG_X_SOFT; g_pg.kick_a = PG_KICK_A; g_pg.kick_ms = PG_KICK_MS;
    g_pg.th_catch = PG_TH_CATCH; g_pg.w_catch = PG_W_CATCH; g_pg.th_lost = PG_TH_LOST;
    g_pg.a_bal = PG_A_BAL; g_pg.x_fault = PG_X_FAULT;
    g_pg.brk_on = PG_BRK_ON; g_pg.x_stop = PG_X_STOP; g_pg.a_stop = PG_A_STOP; g_pg.a_brk = PG_A_BRK;
    g_pg.k_brk = PG_K_BRK; g_pg.v_brk_end = PG_V_BRK_END; g_pg.x_catch = PG_X_CATCH;
}

void pend_reset(int32_t xc, int32_t pc)
{
    xh = (float)xc / PG_CNT_PER_M; vh = 0.0f;
    ph = (float)pc * PG_RAD_PER_CNT; wh = 0.0f;
    vref = 0.0f; a_prev = 0.0f; a_cmd = 0.0f;
    state = PS_SWING; t_state = 0;
    e_adapt = g_pg.e_ref; w_last = 0.0f;
    fault_reason = 0;
    xi = 0.0f;
}

static void observe(int32_t xc, int32_t pc)
{
    const float ts = PG_TS, a = a_prev;
    /* carro: doble integrador con la aceleración pedida como entrada */
    float xp = xh + ts * vh + 0.5f * ts * ts * a;
    float vp = vh + ts * a;
    float e = (float)xc / PG_CNT_PER_M - xp;
    xh = xp + PG_LX1 * e;
    vh = vp + PG_LX2 * e;
    /* péndulo: modelo no lineal como predictor */
    float alpha = -PG_W0 * PG_W0 * sinf(ph) - PG_C_VISC * wh - PG_B * a * cosf(ph);
    float pp = ph + ts * wh + 0.5f * ts * ts * alpha;
    float wp = wh + ts * alpha;
    e = (float)pc * PG_RAD_PER_CNT - pp;
    ph = pp + PG_LP1 * e;
    wh = wp + PG_LP2 * e;
}

static float swing(float th, float w)
{
    const volatile pgains_t *g = &g_pg;
    float a;
    energy = 0.5f * w * w + PG_W0 * PG_W0 * (cosf(th) - 1.0f);   /* 0 arriba, -2 w0^2 abajo */
    /* energía objetivo adaptativa: si se da la vuelta en la mitad superior sin capturarse, sube */
    if (w * w_last < 0.0f && fabsf(th) < 0.5f * PI_F) {
        e_adapt += g->e_step;
        if (e_adapt > g->e_max) e_adapt = g->e_max;
    }
    w_last = w;
    float e_ref = e_adapt * 2.0f * PG_W0 * PG_W0;
    if (t_state < g->kick_ms && fabsf(w) < 0.5f) {
        a = g->kick_a;                                   /* empujón inicial desde el reposo */
    } else {
        a = g->ke * (e_ref - energy) * PG_B * w * cosf(th);   /* dE/dt = w (b a cos th - roz.) */
        a = satf(a, g->a_swing);
    }
    a += -g->kpx_sw * xh - g->kdx_sw * vh;               /* centrado del carro */
    if ((xh > g->x_soft && a > 0.0f) || (xh < -g->x_soft && a < 0.0f))
        a = -g->kpx_sw * 3.0f * (xh - copysignf(g->x_soft, xh)) - g->kdx_sw * vh;
    return satf(a, g->a_swing);
}

static float balance(float th, float w)
{
    const volatile pgains_t *g = &g_pg;
    xi = satf(xi + PG_TS * xh, g->xi_max);       /* integral de x: compensa el error del cero del ángulo */
    float k[5];
    for (int i = 0; i < 5; i++) k[i] = g->k[i];
    if (t_state < g->k2_ms) {            /* tras la captura: rígidas -> nominales */
        float f = (float)t_state / (float)g->k2_ms;
        for (int i = 0; i < 5; i++) k[i] = f * g->k[i] + (1.0f - f) * g->k2[i];
    }
    float a = -(k[0] * xh + k[1] * vh + k[2] * th + k[3] * w + k[4] * xi);
    return satf(a, g->a_bal);
}

/* Lazo interno: aceleración pedida -> duty, con el modelo del carro invertido + realimentación de v */
static float accel_to_duty(float a)
{
    float ac = a * PG_CNT_PER_M;
    float vmeas = vh * PG_CNT_PER_M;
    vref += PG_TS * ac;
    float ufc;
    if (g_pg.fc_mode == 0) {
        ufc = PG_U0_CART * tanhf(vref / 100.0f);
    } else {   /* consciente del estático: rozamiento dinámico (Stribeck) + pico estático cerca de v = 0 */
        float av = fabsf(vmeas);
        float uf = PG_U0_CART - (PG_U0_CART - PG_UK0_CART) * expf(-av / PG_VS_CART)
                 + (PG_US_CART - PG_UK0_CART) * expf(-av / g_pg.fc_vst);
        ufc = g_pg.fc_k * tanhf(vref / g_pg.fc_v) * uf;
    }
    float u = (PG_TAU_CART * ac + vref) / PG_K_CART + ufc + g_pg.kv * (vref - vmeas);
    if (state == PS_BALANCE && g_pg.dith_a > 0.0f)
        u += ((t_state / g_pg.dith_ms) & 1u) ? g_pg.dith_a : -g_pg.dith_a;
    if (fabsf(u) > g_pg.umax) {          /* anti-windup: la referencia sigue a la medida */
        u = satf(u, g_pg.umax);
        vref = vmeas;
    }
    return u;
}

float pend_step(int32_t xc, int32_t pc)
{
    const volatile pgains_t *g = &g_pg;
    observe(xc, pc);
    float th = remainderf(ph - PI_F, 2.0f * PI_F);
    float w = wh;
    th_cur = th;
    t_state++;

    /* punto donde se pararía el carro frenando con a_stop */
    float x_pred = xh + vh * fabsf(vh) / (2.0f * g->a_stop);
    if (state != PS_FAULT && fabsf(xh) > g->x_fault) { state = PS_FAULT; fault_reason = 1; }
    if (state == PS_SWING) {
        if (fabsf(th) < g->th_catch && fabsf(w) < g->w_catch && (!g->brk_on || fabsf(x_pred) < g->x_catch)) {
            state = PS_BALANCE; t_state = 0; xi = 0.0f;
            notch_reset(a_prev);
        }
    } else if (state == PS_BALANCE) {
        if (g->brk_on && (fabsf(x_pred) > g->x_stop || fabsf(th) > g->th_lost)) { state = PS_BRAKE; t_state = 0; }
        else if (fabsf(th) > g->th_lost) { state = PS_SWING; t_state = 0; e_adapt = g->e_ref; w_last = 0.0f; }
    } else if (state == PS_BRAKE) {
        if (fabsf(vh) < g->v_brk_end) { state = PS_SWING; t_state = 0; e_adapt = g->e_ref; w_last = 0.0f; }
    }

    float a;
    if (state == PS_SWING) a = swing(th, w);
    else if (state == PS_BALANCE) {
        a = balance(th, w);
        if (g->notch_on) a = satf(notch_step(a), g->a_bal);
    }
    else if (state == PS_BRAKE) a = satf(-g->k_brk * vh, g->a_brk);
    else { a_cmd = 0.0f; a_prev = 0.0f; return 0.0f; }
    a_cmd = a;
    float u = accel_to_duty(a);
    a_prev = a;
    return u;
}

/* Identificación: sigue una aceleración dada (m/s^2) con el lazo interno, más un centrado suave
 * del carro (sólo actúa a baja frecuencia). Usa los mismos observadores que el control. */
float pend_accel_step(int32_t xc, int32_t pc, float a, float kp, float kd)
{
    observe(xc, pc);
    th_cur = remainderf(ph - PI_F, 2.0f * PI_F);
    a += -kp * xh - kd * vh;
    a_cmd = a;
    float u = accel_to_duty(a);
    a_prev = a;
    return u;
}

pstate_t pend_state(void) { return state; }
float pend_theta(void) { return th_cur; }
float pend_omega(void) { return wh; }
float pend_x(void) { return xh; }
float pend_acmd(void) { return a_cmd; }
float pend_energy(void) { return energy; }
uint8_t pend_fault_reason(void) { return fault_reason; }

int pend_param_set(const char *n, float v)
{
    volatile pgains_t *g = &g_pg;
    if (!strcmp(n, "k0")) g->k[0] = v;
    else if (!strcmp(n, "k1")) g->k[1] = v;
    else if (!strcmp(n, "k2")) g->k[2] = v;
    else if (!strcmp(n, "k3")) g->k[3] = v;
    else if (!strcmp(n, "k4")) g->k[4] = v;
    else if (!strcmp(n, "ximax")) g->xi_max = v;
    else if (!strcmp(n, "notch")) g->notch_on = v != 0.0f;
    else if (!strcmp(n, "k2ms") && v >= 0.0f) g->k2_ms = (uint32_t)v;
    else if (!strcmp(n, "fcmode")) g->fc_mode = (int)v;
    else if (!strcmp(n, "fck")) g->fc_k = v;
    else if (!strcmp(n, "fcv") && v > 0.0f) g->fc_v = v;
    else if (!strcmp(n, "fcvst") && v > 0.0f) g->fc_vst = v;
    else if (!strcmp(n, "dith") && v >= 0.0f && v <= 0.1f) g->dith_a = v;
    else if (!strcmp(n, "dithms") && v >= 1.0f) g->dith_ms = (uint32_t)v;
    else if (!strcmp(n, "kv")) g->kv = v;
    else if (!strcmp(n, "umax") && v > 0.0f && v <= 1.0f) g->umax = v;
    else if (!strcmp(n, "ke")) g->ke = v;
    else if (!strcmp(n, "eref")) g->e_ref = v;
    else if (!strcmp(n, "estep")) g->e_step = v;
    else if (!strcmp(n, "emax")) g->e_max = v;
    else if (!strcmp(n, "aswing")) g->a_swing = v;
    else if (!strcmp(n, "kpx")) g->kpx_sw = v;
    else if (!strcmp(n, "kdx")) g->kdx_sw = v;
    else if (!strcmp(n, "xsoft")) g->x_soft = v;
    else if (!strcmp(n, "kick")) g->kick_a = v;
    else if (!strcmp(n, "kickms")) g->kick_ms = (uint32_t)v;
    else if (!strcmp(n, "thcatch")) g->th_catch = v * PI_F / 180.0f;   /* en grados */
    else if (!strcmp(n, "wcatch")) g->w_catch = v;
    else if (!strcmp(n, "thlost")) g->th_lost = v * PI_F / 180.0f;     /* en grados */
    else if (!strcmp(n, "abal")) g->a_bal = v;
    else if (!strcmp(n, "xfault") && v > 0.0f && v < 0.21f) g->x_fault = v;
    else if (!strcmp(n, "brk")) g->brk_on = v != 0.0f;
    else if (!strcmp(n, "xstop") && v > 0.0f && v < 0.21f) g->x_stop = v;
    else if (!strcmp(n, "astop") && v > 0.5f) g->a_stop = v;
    else if (!strcmp(n, "abrk") && v > 0.0f) g->a_brk = v;
    else if (!strcmp(n, "kbrk") && v > 0.0f) g->k_brk = v;
    else if (!strcmp(n, "vbrk") && v > 0.0f) g->v_brk_end = v;
    else if (!strcmp(n, "xcatch") && v > 0.0f && v < 0.21f) g->x_catch = v;
    else return -1;
    return 0;
}
