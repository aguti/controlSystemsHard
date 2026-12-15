#ifndef PENDULUM_H
#define PENDULUM_H
#include <stdint.h>

/*
 * Swing-up por energía + equilibrio LQR. Réplica 1:1 de tools/sim/ctrl.py (validado en simulación).
 * Entrada de control: aceleración del carro (m/s^2); un lazo interno la convierte en duty con el
 * modelo identificado del carro. Ángulos: phi desde la posición colgando (sentido del encoder),
 * theta = phi - pi envuelto a (-pi, pi], 0 = arriba.
 */

typedef enum { PS_SWING = 1, PS_BALANCE = 2, PS_FAULT = 3, PS_BRAKE = 4 } pstate_t;

typedef struct {
    float k[5];
    float k2[5];         /* ganancias tras la captura */
    uint32_t k2_ms;      /* duración de la transición (0 = sin) */
    float xi_max;
    int   notch_on;      /* notch sobre la aceleración en equilibrio */
    float kv, umax;
    int   fc_mode;
    float fc_k, fc_v, fc_vst, dith_a;
    uint32_t dith_ms;
    float ke, e_ref, e_step, e_max, a_swing, kpx_sw, kdx_sw, x_soft, kick_a;
    uint32_t kick_ms;
    float th_catch, w_catch, th_lost, a_bal, x_fault;
    /* recuperación: si el carro no podría pararse antes de x_stop, se frena (PS_BRAKE) y se vuelve
     * al swing-up; sólo se captura si el punto de parada previsto está dentro de x_catch */
    int   brk_on;
    float x_stop, a_stop, a_brk, k_brk, v_brk_end, x_catch;
} pgains_t;

extern volatile pgains_t g_pg;

void     pend_gains_default(void);
void     pend_reset(int32_t xc, int32_t pc);   /* pc = 0 con el péndulo colgando en reposo */
float    pend_step(int32_t xc, int32_t pc);    /* un tick de 1 ms; devuelve el duty */
float    pend_accel_step(int32_t xc, int32_t pc, float a, float kp, float kd);   /* identificación */
pstate_t pend_state(void);
float    pend_theta(void);    /* rad */
float    pend_omega(void);    /* rad/s */
float    pend_x(void);        /* m */
float    pend_acmd(void);     /* m/s^2 */
float    pend_energy(void);
uint8_t  pend_fault_reason(void);   /* 1: |x| > x_fault */
int      pend_param_set(const char *name, float v);   /* 0 si existe */
#endif
