#ifndef PENDULUM_H
#define PENDULUM_H
#include <stdint.h>

/*
 * Energy swing-up + LQR balance. 1:1 port of tools/sim/ctrl.py (validated in simulation).
 * Control input: cart acceleration (m/s^2); an inner loop turns it into a duty using the
 * identified cart model. Angles: phi measured from the hanging position (encoder direction),
 * theta = phi - pi wrapped to (-pi, pi], 0 = upright.
 */

typedef enum { PS_SWING = 1, PS_BALANCE = 2, PS_FAULT = 3, PS_BRAKE = 4 } pstate_t;

typedef struct {
    float k[5];
    float k2[5];         /* gains right after the catch */
    uint32_t k2_ms;      /* transition length (0 = none) */
    float xi_max;
    int   notch_on;      /* notch on the balance acceleration */
    float kv, umax;
    int   fc_mode;
    float fc_k, fc_v, fc_vst, dith_a;
    uint32_t dith_ms;
    float ke, e_ref, e_step, e_max, a_swing, kpx_sw, kdx_sw, x_soft, kick_a;
    uint32_t kick_ms;
    float th_catch, w_catch, th_lost, a_bal, x_fault;
    /* recovery: if the cart could not stop before x_stop, brake (PS_BRAKE) and go back to the
     * swing-up; only catch if the predicted stop point is within x_catch */
    int   brk_on;
    float x_stop, a_stop, a_brk, k_brk, v_brk_end, x_catch;
} pgains_t;

extern volatile pgains_t g_pg;

void     pend_gains_default(void);
void     pend_reset(int32_t xc, int32_t pc);   /* pc = 0 with the pendulum hanging at rest */
float    pend_step(int32_t xc, int32_t pc);    /* one 1 ms tick; returns the duty */
float    pend_accel_step(int32_t xc, int32_t pc, float a, float kp, float kd);   /* identification */
pstate_t pend_state(void);
float    pend_theta(void);    /* rad */
float    pend_omega(void);    /* rad/s */
float    pend_x(void);        /* m */
float    pend_acmd(void);     /* m/s^2 */
float    pend_energy(void);
uint8_t  pend_fault_reason(void);   /* 1: |x| > x_fault */
int      pend_param_set(const char *name, float v);   /* 0 si existe */
#endif
