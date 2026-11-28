#include "pid.h"

void pid_reset(pid_ctrl_t *p, float y)
{
    p->integ = 0.0f;
    p->deriv = 0.0f;
    p->y_prev = y;
    p->first = 1;
}

/* PID paralelo discreto:
 *  - P sobre el error, I por Euler hacia atrás con antiwindup por integración condicional,
 *  - D sobre la medida (sin "derivative kick" en los escalones), filtrada con 1er orden
 *    (Euler hacia atrás): D_k = a D_{k-1} - Kd (1-a) (y_k - y_{k-1}) / Ts,
 *    a = Tf / (Tf + Ts).
 *  - Compensación de rozamiento seco fuera de una banda de error. */
float pid_update(pid_ctrl_t *p, float r, float y)
{
    float e = r - y;
    if (p->first) { p->y_prev = y; p->first = 0; }

    float a = p->tf / (p->tf + p->ts);
    p->deriv = a * p->deriv - p->kd * (1.0f - a) * (y - p->y_prev) / p->ts;
    p->y_prev = y;

    float ff = 0.0f;
    if (e > p->fband) ff = p->ffric;
    else if (e < -p->fband) ff = -p->ffric;

    float u_unsat = p->kp * e + p->integ + p->deriv + ff;
    float u = u_unsat;
    if (u > p->umax) u = p->umax;
    if (u < -p->umax) u = -p->umax;

    /* Integra sólo si no estamos saturados o si integrar nos saca de la saturación */
    float di = p->ki * e * p->ts;
    if (u == u_unsat || (u_unsat > 0.0f && di < 0.0f) || (u_unsat < 0.0f && di > 0.0f))
        p->integ += di;

    return u;
}
