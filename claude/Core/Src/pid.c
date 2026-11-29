#include "pid.h"

void pid_reset(pid_ctrl_t *p, float y)
{
    p->integ = 0.0f;
    p->deriv = 0.0f;
    p->vel = 0.0f;
    p->y_prev = y;
    p->first = 1;
}

/* PID paralelo discreto:
 *  - P sobre el error, I por Euler hacia atrás con antiwindup por integración condicional,
 *  - D sobre la medida (sin "derivative kick" en los escalones), filtrada con 1er orden
 *    (Euler hacia atrás): D_k = a D_{k-1} - Kd (1-a) (y_k - y_{k-1}) / Ts,
 *    a = Tf / (Tf + Ts).
 *  - Compensación de rozamiento seco fuera de una banda de error.
 *  - Zona de integración: el integrador sólo actúa cerca de la consigna.
 *  - Banda muerta alrededor de la consigna. */
float pid_update(pid_ctrl_t *p, float r, float y)
{
    float e = r - y;
    if (p->first) { p->y_prev = y; p->first = 0; }

    float a = p->tf / (p->tf + p->ts);
    float dy = (y - p->y_prev) / p->ts;
    p->deriv = a * p->deriv - p->kd * (1.0f - a) * dy;
    const float av = 0.02f / (0.02f + p->ts);           /* velocidad filtrada (20 ms) */
    p->vel = av * p->vel + (1.0f - av) * dy;
    p->y_prev = y;

    /* Banda muerta: cerca de la consigna se mantiene sólo el par acumulado en el integrador
     * (congelado). Sin P/D/ff no hay "patadas" por la cuantización del encoder, y el término
     * integral sostiene el eje contra el cogging/rozamiento, evitando el ciclo límite. */
    if (e < p->dband && e > -p->dband) {
        float u = p->integ;
        if (u > p->umax) u = p->umax;
        if (u < -p->umax) u = -p->umax;
        return u;
    }

    float ff = 0.0f;
    if (e > p->fband) ff = p->ffric;
    else if (e < -p->fband) ff = -p->ffric;

    float u_unsat = p->kp * e + p->integ + p->deriv + ff;
    float u = u_unsat;
    if (u > p->umax) u = p->umax;
    if (u < -p->umax) u = -p->umax;

    /* Integra sólo si no estamos saturados o si integrar nos saca de la saturación */
    float di = p->ki * e * p->ts;
    int in_zone = (p->izone <= 0.0f) || (e < p->izone && e > -p->izone);
    if (p->vstall > 0.0f && (p->vel > p->vstall || p->vel < -p->vstall)) in_zone = 0;
    if (in_zone && (u == u_unsat || (u_unsat > 0.0f && di < 0.0f) || (u_unsat < 0.0f && di > 0.0f)))
        p->integ += di;

    return u;
}
