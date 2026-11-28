#ifndef PID_H
#define PID_H

typedef struct {
    float kp, ki, kd;     /* unidades: duty/rad, duty/(rad*s), duty*s/rad */
    float tf;             /* constante de tiempo del filtro derivativo [s] */
    float ts;             /* periodo de muestreo [s] */
    float umax;           /* saturación |u| */
    float ffric;          /* compensación de rozamiento seco (duty) */
    float fband;          /* error [rad] por debajo del cual no se aplica ffric */
    /* estado */
    float integ, deriv, y_prev;
    int   first;
} pid_ctrl_t;

void  pid_reset(pid_ctrl_t *p, float y);
float pid_update(pid_ctrl_t *p, float r, float y);
#endif
