#ifndef CONTROL_H
#define CONTROL_H
#include <stdint.h>
#include <stdbool.h>
#include "pid.h"

typedef enum { MODE_IDLE = 0, MODE_OPEN, MODE_PID, MODE_ENB } ctrl_mode_t;

typedef struct {
    uint32_t t_ms;
    float    ref;      /* cuentas */
    int32_t  pos;      /* cuentas */
    int16_t  u_m;      /* duty x1000 */
    uint8_t  flags;    /* bit0: EN/OCD A leído alto, bit1: EN B activo */
} sample_t;

typedef struct {
    pid_ctrl_t pid;
    float    step_counts;   /* incremento de consigna por escalón (cuentas) */
    uint32_t period_ms;     /* periodo entre escalones */
    float    open_duty;
    uint32_t open_ms;
    uint32_t log_div;       /* 0 = sin log, N = una muestra cada N ticks */
} ctrl_params_t;

extern volatile ctrl_params_t g_par;

void        control_init(void);
void        control_tick(void);           /* llamada desde la ISR a 1 kHz */
void        control_set_mode(ctrl_mode_t m);
ctrl_mode_t control_mode(void);
bool        control_pop_sample(sample_t *s);
uint32_t    control_dropped(void);
bool        control_take_fault(void);
#endif
