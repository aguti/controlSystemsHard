#ifndef CONTROL_H
#define CONTROL_H
#include <stdint.h>
#include <stdbool.h>

typedef enum { MODE_IDLE = 0, MODE_OPEN, MODE_VEL, MODE_GOTO, MODE_HOME, MODE_OHOME, MODE_RUN, MODE_SINE } ctrl_mode_t;

typedef enum {
    H_NONE = 0, H_SEEK1, H_BACK1, H_SEEK2, H_BACK2, H_CENTER, H_DONE, H_FAIL
} home_state_t;

typedef struct {
    uint32_t t_ms;
    int32_t  pos;      /* cuentas encoder motor */
    int32_t  pend;     /* cuentas encoder péndulo */
    int16_t  vref;     /* cuentas/s */
    int16_t  vel;      /* cuentas/s */
    int16_t  u_m;      /* duty aplicado x1000 */
    uint8_t  flags;    /* bit0 LIM1, bit1 LIM2, bits4..7 estado del homing */
} sample_t;

typedef struct {
    float    umax;        /* duty máximo permitido en todos los modos */
    float    kvp, kvi;    /* PI de velocidad (duty por cuenta/s, duty por cuenta) */
    float    kx;          /* lazo externo de posición: vref = kx * error (1/s) */
    float    vhome;       /* velocidad de búsqueda de topes (cuentas/s) */
    float    vmax;        /* velocidad máxima en GOTO (cuentas/s) */
    int32_t  backoff;     /* cuentas que se aleja tras soltar un final */
    int32_t  tol;         /* tolerancia de posición (cuentas) */
    int8_t   hdir;        /* sentido inicial del homing (+1/-1) */
    float    open_duty;
    uint32_t open_ms;
    uint32_t open_tail;   /* ms que sigue registrando (motor frenado) tras el pulso */
    float    vel_ref;
    uint32_t vel_ms;
    int32_t  goto_pos;
    uint32_t log_div;     /* 0 = sin log, N = una muestra cada N ticks */
    float    oh_duty;     /* duty del homing en lazo abierto */
    uint32_t oh_timeout;  /* tiempo máximo de cada tramo (ms) */
    uint32_t settle_ms;   /* tiempo que el péndulo debe estar quieto antes de arrancar */
    int32_t  settle_cnt;  /* "quieto" = no se mueve más de esto (cuentas) */
    uint32_t run_log_div; /* log durante el control */
    float    sine_a;      /* modo SINE: amplitud de aceleración (m/s^2) */
    float    sine_f;      /* frecuencia (Hz) */
    uint32_t sine_ms;     /* duración */
} ctrl_params_t;

/* Homing en lazo abierto (sin encoder): sólo finales de carrera y tiempos */
typedef enum {
    O_NONE = 0, O_SEEK1, O_PAUSE1, O_RUN2, O_PAUSE2, O_RUN3, O_PAUSE3, O_CENTER, O_DONE, O_FAIL
} ohome_state_t;

/* Fases del modo RUN: homing -> espera a que el péndulo esté quieto -> control */
typedef enum { R_NONE = 0, R_HOME, R_SETTLE, R_CTRL } run_phase_t;

typedef struct { char code; int32_t a, b, c; } event_t;

extern volatile ctrl_params_t g_par;

void        control_init(void);
void        control_tick(void);           /* llamada desde la ISR a 1 kHz */
void        control_set_mode(ctrl_mode_t m);
ctrl_mode_t control_mode(void);
home_state_t control_home_state(void);
bool        control_pop_sample(sample_t *s);
bool        control_pop_event(event_t *e);
uint32_t    control_dropped(void);
int32_t     control_travel(int i);        /* posición de cada final tras el homing (cuentas) */
bool        control_homed(void);
ohome_state_t control_ohome_state(void);
uint32_t    control_otravel(int k);        /* tiempo de recorrido medido (ms): k=0 A->B, k=1 B->A */
uint32_t    control_toggles(int i);        /* conmutaciones de PA0, PA1, PA8, PA9 */
uint32_t    control_pinlevels(void);
void        control_toggles_zero(void);
run_phase_t control_run_phase(void);
#endif
