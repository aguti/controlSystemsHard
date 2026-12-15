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
    int32_t  pos;      /* motor encoder counts */
    int32_t  pend;     /* pendulum encoder counts */
    int16_t  vref;     /* counts/s */
    int16_t  vel;      /* counts/s */
    int16_t  u_m;      /* applied duty x1000 */
    uint8_t  flags;    /* bit0 LIM1, bit1 LIM2, bits4..7 homing/run state */
} sample_t;

typedef struct {
    float    umax;        /* maximum duty allowed in every mode */
    float    kvp, kvi;    /* velocity PI (duty per count/s, duty per count) */
    float    kx;          /* outer position loop: vref = kx * error (1/s) */
    float    vhome;       /* end-stop search speed (counts/s) */
    float    vmax;        /* maximum speed in GOTO (counts/s) */
    int32_t  backoff;     /* counts to back off after releasing a limit switch */
    int32_t  tol;         /* position tolerance (counts) */
    int8_t   hdir;        /* initial homing direction (+1/-1) */
    float    open_duty;
    uint32_t open_ms;
    uint32_t open_tail;   /* ms of logging after the pulse (motor braked) */
    float    vel_ref;
    uint32_t vel_ms;
    int32_t  goto_pos;
    uint32_t log_div;     /* 0 = no log, N = one sample every N ticks */
    float    oh_duty;     /* open-loop homing duty */
    uint32_t oh_timeout;  /* maximum time of each leg (ms) */
    uint32_t settle_ms;   /* time the pendulum must be still before starting */
    int32_t  settle_cnt;  /* "still" = moves no more than this (counts) */
    uint32_t run_log_div; /* log divider during control */
    float    sine_a;      /* SINE mode: acceleration amplitude (m/s^2) */
    float    sine_f;      /* frequency (Hz) */
    uint32_t sine_ms;     /* duration */
} ctrl_params_t;

/* Open-loop homing (no encoder): limit switches and timing only */
typedef enum {
    O_NONE = 0, O_SEEK1, O_PAUSE1, O_RUN2, O_PAUSE2, O_RUN3, O_PAUSE3, O_CENTER, O_DONE, O_FAIL
} ohome_state_t;

/* RUN mode phases: homing -> wait for the pendulum to be still -> control */
typedef enum { R_NONE = 0, R_HOME, R_SETTLE, R_CTRL } run_phase_t;

typedef struct { char code; int32_t a, b, c; } event_t;

extern volatile ctrl_params_t g_par;

void        control_init(void);
void        control_tick(void);           /* called from the 1 kHz ISR */
void        control_set_mode(ctrl_mode_t m);
ctrl_mode_t control_mode(void);
home_state_t control_home_state(void);
bool        control_pop_sample(sample_t *s);
bool        control_pop_event(event_t *e);
uint32_t    control_dropped(void);
int32_t     control_travel(int i);        /* position of each limit switch after homing (counts) */
bool        control_homed(void);
ohome_state_t control_ohome_state(void);
uint32_t    control_otravel(int k);        /* measured travel time (ms): k=0 A->B, k=1 B->A */
uint32_t    control_toggles(int i);        /* edge counts of PA0, PA1, PA8, PA9 */
uint32_t    control_pinlevels(void);
void        control_toggles_zero(void);
run_phase_t control_run_phase(void);
#endif
