#ifndef MOTOR_H
#define MOTOR_H
#include <stdint.h>
#include <stdbool.h>

/*
 * Motor + limit switches.
 *
 * Safety: while a limit switch is pressed, motor_set() blocks the direction that leads into it.
 * The direction leading to each switch is not known beforehand: it is learned the first time the
 * switch is pressed (sign of the last applied duty). Until it is known, a pressed switch blocks
 * both directions. In addition, the EXTI brakes the bridge as soon as the pin rises, without
 * waiting for the next tick.
 */

void    motor_enable(bool en);
float   motor_set(float u);          /* u in [-1, 1]; returns the duty actually applied */

void    limits_init(void);
void    limits_update(void);         /* every tick: debounce and direction learning */
bool    limit_raw(int i);            /* i = 0 (LIM1, PA6) or 1 (LIM2, PA7): raw pin level */
bool    limit_pressed(int i);        /* debounced level */
int8_t  limit_dir(int i);            /* +1/-1: sign of u that drives into that switch; 0 = unknown */
void    limit_set_dir(int i, int8_t d);
void    limit_exti(int i);           /* called from the EXTI */
uint32_t limit_events(int i);        /* number of (debounced) presses */

int32_t enc_motor(void);             /* motor encoder x4 counts (32 bits) */
void    enc_motor_set(int32_t v);
int32_t enc_pend(void);              /* pendulum encoder x4 counts (extended to 32 bits) */
void    enc_pend_update(void);       /* every tick: extends the 16-bit counter */
void    enc_pend_zero(void);
#endif
