#ifndef MOTOR_H
#define MOTOR_H
#include <stdint.h>
#include <stdbool.h>

/*
 * Motor + finales de carrera.
 *
 * Seguridad: con un final de carrera pulsado, motor_set() bloquea el sentido que lleva hacia él.
 * El sentido que lleva a cada final de carrera no se conoce a priori: se aprende la primera vez
 * que se pulsa (es el signo del último duty aplicado). Mientras no se conozca, un final pulsado
 * bloquea los dos sentidos. Además la EXTI frena el puente en cuanto sube el pin, sin esperar
 * al siguiente tick.
 */

void    motor_enable(bool en);
float   motor_set(float u);          /* u en [-1, 1]; devuelve el duty realmente aplicado */

void    limits_init(void);
void    limits_update(void);         /* en cada tick: antirrebote y aprendizaje del sentido */
bool    limit_raw(int i);            /* i = 0 (LIM1, PA6) o 1 (LIM2, PA7): nivel del pin */
bool    limit_pressed(int i);        /* nivel con antirrebote */
int8_t  limit_dir(int i);            /* +1/-1: signo de u que lleva hacia ese final; 0 = desconocido */
void    limit_set_dir(int i, int8_t d);
void    limit_exti(int i);           /* llamada desde la EXTI */
uint32_t limit_events(int i);        /* nº de pulsaciones (con antirrebote) */

int32_t enc_motor(void);             /* cuentas x4 del encoder del motor (32 bits) */
void    enc_motor_set(int32_t v);
int32_t enc_pend(void);              /* cuentas x4 del encoder del péndulo (extendido a 32 bits) */
void    enc_pend_update(void);       /* en cada tick: extiende el contador de 16 bits */
void    enc_pend_zero(void);
#endif
