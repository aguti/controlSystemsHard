#ifndef MOTOR_H
#define MOTOR_H
#include <stdint.h>
#include <stdbool.h>

void    motor_enable(bool en);
void    motor_set(float u);          /* u en [-1, 1] (ciclo de trabajo con signo) */
bool    motor_fault(void);           /* true si el L6206 ha bajado EN/OCD (sobrecorriente/térmico) */
int32_t encoder_read(void);          /* cuentas x4 (32 bits con signo) */
void    encoder_zero(void);
#endif
