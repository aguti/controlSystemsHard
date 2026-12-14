#include "motor.h"
#include "board.h"

static bool enabled;

void motor_enable(bool en)
{
    enabled = en;
    motor_set(0.0f);
    HAL_GPIO_WritePin(ENA_PORT, ENA_PIN, en ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* Signo-magnitud: un IN con PWM y el otro a 0. Con ambos a 0 el L6206 frena
 * (low-sides on), lo que da una respuesta prácticamente lineal con el duty. */
void motor_set(float u)
{
    if (u > 1.0f) u = 1.0f;
    if (u < -1.0f) u = -1.0f;
    uint32_t ccr = (uint32_t)((u >= 0.0f ? u : -u) * (float)(PWM_ARR + 1u) + 0.5f);
    if (ccr > PWM_ARR + 1u) ccr = PWM_ARR + 1u;
    if (u >= 0.0f) {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, ccr);
    } else {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, ccr);
    }
}

/* Nota: con EN en push-pull este pin refleja nuestra salida, así que la detección de OCD
 * no es fiable; se mantiene sólo como indicación. */
bool motor_fault(void)
{
    return enabled && HAL_GPIO_ReadPin(ENA_PORT, ENA_PIN) == GPIO_PIN_RESET;
}

int32_t encoder_read(void) { return (int32_t)__HAL_TIM_GET_COUNTER(&htim2); }
void encoder_zero(void)    { __HAL_TIM_SET_COUNTER(&htim2, 0); }
