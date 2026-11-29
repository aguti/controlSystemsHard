/*
 * Pinout NUCLEO-F446RE + X-NUCLEO-IHM04A1 (L6206) + motor Pololu 25D 12 V 9.7:1
 *
 *  Puente A: IN1A = D5 = PB4 (TIM3_CH1, AF2)   IN2A = D4 = PB5 (TIM3_CH2, AF2)
 *            EN/OCD A = D2 = PA10 (open-drain, el L6206 lo baja en sobrecorriente)
 *  Puente B: IN1B = A0 = PA0, IN2B = A1 = PA1  -> ocupados por el encoder, así que
 *            el puente B se mantiene SIEMPRE deshabilitado: EN/OCD B = A4 = PC1 a nivel bajo.
 *  Encoder:  canal A = PA0 (TIM2_CH1, AF1), canal B = PA1 (TIM2_CH2, AF1), x4 cuadratura
 *  UART:     USART2 PA2/PA3 -> ST-LINK VCP (/dev/ttyACM0)
 */
#ifndef BOARD_H
#define BOARD_H

#include "stm32f4xx_hal.h"

#define SYSCLK_HZ           168000000u
#define TIM_APB1_CLK_HZ     84000000u

#define PWM_FREQ_HZ         20000u
#define PWM_ARR             (TIM_APB1_CLK_HZ / PWM_FREQ_HZ - 1u)   /* 4199 */

#define CTRL_FREQ_HZ        1000u
#define CTRL_TS             (1.0f / CTRL_FREQ_HZ)

#define UART_BAUD           460800u

/* Encoder: 12 polos-pares -> 48 cuentas/vuelta del eje motor en x4; reductora 9.7:1 */
#define ENC_CPR_MOTOR       48.0f
#define GEAR_RATIO          9.7f
#define COUNTS_PER_REV      (ENC_CPR_MOTOR * GEAR_RATIO)           /* 465.6 */

#define ENA_PORT GPIOA
#define ENA_PIN  GPIO_PIN_10
#define ENB_PORT GPIOC
#define ENB_PIN  GPIO_PIN_1
#define LED_PORT GPIOA
#define LED_PIN  GPIO_PIN_5

extern TIM_HandleTypeDef htim2;   /* encoder */
extern TIM_HandleTypeDef htim3;   /* PWM puente A */
extern TIM_HandleTypeDef htim6;   /* tick de control 1 kHz */
extern UART_HandleTypeDef huart2;

void bsp_init(void);
void Error_Handler(void);

#endif
