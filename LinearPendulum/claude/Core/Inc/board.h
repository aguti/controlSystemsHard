/*
 * Pinout NUCLEO-F446RE + X-NUCLEO-IHM04A1 (L6206) — péndulo invertido lineal
 *
 *  Motor (puente A): IN1A = D5 = PB4 (TIM3_CH1, AF2)   IN2A = D4 = PB5 (TIM3_CH2, AF2)
 *                    EN/OCD A = D2 = PA10 (push-pull)
 *  Puente B: IN1B/IN2B = A0/A1 -> usados por el encoder del motor: EN/OCD B = A4 = PC1 siempre a 0
 *  Encoder motor (carro):  A = A0 = PA0, B = A1 = PA1  -> TIM2 (32 bits), x4
 *  Encoder péndulo:        A = D7 = PA8, B = D8 = PA9  -> TIM1 (16 bits, se extiende a 32), x4
 *  Finales de carrera (NC a GND, pull-up interno; 1 = pulsado o cable suelto):
 *                    LIM1 = D12 = PA6 (EXTI6), LIM2 = D11 = PA7 (EXTI7)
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

#define ENA_PORT GPIOA
#define ENA_PIN  GPIO_PIN_10
#define ENB_PORT GPIOC
#define ENB_PIN  GPIO_PIN_1
#define LED_PORT GPIOA
#define LED_PIN  GPIO_PIN_5

#define LIM_PORT  GPIOA
#define LIM1_PIN  GPIO_PIN_6
#define LIM2_PIN  GPIO_PIN_7

extern TIM_HandleTypeDef htim1;   /* encoder péndulo */
extern TIM_HandleTypeDef htim2;   /* encoder motor */
extern TIM_HandleTypeDef htim3;   /* PWM puente A */
extern TIM_HandleTypeDef htim6;   /* tick de control 1 kHz */
extern UART_HandleTypeDef huart2;

void bsp_init(void);
void Error_Handler(void);

#endif
