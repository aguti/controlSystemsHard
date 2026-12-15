#include "board.h"
#include "motor.h"

void NMI_Handler(void) { while (1) { } }
void HardFault_Handler(void) { HAL_GPIO_WritePin(ENA_PORT, ENA_PIN, GPIO_PIN_RESET); while (1) { } }
void MemManage_Handler(void) { HAL_GPIO_WritePin(ENA_PORT, ENA_PIN, GPIO_PIN_RESET); while (1) { } }
void BusFault_Handler(void) { HAL_GPIO_WritePin(ENA_PORT, ENA_PIN, GPIO_PIN_RESET); while (1) { } }
void UsageFault_Handler(void) { HAL_GPIO_WritePin(ENA_PORT, ENA_PIN, GPIO_PIN_RESET); while (1) { } }
void SVC_Handler(void) { }
void DebugMon_Handler(void) { }
void PendSV_Handler(void) { }
void SysTick_Handler(void) { HAL_IncTick(); }
void TIM6_DAC_IRQHandler(void) { HAL_TIM_IRQHandler(&htim6); }
void USART2_IRQHandler(void) { HAL_UART_IRQHandler(&huart2); }

/* Finales de carrera PA6 / PA7 */
void EXTI9_5_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_IT(LIM1_PIN)) { __HAL_GPIO_EXTI_CLEAR_IT(LIM1_PIN); limit_exti(0); }
    if (__HAL_GPIO_EXTI_GET_IT(LIM2_PIN)) { __HAL_GPIO_EXTI_CLEAR_IT(LIM2_PIN); limit_exti(1); }
}
