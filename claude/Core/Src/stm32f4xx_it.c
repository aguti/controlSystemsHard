#include "board.h"

void NMI_Handler(void) { while (1) { } }
void HardFault_Handler(void) { HAL_GPIO_WritePin(ENA_PORT, ENA_PIN, GPIO_PIN_RESET); while (1) { } }
void MemManage_Handler(void) { while (1) { } }
void BusFault_Handler(void) { while (1) { } }
void UsageFault_Handler(void) { while (1) { } }
void SVC_Handler(void) { }
void DebugMon_Handler(void) { }
void PendSV_Handler(void) { }
void SysTick_Handler(void) { HAL_IncTick(); }
void TIM6_DAC_IRQHandler(void) { HAL_TIM_IRQHandler(&htim6); }
void USART2_IRQHandler(void) { HAL_UART_IRQHandler(&huart2); }
