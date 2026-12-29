/********************************** (C) COPYRIGHT *******************************
* File Name          : ch32v30x_it.c
* Author             : WCH
* Version            : V1.0.0
* Date               : 2022/01/18
* Description        : Main Interrupt Service Routines.
*********************************************************************************
* Copyright (c) 2021 Nanjing Qinheng Microelectronics Co., Ltd.
* Attention: This software (modified or not) and binary are used for 
* microcontroller manufactured by Nanjing Qinheng Microelectronics.
*******************************************************************************/
#include "eth_driver.h"
#include <ch32v30x_it.h>

void NMI_Handler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void HardFault_Handler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void ETH_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void TIM7_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void EXTI9_5_IRQHandler(void) __attribute__((interrupt()));
/*********************************************************************
 * @fn      NMI_Handler
 *
 * @brief   This function handles NMI exception.
 *
 * @return  none
 */
void NMI_Handler(void)
{
}

/*********************************************************************
 * @fn      HardFault_Handler
 *
 * @brief   This function handles Hard Fault exception.
 *
 * @return  none
 */
void HardFault_Handler(void)
{
    /* 故障时若定时器时钟已开启，先屏蔽脉冲与 DMX 发送更新中断，避免带着错误状态继续输出 */
    if (RCC->APB1PCENR & RCC_APB1Periph_TIM2) TIM2->DMAINTENR &= (uint16_t)~TIM_IT_Update;
    if (RCC->APB1PCENR & RCC_APB1Periph_TIM6) TIM6->DMAINTENR &= (uint16_t)~TIM_IT_Update;

    printf("HardFault_Handler\r\n");
    printf("mepc  :%08lx\r\n", (unsigned long)__get_MEPC());
    printf("mcause:%08lx\r\n", (unsigned long)__get_MCAUSE());
    printf("mtval :%08lx\r\n", (unsigned long)__get_MTVAL());
    while(1);
}

/*********************************************************************
 * @fn      EXTI9_5_IRQHandler
 *
 * @brief   This function handles GPIO exception.
 *
 * @return  none
 */
void EXTI9_5_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line7) != RESET)
    {
        ETH_PHYLink();
        EXTI_ClearITPendingBit(EXTI_Line7);     /* Clear Flag */
    }
}

/*********************************************************************
 * @fn      ETH_IRQHandler
 *
 * @brief   This function handles ETH exception.
 *
 * @return  none
 */
void ETH_IRQHandler(void)
{
    WCHNET_ETHIsr();
}

/*********************************************************************
 * @fn      TIM7_IRQHandler
 *
 * @brief   1ms system tick & 10ms WCHNET periodic timer.
 *
 * @return  none
 */
volatile uint32_t g_ms_tick = 0;
static uint8_t s_wchnet_div = 0;

void TIM7_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM7, TIM_IT_Update) == RESET) return;
    TIM_ClearITPendingBit(TIM7, TIM_IT_Update);

    g_ms_tick++;
    if(++s_wchnet_div >= WCHNETTIMERPERIOD)
    {
        s_wchnet_div = 0;
        WCHNET_TimeIsr(WCHNETTIMERPERIOD);
    }
}
