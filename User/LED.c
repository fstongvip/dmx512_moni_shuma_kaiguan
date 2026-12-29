/*
 * LED.c
 *
 *  Created on: 2023��12��23��
 *      Author: 75219
 */

#include "LED.h"

#define APB2PeriphClock RCC_APB2Periph_GPIOE
#define GPIO GPIOE
#define GPIO_Pin_LED1 GPIO_Pin_2
#define GPIO_Pin_LED2 GPIO_Pin_3

u32 Dmx_update_time = 0;
extern uint32_t volatile LocalTime;

void LED_init(void) {
  RCC_APB2PeriphClockCmd(APB2PeriphClock, ENABLE);
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.GPIO_Mode = GPIO_Mode_Out_PP;
  GPIO_InitStruct.GPIO_Pin = GPIO_Pin_LED1 | GPIO_Pin_LED2;
  GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_Init(GPIO, &GPIO_InitStruct);
  GPIO_WriteBit(GPIO, GPIO_Pin_LED1 | GPIO_Pin_LED2, Bit_SET);
  // ���еƿ���
  LED_run_set(0);
  // dmx512�ر�
  LED_alm_set(1);
}
void LED_run_set(u8 liang) { GPIO_WriteBit(GPIO, GPIO_Pin_LED1, liang); }
void LED_alm_set(u8 liang) { GPIO_WriteBit(GPIO, GPIO_Pin_LED2, liang); }
void LED_alm_shan(void) {
  GPIO_WriteBit(GPIO, GPIO_Pin_LED2,
                !GPIO_ReadOutputDataBit(GPIO, GPIO_Pin_LED2));
}
void LED_run_shan(void) {
  GPIO_WriteBit(GPIO, GPIO_Pin_LED1,
                !GPIO_ReadOutputDataBit(GPIO, GPIO_Pin_LED1));
}
void LED_loop(void) {
  if ((uint32_t)(LocalTime - Dmx_update_time) < 100u) {
    LED_alm_set(0);
  } else {
    LED_alm_set(1);
  }
}
