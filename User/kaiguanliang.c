#include "kaiguanliang.h"
#include "ch32v30x.h"
#include "ART_NET.h"
#include "app_mode.h"          /* App_UpdateDmxBase：DMX 起始地址统一钳位 */
extern uint8_t dmx_data[512];
extern peizhi_cfg_t* CFG;
extern u16 DMX_A;
void KaiGuanInit(void){
    GPIO_InitTypeDef  GPIO_InitStruct = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD, ENABLE);

    GPIO_InitStruct.GPIO_Mode=GPIO_Mode_Out_PP;
    GPIO_InitStruct.GPIO_Pin=GPIO_Pin_0|GPIO_Pin_1|GPIO_Pin_2|GPIO_Pin_3|GPIO_Pin_6|GPIO_Pin_7;
    GPIO_InitStruct.GPIO_Speed=GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.GPIO_Pin=GPIO_Pin_0|GPIO_Pin_1;
    GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.GPIO_Pin=GPIO_Pin_9|GPIO_Pin_11|GPIO_Pin_13|GPIO_Pin_14;
    GPIO_Init(GPIOE, &GPIO_InitStruct);

    GPIO_InitStruct.GPIO_Pin=GPIO_Pin_12|GPIO_Pin_13|GPIO_Pin_14|GPIO_Pin_15;
    GPIO_Init(GPIOD, &GPIO_InitStruct);

    GPIO_WriteBit(GPIOA, GPIO_Pin_0|GPIO_Pin_1|GPIO_Pin_2|GPIO_Pin_3|GPIO_Pin_6|GPIO_Pin_7, Bit_RESET);
    GPIO_WriteBit(GPIOB, GPIO_Pin_0|GPIO_Pin_1, Bit_RESET);
    GPIO_WriteBit(GPIOE, GPIO_Pin_9|GPIO_Pin_11|GPIO_Pin_13|GPIO_Pin_14, Bit_RESET);
    GPIO_WriteBit(GPIOD, GPIO_Pin_12|GPIO_Pin_13|GPIO_Pin_14|GPIO_Pin_15, Bit_RESET);
    /* 起始地址统一走 App_UpdateDmxBase 钳位：
       旧公式在 dmx_start_addr = 0 时会算出 0xFFFF，下面 dmx_data[65535]
       直接越界读到数组外面去（可能直接 HardFault 把整机冻住）。 */
    App_UpdateDmxBase();
}

void KaiGuanSafeOff(void)
{
    GPIO_WriteBit(GPIOA, GPIO_Pin_0|GPIO_Pin_1|GPIO_Pin_2|GPIO_Pin_3|GPIO_Pin_6|GPIO_Pin_7, Bit_RESET);
    GPIO_WriteBit(GPIOB, GPIO_Pin_0|GPIO_Pin_1, Bit_RESET);
    GPIO_WriteBit(GPIOE, GPIO_Pin_9|GPIO_Pin_11|GPIO_Pin_13|GPIO_Pin_14, Bit_RESET);
    GPIO_WriteBit(GPIOD, GPIO_Pin_12|GPIO_Pin_13|GPIO_Pin_14|GPIO_Pin_15, Bit_RESET);
}

void KaiGuanLoop(void){
    /* 16 路窗口必须完整落在 dmx_data[0..511] 内，否则读数组外 */
    if ((u16)(DMX_A + 15u) > 511u) return;
    if (dmx_data[DMX_A]>127) {
        GPIO_WriteBit(GPIOA, GPIO_Pin_0, Bit_SET);//1
    }else {
        GPIO_WriteBit(GPIOA, GPIO_Pin_0, Bit_RESET);//1
    }
    if (dmx_data[DMX_A+1]>127) {
        GPIO_WriteBit(GPIOA, GPIO_Pin_1, Bit_SET);//2
    }else {
        GPIO_WriteBit(GPIOA, GPIO_Pin_1, Bit_RESET);//2
    }
    if (dmx_data[DMX_A+2]>127) {
        GPIO_WriteBit(GPIOA, GPIO_Pin_2, Bit_SET);//3
    }else {
        GPIO_WriteBit(GPIOA, GPIO_Pin_2, Bit_RESET);//3
    }
    if (dmx_data[DMX_A+3]>127) {
        GPIO_WriteBit(GPIOA, GPIO_Pin_3, Bit_SET);//4
    }else {
        GPIO_WriteBit(GPIOA, GPIO_Pin_3, Bit_RESET);//4
    }
    if (dmx_data[DMX_A+4]>127) {
        GPIO_WriteBit(GPIOA, GPIO_Pin_6, Bit_SET);//5
    }else {
        GPIO_WriteBit(GPIOA, GPIO_Pin_6, Bit_RESET);//5
    }
    if (dmx_data[DMX_A+5]>127) {
        GPIO_WriteBit(GPIOA, GPIO_Pin_7, Bit_SET);//6
    }else {
        GPIO_WriteBit(GPIOA, GPIO_Pin_7, Bit_RESET);//6
    }
    if (dmx_data[DMX_A+6]>127) {
        GPIO_WriteBit(GPIOB, GPIO_Pin_0, Bit_SET);//7
    }else {
        GPIO_WriteBit(GPIOB, GPIO_Pin_0, Bit_RESET);//7
    }
    if (dmx_data[DMX_A+7]>127) {
        GPIO_WriteBit(GPIOB, GPIO_Pin_1, Bit_SET);//8
    }else {
        GPIO_WriteBit(GPIOB, GPIO_Pin_1, Bit_RESET);//8
        }

    if (dmx_data[DMX_A+8]>127) {
        GPIO_WriteBit(GPIOE, GPIO_Pin_9, Bit_SET);//9
    }else {
        GPIO_WriteBit(GPIOE, GPIO_Pin_9, Bit_RESET);//9
    }
    if (dmx_data[DMX_A+9]>127) {
        GPIO_WriteBit(GPIOE, GPIO_Pin_11, Bit_SET);//10
    }else {
        GPIO_WriteBit(GPIOE, GPIO_Pin_11, Bit_RESET);//10
    }
    if (dmx_data[DMX_A+10]>127) {
        GPIO_WriteBit(GPIOE, GPIO_Pin_13, Bit_SET);//11
    }else {
        GPIO_WriteBit(GPIOE, GPIO_Pin_13, Bit_RESET);//11
    }
    if (dmx_data[DMX_A+11]>127) {
        GPIO_WriteBit(GPIOE, GPIO_Pin_14, Bit_SET);//12
    }else {
        GPIO_WriteBit(GPIOE, GPIO_Pin_14, Bit_RESET);//12
    }
    if (dmx_data[DMX_A+12]>127) {
        GPIO_WriteBit(GPIOD, GPIO_Pin_12, Bit_SET);//13
    }else {
        GPIO_WriteBit(GPIOD, GPIO_Pin_12, Bit_RESET);//13
    }
    if (dmx_data[DMX_A+13]>127) {
        GPIO_WriteBit(GPIOD, GPIO_Pin_13, Bit_SET);//14
    }else {
        GPIO_WriteBit(GPIOD, GPIO_Pin_13, Bit_RESET);//14
    }
    if (dmx_data[DMX_A+14]>127) {
        GPIO_WriteBit(GPIOD, GPIO_Pin_14, Bit_SET);//15
    }else {
        GPIO_WriteBit(GPIOD, GPIO_Pin_14, Bit_RESET);//15
    }
    if (dmx_data[DMX_A+15]>127) {
        GPIO_WriteBit(GPIOD, GPIO_Pin_15, Bit_SET);//16
    }else {
        GPIO_WriteBit(GPIOD, GPIO_Pin_15, Bit_RESET);//16
    }

}