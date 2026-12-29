#include "moniliang.h"
#include "ch32v30x.h"
#include "ART_NET.h"
#include "app_mode.h"          /* App_UpdateDmxBase：DMX 起始地址统一钳位 */

extern peizhi_cfg_t *CFG;
extern uint8_t dmx_data[512];
extern u16 DMX_A;

/* 公共 8-bit PWM 定时器配置：ARR=254（255 级），PSC=143 */
static void moniliang_TIM_PWM_Init(TIM_TypeDef *tim)
{
    TIM_OCInitTypeDef TIM_OCInitStructure = {0};

    TIM_CounterModeConfig(tim, TIM_CounterMode_Up);
    TIM_SetAutoreload(tim, 255u - 1u);
    TIM_PrescalerConfig(tim, (uint16_t)((SystemCoreClock / 1000000u) - 1u), TIM_PSCReloadMode_Immediate);

    TIM_OCInitStructure.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse       = 0;
    TIM_OCInitStructure.TIM_OCPolarity  = TIM_OCPolarity_High;

    TIM_OC1Init(tim, &TIM_OCInitStructure);
    TIM_OC2Init(tim, &TIM_OCInitStructure);
    TIM_OC3Init(tim, &TIM_OCInitStructure);
    TIM_OC4Init(tim, &TIM_OCInitStructure);

    TIM_OC1PreloadConfig(tim, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(tim, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(tim, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(tim, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(tim, ENABLE);

    TIM_CtrlPWMOutputs(tim, ENABLE);
    TIM_Cmd(tim, ENABLE);
}

void moniliang_PWM1_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStruct.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStruct);

    moniliang_TIM_PWM_Init(TIM2);
}

void moniliang_PWM2_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_Init(GPIOB, &GPIO_InitStruct);

    moniliang_TIM_PWM_Init(TIM3);
}

void moniliang_PWM3_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1 | RCC_APB2Periph_GPIOE | RCC_APB2Periph_AFIO, ENABLE);
    GPIO_PinRemapConfig(GPIO_FullRemap_TIM1, ENABLE);

    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStruct.GPIO_Pin   = GPIO_Pin_9 | GPIO_Pin_11 | GPIO_Pin_13 | GPIO_Pin_14;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOE, &GPIO_InitStruct);

    moniliang_TIM_PWM_Init(TIM1);
}

void moniliang_PWM4_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD | RCC_APB2Periph_AFIO, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_TIM4, ENABLE);

    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStruct.GPIO_Pin   = GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOD, &GPIO_InitStruct);

    moniliang_TIM_PWM_Init(TIM4);
}

static inline void moniliang_WriteTim(TIM_TypeDef *tim, const uint8_t *ch)
{
    tim->CH1CVR = ch[0];
    tim->CH2CVR = ch[1];
    tim->CH3CVR = ch[2];
    tim->CH4CVR = ch[3];
}

void MoNiInit(void)
{
    moniliang_PWM1_Init();
    moniliang_PWM2_Init();
    moniliang_PWM3_Init();
    moniliang_PWM4_Init();
    /* 起始地址统一走 App_UpdateDmxBase 钳位 */
    App_UpdateDmxBase();
}

void MoNiSafeOff(void)
{
    static const uint8_t zeros[4] = {0, 0, 0, 0};
    moniliang_WriteTim(TIM2, zeros);
    moniliang_WriteTim(TIM3, zeros);
    moniliang_WriteTim(TIM1, zeros);
    moniliang_WriteTim(TIM4, zeros);
}

void MoNiLoop(void)
{
    const uint8_t *ch;
    /* 16 路窗口必须完整落在 dmx_data[0..511] 内 */
    if ((u32)DMX_A + 15u >= 512u) return;

    ch = &dmx_data[DMX_A];
    moniliang_WriteTim(TIM2, ch + 0);
    moniliang_WriteTim(TIM3, ch + 4);
    moniliang_WriteTim(TIM1, ch + 8);
    moniliang_WriteTim(TIM4, ch + 12);
}