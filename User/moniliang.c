#include "moniliang.h"
#include "ch32v30x.h"
#include "ART_NET.h"
#include "app_mode.h"          /* App_UpdateDmxBase：DMX 起始地址统一钳位 */

extern peizhi_cfg_t* CFG;
extern uint8_t dmx_data[512];
extern u16 DMX_A;


void moniliang_PWM1_Init(void)
{
    /*
     * 1.����ʱ��ʱ��
     * 2.������IOʱ��
     * 3.����������ӳ��
     * 4.��ʼ��IO
     * 5.���ö�ʱ��Ϊ���ϼ���ģʽ
     * 6.���ö�ʱ������ֵ
     * 7.���ö�ʱ����Ƶֵ
     * 8.����PWM�ṹ��ֵ
     * 9.��ʼ��PWM
     * 10.��ʱ��PWMʹ��
     * 11.��ʱ��ʹ��
     *
     *
     *
     *
     *
     * */
    //��ʱ��1��ʼ��
    GPIO_InitTypeDef  GPIO_InitStruct = {0};
    TIM_OCInitTypeDef TIM_OCInitStructure = {0};
    //1.����ʱ��ʱ��
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    //2.������IOʱ��
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    //3.����������ӳ��

    //4.��ʼ��IO
    //��������ģʽΪ�����������
    GPIO_InitStruct.GPIO_Mode=GPIO_Mode_AF_PP;
    GPIO_InitStruct.GPIO_Pin=GPIO_Pin_0|GPIO_Pin_1|GPIO_Pin_2|GPIO_Pin_3;
    GPIO_InitStruct.GPIO_Speed=GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStruct);
    //5.���ö�ʱ��Ϊ���ϼ���ģʽ
    TIM_CounterModeConfig(TIM2, TIM_CounterMode_Up);
    //6.���ö�ʱ������ֵ
    TIM_SetAutoreload(TIM2, 255-1);
    //7.���ö�ʱ����Ƶֵ
    TIM_PrescalerConfig(TIM2, 144 - 1, TIM_PSCReloadMode_Immediate);
    //8.����PWM�ṹ��ֵ
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 0;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    //9.��ʼ��PWM1-4
    TIM_OC1Init(TIM2, &TIM_OCInitStructure);
    TIM_OC2Init(TIM2, &TIM_OCInitStructure);
    TIM_OC3Init(TIM2, &TIM_OCInitStructure);
    TIM_OC4Init(TIM2, &TIM_OCInitStructure);
    //10.��ʱ��PWMʹ��1-4
    TIM_CtrlPWMOutputs(TIM2, ENABLE);
    //11.��ʱ��ʹ��
    TIM_Cmd(TIM2, ENABLE);
}

void moniliang_PWM2_Init(void)
{
    /*
     * 1.����ʱ��ʱ��
     * 2.������IOʱ��
     * 3.����������ӳ��
     * 4.��ʼ��IO
     * 5.���ö�ʱ��Ϊ���ϼ���ģʽ
     * 6.���ö�ʱ������ֵ
     * 7.���ö�ʱ����Ƶֵ
     * 8.����PWM�ṹ��ֵ
     * 9.��ʼ��PWM
     * 10.��ʱ��PWMʹ��
     * 11.��ʱ��ʹ��
     *
     *
     *
     *
     *
     * */
    //��ʱ��1��ʼ��
    GPIO_InitTypeDef  GPIO_InitStruct = {0};
    TIM_OCInitTypeDef TIM_OCInitStructure = {0};
    //1.����ʱ��ʱ��
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    //2.������IOʱ��
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    //3.����������ӳ��

    //4.��ʼ��IO
    //��������ģʽΪ�����������
    GPIO_InitStruct.GPIO_Mode=GPIO_Mode_AF_PP;
    GPIO_InitStruct.GPIO_Pin=GPIO_Pin_6|GPIO_Pin_7;
    GPIO_InitStruct.GPIO_Speed=GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStruct);


    GPIO_InitStruct.GPIO_Mode=GPIO_Mode_AF_PP;
    GPIO_InitStruct.GPIO_Pin=GPIO_Pin_0|GPIO_Pin_1;
    GPIO_InitStruct.GPIO_Speed=GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStruct);
    //5.���ö�ʱ��Ϊ���ϼ���ģʽ
    TIM_CounterModeConfig(TIM3, TIM_CounterMode_Up);
    //6.���ö�ʱ������ֵ
    TIM_SetAutoreload(TIM3, 255-1);
    //7.���ö�ʱ����Ƶֵ
    TIM_PrescalerConfig(TIM3, 144 - 1, TIM_PSCReloadMode_Immediate);
    //8.����PWM�ṹ��ֵ
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 0;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    //9.��ʼ��PWM1-4
    TIM_OC1Init(TIM3, &TIM_OCInitStructure);
    TIM_OC2Init(TIM3, &TIM_OCInitStructure);
    TIM_OC3Init(TIM3, &TIM_OCInitStructure);
    TIM_OC4Init(TIM3, &TIM_OCInitStructure);
    //10.��ʱ��PWMʹ��1-4
    TIM_CtrlPWMOutputs(TIM3, ENABLE);
    //11.��ʱ��ʹ��
    TIM_Cmd(TIM3, ENABLE);
}

void moniliang_PWM3_Init(void)
{
    /*
     * 1.����ʱ��ʱ��
     * 2.������IOʱ��
     * 3.����������ӳ��
     * 4.��ʼ��IO
     * 5.���ö�ʱ��Ϊ���ϼ���ģʽ
     * 6.���ö�ʱ������ֵ
     * 7.���ö�ʱ����Ƶֵ
     * 8.����PWM�ṹ��ֵ
     * 9.��ʼ��PWM
     * 10.��ʱ��PWMʹ��
     * 11.��ʱ��ʹ��
     *
     *
     *
     *
     *
     * */
    //��ʱ��1��ʼ��
    GPIO_InitTypeDef  GPIO_InitStruct = {0};
    TIM_OCInitTypeDef TIM_OCInitStructure = {0};
    //1.����ʱ��ʱ��
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);
    //2.������IOʱ��
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE);
    //3.����������ӳ��
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
    GPIO_PinRemapConfig(GPIO_FullRemap_TIM1, ENABLE);
    //4.��ʼ��IO
    //��������ģʽΪ�����������
    GPIO_InitStruct.GPIO_Mode=GPIO_Mode_AF_PP;
    GPIO_InitStruct.GPIO_Pin=GPIO_Pin_9|GPIO_Pin_11|GPIO_Pin_13|GPIO_Pin_14;
    GPIO_InitStruct.GPIO_Speed=GPIO_Speed_50MHz;
    GPIO_Init(GPIOE, &GPIO_InitStruct);


    //5.���ö�ʱ��Ϊ���ϼ���ģʽ
    TIM_CounterModeConfig(TIM1, TIM_CounterMode_Up);
    //6.���ö�ʱ������ֵ
    TIM_SetAutoreload(TIM1, 255-1);
    //7.���ö�ʱ����Ƶֵ
    TIM_PrescalerConfig(TIM1, 144 - 1, TIM_PSCReloadMode_Immediate);
    //8.����PWM�ṹ��ֵ
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 0;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    //9.��ʼ��PWM1-4
    TIM_OC1Init(TIM1, &TIM_OCInitStructure);
    TIM_OC2Init(TIM1, &TIM_OCInitStructure);
    TIM_OC3Init(TIM1, &TIM_OCInitStructure);
    TIM_OC4Init(TIM1, &TIM_OCInitStructure);
    //10.��ʱ��PWMʹ��1-4
    TIM_CtrlPWMOutputs(TIM1, ENABLE);
    //11.��ʱ��ʹ��
    TIM_Cmd(TIM1, ENABLE);
}

void moniliang_PWM4_Init(void)
{
    /*
     * 1.����ʱ��ʱ��
     * 2.������IOʱ��
     * 3.����������ӳ��
     * 4.��ʼ��IO
     * 5.���ö�ʱ��Ϊ���ϼ���ģʽ
     * 6.���ö�ʱ������ֵ
     * 7.���ö�ʱ����Ƶֵ
     * 8.����PWM�ṹ��ֵ
     * 9.��ʼ��PWM
     * 10.��ʱ��PWMʹ��
     * 11.��ʱ��ʹ��
     *
     *
     *
     *
     *
     * */
    //��ʱ��1��ʼ��
    GPIO_InitTypeDef  GPIO_InitStruct = {0};
    TIM_OCInitTypeDef TIM_OCInitStructure = {0};
    //1.����ʱ��ʱ��
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
    //2.������IOʱ��
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD, ENABLE);
    //3.����������ӳ��
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_TIM4, ENABLE);
    //4.��ʼ��IO
    //��������ģʽΪ�����������
    GPIO_InitStruct.GPIO_Mode=GPIO_Mode_AF_PP;
    GPIO_InitStruct.GPIO_Pin=GPIO_Pin_12|GPIO_Pin_13|GPIO_Pin_14|GPIO_Pin_15;
    GPIO_InitStruct.GPIO_Speed=GPIO_Speed_50MHz;
    GPIO_Init(GPIOD, &GPIO_InitStruct);


    //5.���ö�ʱ��Ϊ���ϼ���ģʽ
    TIM_CounterModeConfig(TIM4, TIM_CounterMode_Up);
    //6.���ö�ʱ������ֵ
    TIM_SetAutoreload(TIM4, 255-1);
    //7.���ö�ʱ����Ƶֵ
    TIM_PrescalerConfig(TIM4, 144 - 1, TIM_PSCReloadMode_Immediate);
    //8.����PWM�ṹ��ֵ
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 0;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    //9.��ʼ��PWM1-4
    TIM_OC1Init(TIM4, &TIM_OCInitStructure);
    TIM_OC2Init(TIM4, &TIM_OCInitStructure);
    TIM_OC3Init(TIM4, &TIM_OCInitStructure);
    TIM_OC4Init(TIM4, &TIM_OCInitStructure);
    //10.��ʱ��PWMʹ��1-4
    TIM_CtrlPWMOutputs(TIM4, ENABLE);
    //11.��ʱ��ʹ��
    TIM_Cmd(TIM4, ENABLE);
}
void MoNiInit(void){
    moniliang_PWM1_Init();
    moniliang_PWM2_Init();
    moniliang_PWM3_Init();
    moniliang_PWM4_Init();
    /* 起始地址统一走 App_UpdateDmxBase 钳位（旧公式在起始地址 0 时得 0xFFFF） */
    App_UpdateDmxBase();
}
void MoNiSafeOff(void)
{
    TIM_SetCompare1(TIM2, 0); TIM_SetCompare2(TIM2, 0);
    TIM_SetCompare3(TIM2, 0); TIM_SetCompare4(TIM2, 0);
    TIM_SetCompare1(TIM3, 0); TIM_SetCompare2(TIM3, 0);
    TIM_SetCompare3(TIM3, 0); TIM_SetCompare4(TIM3, 0);
    TIM_SetCompare1(TIM1, 0); TIM_SetCompare2(TIM1, 0);
    TIM_SetCompare3(TIM1, 0); TIM_SetCompare4(TIM1, 0);
    TIM_SetCompare1(TIM4, 0); TIM_SetCompare2(TIM4, 0);
    TIM_SetCompare3(TIM4, 0); TIM_SetCompare4(TIM4, 0);
}

void MoNiLoop(void){
    /* 16 路窗口必须完整落在 dmx_data[0..511] 内 */
    if ((u16)(DMX_A + 15u) > 511u) return;
    TIM_SetCompare1(TIM2,dmx_data[DMX_A]);
    TIM_SetCompare2(TIM2,dmx_data[DMX_A+1]);
    TIM_SetCompare3(TIM2,dmx_data[DMX_A+2]);
    TIM_SetCompare4(TIM2,dmx_data[DMX_A+3]);

    TIM_SetCompare1(TIM3,dmx_data[DMX_A+4]);
    TIM_SetCompare2(TIM3,dmx_data[DMX_A+5]);
    TIM_SetCompare3(TIM3,dmx_data[DMX_A+6]);
    TIM_SetCompare4(TIM3,dmx_data[DMX_A+7]);

    TIM_SetCompare1(TIM1,dmx_data[DMX_A+8]);
    TIM_SetCompare2(TIM1,dmx_data[DMX_A+9]);
    TIM_SetCompare3(TIM1,dmx_data[DMX_A+10]);
    TIM_SetCompare4(TIM1,dmx_data[DMX_A+11]);

    TIM_SetCompare1(TIM4,dmx_data[DMX_A+12]);
    TIM_SetCompare2(TIM4,dmx_data[DMX_A+13]);
    TIM_SetCompare3(TIM4,dmx_data[DMX_A+14]);
    TIM_SetCompare4(TIM4,dmx_data[DMX_A+15]);
}