#include "ch32v30x.h"
#include "ch32v30x_dma.h"
#include "ART_NET.h"
#include <string.h>
#include "DMX512.h"
/* RX 三缓冲 + TX 双缓冲：彻底消除中断内 512B memcpy，且保证 DMA 绝不覆盖主循环正在读取的帧 */
#define DMX_RX_NONE_IDX  0xFFu
static u8 dmx_rx_buf[3][514];
static u8 dmx_tx_buf[2][513];
static volatile u8 s_rx_write_idx = 0u;
static volatile u8 s_rx_ready_idx = DMX_RX_NONE_IDX;
static volatile u8 s_rx_read_idx  = DMX_RX_NONE_IDX;
static volatile u8 s_tx_active_idx = 0u;
static volatile u8 s_tx_ready_idx  = 0u;
static volatile u8 s_tx_need_prep  = 1u;
static volatile u8 zhuangtai = 0;
static volatile u16 timer = 0;
extern uint8_t dmx_data[512];
extern u32 Dmx_update_time;
extern uint32_t volatile LocalTime;
extern peizhi_cfg_t* CFG;
// PE0 直接切寄存器，避免在 TIM6 微秒级中断里重复调用 GPIO_Init 并共用全局结构体
static inline void DMX_SetPE0Mode(uint32_t cfg_bits)
{
    uint32_t reg = GPIOE->CFGLR;
    reg = (reg & ~0x0Fu) | (cfg_bits & 0x0Fu);
    GPIOE->CFGLR = reg;
}

void DMX_SendBreak(void)
{
    GPIOE->BCR = GPIO_Pin_0;     /* 先拉低再切推挽输出，避免毛刺 */
    DMX_SetPE0Mode(0x03u);       /* GPIO_Mode_Out_PP | GPIO_Speed_50MHz */
}

// MAB: 拉高 PE0
void DMX_SendMAB(void)
{
    GPIOE->BSHR = GPIO_Pin_0;
}

void DMX_SendData(void)
{
    u8 idx = s_tx_ready_idx;
    DMX_SetPE0Mode(0x0Bu);       /* GPIO_Mode_AF_PP | GPIO_Speed_50MHz */
    DMA_Cmd(DMA2_Channel5, DISABLE);
    DMA_ClearFlag(DMA2_FLAG_TC5);
    s_tx_active_idx = idx;
    DMA2_Channel5->MADDR = (u32)(dmx_tx_buf[idx]);
    DMA_SetCurrDataCounter(DMA2_Channel5, 513);
    DMA_Cmd(DMA2_Channel5, ENABLE);
    s_tx_need_prep = 1u;         /* 通知主循环准备下一帧发送缓冲 */
}

/* 主循环中搬运 DMX 帧（RX 三缓冲零撕裂提交 / TX 下一帧预装），零中断阻塞 */
void DMX_Poll(void)
{
    if (s_rx_ready_idx != DMX_RX_NONE_IDX) {
        u8 idx;
        uint32_t dma_en = NVIC_GetStatusIRQ(DMA2_Channel3_IRQn);
        if (dma_en) NVIC_DisableIRQ(DMA2_Channel3_IRQn);
        idx = s_rx_ready_idx;
        s_rx_ready_idx = DMX_RX_NONE_IDX;
        s_rx_read_idx  = idx;
        if (dma_en) NVIC_EnableIRQ(DMA2_Channel3_IRQn);

        if (idx < 3u) {
            memcpy(dmx_data, dmx_rx_buf[idx] + 2, 512);
        }

        if (dma_en) NVIC_DisableIRQ(DMA2_Channel3_IRQn);
        s_rx_read_idx = DMX_RX_NONE_IDX;
        if (dma_en) NVIC_EnableIRQ(DMA2_Channel3_IRQn);
    }

    if (s_tx_need_prep) {
        u8 next = (u8)(s_tx_active_idx ^ 1u);
        dmx_tx_buf[next][0] = 0u;
        memcpy(&dmx_tx_buf[next][1], dmx_data, 512);
        s_tx_ready_idx = next;
        s_tx_need_prep = 0u;
    }
}

void TIM6_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void TIM6_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM6, TIM_IT_Update) == RESET) return;
    TIM_ClearITPendingBit(TIM6, TIM_IT_Update);

    switch (zhuangtai) {
    case DMX_TX_SEND_BREAK:
        DMX_SendBreak();
        timer = 100 - 1;         /* 100us，留足余量满足 DMX512-A >= 88us 要求 */
        zhuangtai = DMX_TX_SEND_MAB;
        break;
    case DMX_TX_SEND_MAB:
        DMX_SendMAB();
        timer = 12 - 1;          /* 12us，留足余量满足 DMX512-A >= 8us 要求 */
        zhuangtai = DMX_TX_SEND_DATA;
        break;
    case DMX_TX_SEND_DATA:
        DMX_SendData();
        timer = 46000 - 1;
        zhuangtai = DMX_TX_SEND_BREAK;
        break;
    default:
        zhuangtai = DMX_TX_SEND_BREAK;
        timer = 10000 - 1;
        break;
    }
    TIM_Cmd(TIM6, DISABLE);
    TIM_SetAutoreload(TIM6, timer);
    TIM_SetCounter(TIM6, 0);
    TIM_Cmd(TIM6, ENABLE);
}

void DMA2_Channel3_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void DMA2_Channel3_IRQHandler(void)
{
    if (DMA_GetITStatus(DMA2_IT_TC3) == RESET) return;
    DMA_ClearITPendingBit(DMA2_IT_TC3);
    {
        u8 done = s_rx_write_idx;
        u8 next = 0u;
        /* 从 3 块缓冲中挑一块既不是刚写完的 done、也不是主循环正在拷的 s_rx_read_idx */
        while (next == done || next == s_rx_read_idx) next++;
        s_rx_write_idx = next;
        DMA_Cmd(DMA2_Channel3, DISABLE);
        DMA2_Channel3->MADDR = (u32)(dmx_rx_buf[next]);
        DMA_SetCurrDataCounter(DMA2_Channel3, 514);
        DMA_Cmd(DMA2_Channel3, ENABLE);
        s_rx_ready_idx = done;
        Dmx_update_time = LocalTime;
    }
}

void UART4_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void UART4_IRQHandler(void)
{
    if (USART_GetITStatus(UART4, USART_IT_LBD) != RESET) {
        USART_ClearITPendingBit(UART4, USART_IT_LBD);
        /* 收到 Break 时重置当前 DMA 缓冲计数，防止短帧 DMX 后下一帧永久错位；
           不读 UART4->DATAR，保持现有 HEAD[2]+DMX[512] 的字节对齐约定。 */
        DMA_Cmd(DMA2_Channel3, DISABLE);
        DMA_ClearITPendingBit(DMA2_IT_TC3);
        DMA2_Channel3->MADDR = (u32)(dmx_rx_buf[s_rx_write_idx]);
        DMA_SetCurrDataCounter(DMA2_Channel3, 514);
        DMA_Cmd(DMA2_Channel3, ENABLE);
    }
}

void DMX_USART_RX_Init(void)
{
    //USARTʱ��ʹ��
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4,ENABLE);
    //GPIOʱ��ʹ��
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE,ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO,ENABLE);
    GPIO_PinRemapConfig(GPIO_FullRemap_USART4, ENABLE);
    //��������GPIO��ʼ���ṹ��
    GPIO_InitTypeDef  GPIO_InitStruct={0};
    //����GPIO��������
    GPIO_InitStruct.GPIO_Mode=GPIO_Mode_IPU;
    //����ѡ��
    GPIO_InitStruct.GPIO_Pin=GPIO_Pin_1;
    //�ٶ�ѡ��
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    //��������GPIO��ʼ��
    GPIO_Init(GPIOE, &GPIO_InitStruct);


    //USART��ʼ���ṹ��
    USART_InitTypeDef  USART_InitStruct={0};
    //����������250000
    USART_InitStruct.USART_BaudRate = 250000;
    //Ӳ��������
    USART_InitStruct.USART_HardwareFlowControl =USART_HardwareFlowControl_None;
    //USARTģʽʹ�ý���ģʽ
    USART_InitStruct.USART_Mode = USART_Mode_Rx;
    //����ż����
    USART_InitStruct.USART_Parity =USART_Parity_No;
    //ֹͣλ2λ
    USART_InitStruct.USART_StopBits = USART_StopBits_2;
    //����λ8λ
    USART_InitStruct.USART_WordLength = USART_WordLength_8b;
    //USART��ʼ��
    USART_Init(UART4, &USART_InitStruct);


    //��������BREAK�ж�
    USART_ITConfig(UART4, USART_IT_LBD, ENABLE);
    //USART_ITConfig(UART4, USART_IT_IDLE, ENABLE);
    //��ʼ�������жϽṹ��
    NVIC_InitTypeDef  NVIC_InitStruct={0};
    //�ж�ͨ��ѡ��
    NVIC_InitStruct.NVIC_IRQChannel = UART4_IRQn;
    //�ж�����ʹ��
    NVIC_InitStruct.NVIC_IRQChannelCmd =ENABLE;
    //������ռ���ȼ�Ϊ1
    NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority=1;
    //�������ȼ�0
    NVIC_InitStruct.NVIC_IRQChannelSubPriority=0;
    //��ʼ�������ж�
    NVIC_Init(&NVIC_InitStruct);
    //����ʹ��
    USART_Cmd(UART4, ENABLE);

}
void DMX_USART_TX_Init(void)
{
    //USARTʱ��ʹ��
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4,ENABLE);
    //GPIOʱ��ʹ��
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE,ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO,ENABLE);
    GPIO_PinRemapConfig(GPIO_FullRemap_USART4, ENABLE);
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_0;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOE, &GPIO_InitStruct);
    USART_InitTypeDef  USART_InitStruct={0};
    //����������250000
    USART_InitStruct.USART_BaudRate = 250000;
    //Ӳ��������
    USART_InitStruct.USART_HardwareFlowControl =USART_HardwareFlowControl_None;
    //USARTģʽʹ�ý���ģʽ
    USART_InitStruct.USART_Mode = USART_Mode_Tx;
    //����ż����
    USART_InitStruct.USART_Parity =USART_Parity_No;
    //ֹͣλ2λ
    USART_InitStruct.USART_StopBits = USART_StopBits_2;
    //����λ8λ
    USART_InitStruct.USART_WordLength = USART_WordLength_8b;
    //USART��ʼ��
    USART_Init(UART4, &USART_InitStruct);
    //����ʹ��
    USART_Cmd(UART4, ENABLE);
}
void DMX_DMA_RX_Init(void)
{
    //����DMAʱ��
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA2, ENABLE);
    //DMA��ʼ���ṹ��
    DMA_InitTypeDef DMA_InitStructure = {0};
    //DMAͨ���ָ�Ĭ��ֵ
    DMA_DeInit(DMA2_Channel3);
    //����DMA�����ַ
    DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)(&UART4->DATAR); /* USART2->DATAR:0x40004404 */
    //���������˵�ַ
    s_rx_write_idx = 0u;
    s_rx_ready_idx = DMX_RX_NONE_IDX;
    s_rx_read_idx  = DMX_RX_NONE_IDX;
    DMA_InitStructure.DMA_MemoryBaseAddr = (u32)(dmx_rx_buf[0]);
    //��������ΪԴͷ����Ŀ��DST(����ΪĿ��) SRC(����ΪԴͷ)
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralSRC;    //DST(����ΪĿ��) SRC(����ΪԴͷ)
    //����DMA���˴���
    DMA_InitStructure.DMA_BufferSize = 514;
    //�������Ƿ��Լ�1
    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
    //���ֽ�Ϊ��λ
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    //�Ƿ�ѭ������                                  ��ѭ��
    DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;
    //�������ȼ�
    DMA_InitStructure.DMA_Priority = DMA_Priority_VeryHigh;
    //�Ƿ����ݵ�����
    DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;
    //��ʼ��DMA
    DMA_Init(DMA2_Channel3, &DMA_InitStructure);

    DMA_ITConfig(DMA2_Channel3, DMA_IT_TC, ENABLE);

    //��ʼ�������жϽṹ��
    NVIC_InitTypeDef  NVIC_InitStruct={0};
    //�ж�ͨ��ѡ��
    NVIC_InitStruct.NVIC_IRQChannel = DMA2_Channel3_IRQn;
    //�ж�����ʹ��
    NVIC_InitStruct.NVIC_IRQChannelCmd =ENABLE;
    //������ռ���ȼ�Ϊ1
    NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority=1;
    //�������ȼ�0
    NVIC_InitStruct.NVIC_IRQChannelSubPriority=1;
    //��ʼ�������ж�
    NVIC_Init(&NVIC_InitStruct);
    DMA_ClearITPendingBit(DMA2_IT_TC3);
    DMA_Cmd(DMA2_Channel3, ENABLE);
}
void DMX_DMA_TX_Init(void)
{
    //����DMAʱ��
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA2, ENABLE);
    //DMA��ʼ���ṹ��
    DMA_InitTypeDef DMA_InitStructure = {0};
    //DMAͨ���ָ�Ĭ��ֵ
    DMA_DeInit(DMA2_Channel5);
    //����DMA�����ַ
    DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)(&UART4->DATAR); /* USART2->DATAR:0x40004404 */
    //���������˵�ַ
    s_tx_active_idx = 0u;
    s_tx_ready_idx  = 0u;
    s_tx_need_prep  = 1u;
    DMA_InitStructure.DMA_MemoryBaseAddr = (u32)(dmx_tx_buf[0]);
    //��������ΪԴͷ����Ŀ��DST(����ΪĿ��) SRC(����ΪԴͷ)
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralDST;    //DST(����ΪĿ��) SRC(����ΪԴͷ)
    //����DMA���˴���
    DMA_InitStructure.DMA_BufferSize = 513;
    //�������Ƿ��Լ�1
    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
    //���ֽ�Ϊ��λ
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    //�Ƿ�ѭ������                                  ��ѭ��
    DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;
    //�������ȼ�
    DMA_InitStructure.DMA_Priority = DMA_Priority_VeryHigh;
    //�Ƿ����ݵ�����
    DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;
    //��ʼ��DMA
    DMA_Init(DMA2_Channel5, &DMA_InitStructure);
}
void DMX_Timer_TX_Init(void)
{
    TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure={0};
    NVIC_InitTypeDef         NVIC_InitStructure={0};

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM6, ENABLE);       //ʹ��TIM1ʱ��

    TIM_TimeBaseStructure.TIM_Period = 10000-1;                    //ָ���´θ����¼�ʱҪ���ص���Զ����¼��ؼĴ����е�����ֵ��
    TIM_TimeBaseStructure.TIM_Prescaler = (uint16_t)((SystemCoreClock / 1000000u) - 1u);                  //ָ�����ڻ���TIMʱ�ӵ�Ԥ��Ƶ��ֵ��
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;    //ʱ�ӷ�Ƶ����
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;//TIM����ģʽ�����ϼ���ģʽ
    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM6, &TIM_TimeBaseStructure);            //����ָ���Ĳ�����ʼ��TIMx��ʱ�������λ

    //�����ʱ���ж�λ
    TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
    //��ʼ��TIM NVIC�������ж����ȼ�����
    NVIC_InitStructure.NVIC_IRQChannel = TIM6_IRQn;         //TIM1�ж�
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;  //������ռ���ȼ�0
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 3;         //������Ӧ���ȼ�3
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;            //ʹ��ͨ��1�ж�
    NVIC_Init(&NVIC_InitStructure);                            //��ʼ��NVIC

    TIM_ITConfig(TIM6,TIM_IT_Update,ENABLE ); //ʹ��TIM1�жϣ����������ж�

    TIM_Cmd(TIM6, ENABLE); //TIM1ʹ��
}
void DMX_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_InitTypeDef GPIO_InitStruct= {0};
    GPIO_InitStruct.GPIO_Mode=GPIO_Mode_Out_PP;
    GPIO_InitStruct.GPIO_Pin=GPIO_Pin_9;
    GPIO_InitStruct.GPIO_Speed=GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStruct);
    GPIO_WriteBit(GPIOB, GPIO_Pin_9, Bit_RESET); /* 非发送模式一律默认拉低（接收/安全态） */

    dmx_tx_buf[0][0] = 0u;
    memcpy(&dmx_tx_buf[0][1], dmx_data, 512);
    dmx_tx_buf[1][0] = 0u;
    memcpy(&dmx_tx_buf[1][1], dmx_data, 512);

    //ѡ��DMX���ͻ��߽���
    if (CFG->gongzuo_moshi == GONGZUO_MODE_DMX_IN ||
        CFG->gongzuo_moshi == GONGZUO_MODE_DMX_NET_IN ||
        CFG->gongzuo_moshi == GONGZUO_MODE_DMX_IN_NET_OUT) {
        GPIO_WriteBit(GPIOB, GPIO_Pin_9, Bit_RESET);
        DMX_USART_RX_Init();
        DMX_DMA_RX_Init();
        USART_DMACmd(UART4, USART_DMAReq_Rx, ENABLE);
    }else if (CFG->gongzuo_moshi == GONGZUO_MODE_DMX_OUT_NET_IN) {
        GPIO_WriteBit(GPIOB, GPIO_Pin_9, Bit_SET);
        DMX_USART_TX_Init();
        DMX_DMA_TX_Init();
        USART_DMACmd(UART4, USART_DMAReq_Tx, ENABLE);
        DMX_Timer_TX_Init();
    }
}
