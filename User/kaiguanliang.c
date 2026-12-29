#include "kaiguanliang.h"
#include "ch32v30x.h"
#include "ART_NET.h"
#include "app_mode.h"          /* App_UpdateDmxBase：DMX 起始地址统一钳位 */

extern uint8_t dmx_data[512];
extern peizhi_cfg_t *CFG;
extern u16 DMX_A;

#define KG_GPIOA_PINS  (GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_6 | GPIO_Pin_7)
#define KG_GPIOB_PINS  (GPIO_Pin_0 | GPIO_Pin_1)
#define KG_GPIOE_PINS  (GPIO_Pin_9 | GPIO_Pin_11 | GPIO_Pin_13 | GPIO_Pin_14)
#define KG_GPIOD_PINS  (GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15)

static const uint16_t s_kg_pin_a[6] = {
    GPIO_Pin_0, GPIO_Pin_1, GPIO_Pin_2, GPIO_Pin_3, GPIO_Pin_6, GPIO_Pin_7
};
static const uint16_t s_kg_pin_b[2] = { GPIO_Pin_0, GPIO_Pin_1 };
static const uint16_t s_kg_pin_e[4] = { GPIO_Pin_9, GPIO_Pin_11, GPIO_Pin_13, GPIO_Pin_14 };
static const uint16_t s_kg_pin_d[4] = { GPIO_Pin_12, GPIO_Pin_13, GPIO_Pin_14, GPIO_Pin_15 };

static inline void KaiGuan_WritePort(GPIO_TypeDef *port, const uint8_t *ch,
                                     const uint16_t *pins, uint8_t count)
{
    uint32_t set_mask = 0;
    uint32_t clr_mask = 0;
    for (uint8_t i = 0; i < count; i++) {
        if (ch[i] > 127u) set_mask |= pins[i];
        else              clr_mask |= pins[i];
    }
    /* BSHR 低 16 位置位、高 16 位复位：单次原子更新整个端口，无毛刺且避免 16 次函数调用 */
    port->BSHR = set_mask | (clr_mask << 16);
}

void KaiGuanSafeOff(void)
{
    GPIOA->BCR = KG_GPIOA_PINS;
    GPIOB->BCR = KG_GPIOB_PINS;
    GPIOE->BCR = KG_GPIOE_PINS;
    GPIOD->BCR = KG_GPIOD_PINS;
}

void KaiGuanInit(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOD | RCC_APB2Periph_GPIOE, ENABLE);

    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_InitStruct.GPIO_Pin = KG_GPIOA_PINS;
    GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.GPIO_Pin = KG_GPIOB_PINS;
    GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.GPIO_Pin = KG_GPIOE_PINS;
    GPIO_Init(GPIOE, &GPIO_InitStruct);

    GPIO_InitStruct.GPIO_Pin = KG_GPIOD_PINS;
    GPIO_Init(GPIOD, &GPIO_InitStruct);

    KaiGuanSafeOff();
    /* 起始地址统一走 App_UpdateDmxBase 钳位 */
    App_UpdateDmxBase();
}

void KaiGuanLoop(void)
{
    const uint8_t *ch;
    /* 16 路窗口必须完整落在 dmx_data[0..511] 内，否则读数组外 */
    if ((u32)DMX_A + 15u >= 512u) return;

    ch = &dmx_data[DMX_A];
    KaiGuan_WritePort(GPIOA, ch + 0,  s_kg_pin_a, 6);
    KaiGuan_WritePort(GPIOB, ch + 6,  s_kg_pin_b, 2);
    KaiGuan_WritePort(GPIOE, ch + 8,  s_kg_pin_e, 4);
    KaiGuan_WritePort(GPIOD, ch + 12, s_kg_pin_d, 4);
}