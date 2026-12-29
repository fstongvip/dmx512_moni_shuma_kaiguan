#include "tiaoquan.h"
#include "ART_NET.h"
#include "debug.h"
#include <stdio.h>
#include <string.h>

extern peizhi_cfg_t *CFG;
extern uint8_t dmx_data[512];
extern u16 DMX_A;
extern uint32_t volatile LocalTime;

TQ_Axis_t tq_axes[MOTOR_NUM];

/* 零位检测针 / 开关输入：PE15..PE8 依次对应 0..7 路（沿用原接线） */
static const uint16_t s_gpio_pin[MOTOR_NUM] = {
    GPIO_Pin_15, GPIO_Pin_14, GPIO_Pin_13, GPIO_Pin_12,
    GPIO_Pin_11, GPIO_Pin_10, GPIO_Pin_9,  GPIO_Pin_8
};

static uint8_t s_gpio_last[MOTOR_NUM];      /* 上次读到的开关电平 */
static uint8_t s_dmx_last_hi[MOTOR_NUM];    /* 上次的 DMX 方向（1 = >=128） */

/* ---------------- Flash 参数块 ---------------- */
#define SAVE_DELAY_MS       500
#define SAVE_DELAY_MAX      20

static __attribute__((aligned(4))) motor_param_cfg_t s_param_cfg;
static uint8_t  s_param_valid = 0;
static uint8_t  s_save_req    = 0;
static uint32_t s_save_tick   = 0;
static uint16_t s_save_frames = 0;
static uint8_t  s_reinit_mask = 0;

static void Tq_ApplyCfg (uint8_t id);

static void Tq_LoadParamCfg (void) {
    ARTNET_ReadParam(&s_param_cfg, (uint32_t)sizeof(s_param_cfg));
    if ((s_param_cfg.magic == PARAM_MAGIC) &&
        (s_param_cfg.check == ARTNET_ParamChecksum(&s_param_cfg))) {
        s_param_valid = 1;
        printf("TiaoQuan params loaded from flash\r\n");
    } else {
        s_param_valid = 0;
        memset(&s_param_cfg, 0, sizeof(s_param_cfg));
        printf("No valid tiaoquan param block, use default N/V\r\n");
    }
}

/* V 同时作为最高速度；加减速按 V 的固定倍数给，保证"跳一下"干脆利落 */
static void Tq_ApplySpeed (uint8_t id) {
    float v = (float)tq_axes[id].speed;
    float acc = v * 4.0f;
    if (acc < 1000.0f)  acc = 1000.0f;
    if (acc > 50000.0f) acc = 50000.0f;
    motors[id].min_speed = 300.0f;
    Stepper_SetParam(id, v, acc, acc * 1.5f);
}

/* 把参数块的一行装进该路（N / V 落位并做范围保护） */
static void Tq_ApplyCfg (uint8_t id) {
    if (id >= MOTOR_NUM) return;

    if (s_param_valid) {
        tq_axes[id].pulses = s_param_cfg.xifen[id];
        tq_axes[id].speed  = s_param_cfg.max_speed[id];
    } else {
        tq_axes[id].pulses = Default_param_cfg.xifen[id];
        tq_axes[id].speed  = Default_param_cfg.max_speed[id];
    }

    if (tq_axes[id].pulses < TQ_N_MIN) tq_axes[id].pulses = 1000;
    if (tq_axes[id].speed  < TQ_V_MIN) tq_axes[id].speed  = 2000;
    if (tq_axes[id].speed  > TQ_V_MAX) tq_axes[id].speed  = TQ_V_MAX;

    Tq_ApplySpeed(id);
}

/* ---------------- 参数块读写（153 字节配置报文里那一块） ---------------- */

void TqFillParamBlock (motor_param_cfg_t *p) {
    memset(p, 0, sizeof(*p));
    for (uint8_t i = 0; i < MOTOR_NUM; i++) {
        p->xifen[i]     = tq_axes[i].pulses;   /* 第 1 列 = N 脉冲数 */
        p->max_speed[i] = tq_axes[i].speed;    /* 第 2 列 = V 速度   */
    }
    p->magic = PARAM_MAGIC;
    p->check = ARTNET_ParamChecksum(p);
}

void TqApplyParamBlock (const motor_param_cfg_t *src) {
    s_param_cfg = *src;
    s_param_cfg.magic = PARAM_MAGIC;
    s_param_cfg.check = ARTNET_ParamChecksum(&s_param_cfg);
    s_param_valid = 1;
    for (uint8_t i = 0; i < MOTOR_NUM; i++) {
        if (tq_axes[i].pulses != src->xifen[i] || tq_axes[i].speed != src->max_speed[i]) {
            Tq_ApplyCfg(i);
        }
    }
}

u8 TqSaveParams (void) {
    TqFillParamBlock(&s_param_cfg);
    s_param_valid = 1;
    return ARTNET_SaveConfigEx((const u8 *)&s_param_cfg, (u32)sizeof(s_param_cfg));
}

/* ---------------- 参数访问 ---------------- */

uint8_t TqSetAxis(uint8_t id, uint32_t pulses, uint32_t speed)
{
    if (id >= MOTOR_NUM) return 0;
    if (pulses < TQ_N_MIN || pulses > (uint32_t)TQ_N_MAX) return 0;
    if (speed  < TQ_V_MIN || speed  > (uint32_t)TQ_V_MAX) return 0;

    tq_axes[id].pulses = (uint16_t)pulses;
    tq_axes[id].speed  = (uint16_t)speed;
    Tq_ApplySpeed(id);
    /* 同步缓存，避免后续 TqMarkParamChanged/重初始化把新值覆盖回旧 Flash 参数 */
    TqFillParamBlock(&s_param_cfg);
    s_param_valid = 1;
    return 1;
}

uint16_t TqGetPulses (uint8_t id) { return (id < MOTOR_NUM) ? tq_axes[id].pulses : 0; }
uint16_t TqGetSpeed  (uint8_t id) { return (id < MOTOR_NUM) ? tq_axes[id].speed  : 0; }

uint8_t TqGpioLevel (uint8_t id) {
    if (id >= MOTOR_NUM) return 0;
    return GPIO_ReadInputDataBit(GPIOE, s_gpio_pin[id]) ? 1 : 0;
}

uint8_t TqDmxDir (uint8_t id) {
    if (id >= MOTOR_NUM || ((u32)DMX_A + id) >= 512u) return TQ_DIR_CW;
    return (dmx_data[DMX_A + id] >= 128) ? TQ_DIR_CCW : TQ_DIR_CW;
}

void TqStopAll(void)
{
    for(uint8_t i = 0; i < MOTOR_NUM; i++) Stepper_Stop(i);
}

/* ---------------- 跳动作 ---------------- */

void TqJump (uint8_t id, uint8_t dir) {
    if (id == 255) {
        for (uint8_t i = 0; i < MOTOR_NUM; i++) TqJump(i, dir);
        return;
    }
    if (id >= MOTOR_NUM) return;

    if (dir == TQ_DIR_STOP) { Stepper_Stop(id); return; }

    uint16_t n = tq_axes[id].pulses;
    if (n == 0) return;

    /* 从"当前位置"算相对目标：正着走 N 步 / 倒着走 N 步，
     * 用位置模式收口，脉冲数一定是 N（跑动中被新指令打断也按新 N 重算） */
    int32_t steps  = (int32_t)n;
    int32_t target = (dir == TQ_DIR_CW) ? (motors[id].current_pos + steps)
                                        : (motors[id].current_pos - steps);

    Stepper_SetMode(id, MODE_3_POS, target, (float)tq_axes[id].speed);
}

/* ---------------- 延迟重载 / 延迟落盘 ---------------- */

void TqMarkParamChanged (uint8_t id) {
    if (id >= MOTOR_NUM) return;
    /* 同步运行中参数到 s_param_cfg，防止下拍 Tq_ApplyCfg 覆写刚下发的 N/V */
    TqFillParamBlock(&s_param_cfg);
    s_param_valid = 1;
}

void TqRequestReinit (uint8_t id) {
    if (id == 0xFF) {
        s_reinit_mask = (uint8_t)((1u << MOTOR_NUM) - 1u);
    } else if (id < MOTOR_NUM) {
        s_reinit_mask |= (uint8_t)(1u << id);
    }
}

void TqRequestSave (void) {
    s_save_req    = 1;
    s_save_tick   = LocalTime;
    s_save_frames = 0;
}

static void Tq_HandlePending (void) {
    if (s_reinit_mask) {
        uint8_t mask = s_reinit_mask;
        s_reinit_mask = 0;
        for (uint8_t i = 0; i < MOTOR_NUM; i++) {
            if (mask & (uint8_t)(1u << i)) Tq_ApplyCfg(i);
        }
    }

    if (s_save_req) {
        if (s_save_frames < 0xFFFF) s_save_frames++;
        if (((uint32_t)(LocalTime - s_save_tick) >= SAVE_DELAY_MS) || (s_save_frames >= SAVE_DELAY_MAX)) {
            /* 处于 2s 写盘冷却期内时保留 s_save_req，到期自动补写，避免丢配置 */
            if (ARTNET_SaveCooldownLeftMs() > 0u) return;
            s_save_req = 0;
            if(TqSaveParams()) printf("TiaoQuan params saved\r\n");
        }
    }
}

/* ---------------- 初始化 / 主循环 ---------------- */

void TqInit (void) {
    Stepper_Init_All();

    RCC_APB2PeriphClockCmd (RCC_APB2Periph_GPIOE, ENABLE);
    GPIO_InitTypeDef gpio;
    memset(&gpio, 0, sizeof(gpio));
    gpio.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10 | GPIO_Pin_11 |
                   GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init (GPIOE, &gpio);

    Tq_LoadParamCfg();

    /* DMX_A 由 App_UpdateDmxBase() 按跳泉所需的 8 通道统一钳位，
       此处不得再按 1..512 重算，否则末端地址会越过 dmx_data[511]。 */

    for (uint8_t i = 0; i < MOTOR_NUM; i++) {
        Tq_ApplyCfg(i);
        s_gpio_last[i]   = TqGpioLevel(i);            /* 上电先对齐电平，不触发 */
        s_dmx_last_hi[i] = (dmx_data[DMX_A + i] >= 128) ? 1 : 0;
    }

    /* 上电动作：8 路各以 V 顺时针跑 N 个脉冲（等驱动器上电稳定） */
    Delay_Ms(50);
    for (uint8_t i = 0; i < MOTOR_NUM; i++) TqJump(i, TQ_DIR_CW);

    printf("TiaoQuan ready, motor0 N=%d V=%d\r\n",
           (int)tq_axes[0].pulses, (int)tq_axes[0].speed);
}

void TqLoop (void) {
    u8 dmx_ok = ((u32)DMX_A + (u32)MOTOR_NUM <= 512u) ? 1u : 0u;
    Tq_HandlePending();

    for (uint8_t i = 0; i < MOTOR_NUM; i++) {
        /* 跳泉坐标只是相对累计值；空闲时重定标，避免长期运行发生 int32 溢出。 */
        if(!motors[i].is_running &&
           (motors[i].current_pos > 1073741824 || motors[i].current_pos < -1073741824))
        {
            motors[i].current_pos = 0;
            motors[i].target_pos = 0;
        }

        /* 1) 零位针当开关：电平一变就按新电平跳一次 */
        uint8_t g = TqGpioLevel(i);
        if (g != s_gpio_last[i]) {
            s_gpio_last[i] = g;
            TqJump(i, g ? TQ_DIR_CCW : TQ_DIR_CW);
        }

        /* 2) DMX：跨过 128 才触发，避免同一电平持续重发 */
        if (dmx_ok) {
            uint8_t hi = (dmx_data[DMX_A + i] >= 128) ? 1 : 0;
            if (hi != s_dmx_last_hi[i]) {
                s_dmx_last_hi[i] = hi;
                TqJump(i, hi ? TQ_DIR_CCW : TQ_DIR_CW);
            }
        }
    }
}
