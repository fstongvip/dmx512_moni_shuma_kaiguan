#include "motor_led.h"
#include "stepper.h"
#include "shumaliang.h"
#include "ch32v30x_it.h"

/* 原理图 xqpq_64et_1 第 3 页：LED22..LED37 阳极接 +3.3V，阴极经 4.7k 接 MCU，
 * 低电平灌电流点亮（1 = 低电平亮，0 = 高电平灭）。 */
#define MOTOR_LED_ACTIVE_LOW    1

/* 流水自检：上电后 M1..M8 每路依次点亮 50ms，总计 400ms（非阻塞） */
#define MLED_BOOT_STEP_MS       50u
#define MLED_BOOT_TOTAL_MS      (MLED_BOOT_STEP_MS * MOTOR_NUM)

/* 严格对应原理图 xqpq_64et_1 第 2/3 页与 PCB 端子位置（左灯靠 DIRx，右灯靠 PULx）：
 *   M1: S_LED_1_1 = PB12 (LED23/R121), S_LED_2_1 = PB13 (LED22/R120)
 *   M2: S_LED_1_2 = PB14 (LED25/R123), S_LED_2_2 = PB15 (LED24/R122)
 *   M3: S_LED_1_3 = PD8  (LED27/R125), S_LED_2_3 = PD9  (LED26/R124)
 *   M4: S_LED_1_4 = PD10 (LED29/R127), S_LED_2_4 = PD11 (LED28/R126)
 *   M5: S_LED_1_5 = PD12 (LED31/R129), S_LED_2_5 = PD13 (LED30/R128)
 *   M6: S_LED_1_6 = PD14 (LED33/R131), S_LED_2_6 = PD15 (LED32/R130)
 *   M7: S_LED_1_7 = PA8  (LED35/R133), S_LED_2_7 = PA11 (LED34/R132)
 *   M8: S_LED_1_8 = PA12 (LED37/R135), S_LED_2_8 = PA15 (LED36/R134)
 * 避开了 USART1 (PA9/PA10) 与 SWD (PA13/PA14)；CH32V307 无 JTAG，PA15 可直接用。 */
static const struct {
    GPIO_TypeDef *dir_port;  /* 左灯 S_LED_1_x（DIR 侧） */
    uint16_t      dir_pin;
    GPIO_TypeDef *pul_port;  /* 右灯 S_LED_2_x（PUL 侧） */
    uint16_t      pul_pin;
} s_led_pin[MOTOR_NUM] = {
    {GPIOB, GPIO_Pin_12, GPIOB, GPIO_Pin_13}, /* M1 */
    {GPIOB, GPIO_Pin_14, GPIOB, GPIO_Pin_15}, /* M2 */
    {GPIOD, GPIO_Pin_8,  GPIOD, GPIO_Pin_9 }, /* M3 */
    {GPIOD, GPIO_Pin_10, GPIOD, GPIO_Pin_11}, /* M4 */
    {GPIOD, GPIO_Pin_12, GPIOD, GPIO_Pin_13}, /* M5 */
    {GPIOD, GPIO_Pin_14, GPIOD, GPIO_Pin_15}, /* M6 */
    {GPIOA, GPIO_Pin_8,  GPIOA, GPIO_Pin_11}, /* M7 */
    {GPIOA, GPIO_Pin_12, GPIOA, GPIO_Pin_15}  /* M8 */
};

/* 与 shumaliang.c / tiaoquan.c 一致：PE15..PE8 对应 0..7 路原点/触发输入 */
static const uint16_t s_sensor_pin[MOTOR_NUM] = {
    GPIO_Pin_15, GPIO_Pin_14, GPIO_Pin_13, GPIO_Pin_12,
    GPIO_Pin_11, GPIO_Pin_10, GPIO_Pin_9,  GPIO_Pin_8
};

static uint8_t  s_inited = 0;
static uint32_t s_init_ms = 0;
static uint32_t s_pul_toggle_ms[MOTOR_NUM];
static uint8_t  s_pul_phase[MOTOR_NUM];

static inline void mled_write(GPIO_TypeDef *port, uint16_t pin, uint8_t on)
{
#if MOTOR_LED_ACTIVE_LOW
    if (on) port->BCR  = pin;
    else    port->BSHR = pin;
#else
    if (on) port->BSHR = pin;
    else    port->BCR  = pin;
#endif
}

static inline void mled_set_pair(uint8_t id, uint8_t dir_on, uint8_t pul_on)
{
    mled_write(s_led_pin[id].dir_port, s_led_pin[id].dir_pin, dir_on);
    mled_write(s_led_pin[id].pul_port, s_led_pin[id].pul_pin, pul_on);
}

/* 按当前速度计算 PUL 右灯闪烁半周期（低速 250ms，高速 50ms） */
static uint32_t mled_pul_half_period(const Stepper_t *m)
{
    float spd = m->cur_speed;
    float max_s = m->max_speed;
    if (spd < 0.0f) spd = 0.0f;
    if (max_s <= 500.0f) return 150u;
    if (spd <= 500.0f)   return 250u;
    if (spd >= max_s)    return 50u;
    {
        float ratio = (spd - 500.0f) / (max_s - 500.0f);
        return (uint32_t)(250.0f - ratio * 200.0f);
    }
}

void MotorLed_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOD, ENABLE);

    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;

    gpio.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_11 | GPIO_Pin_12 | GPIO_Pin_15;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_Init(GPIOB, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_8  | GPIO_Pin_9  | GPIO_Pin_10 | GPIO_Pin_11 |
                    GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_Init(GPIOD, &gpio);

    s_init_ms = g_ms_tick;
    for (uint8_t i = 0; i < MOTOR_NUM; i++) {
        mled_set_pair(i, 0u, 0u);
        s_pul_toggle_ms[i] = s_init_ms;
        s_pul_phase[i] = 0u;
    }
    s_inited = 1u;
}

void MotorLed_Update(uint8_t is_digital, uint8_t fail_safe)
{
    uint32_t now;
    uint32_t elapsed;
    uint8_t  fs_on;
    uint8_t  alarm_phase;
    uint8_t  zero_on;
    uint32_t hold_phase;
    uint8_t  hold_on;

    if (!s_inited) return;
    now = g_ms_tick;

    /* 1. 开机 400ms 非阻塞流水自检：快速确认 16 颗 LED 焊接正常 */
    elapsed = (uint32_t)(now - s_init_ms);
    if (elapsed < MLED_BOOT_TOTAL_MS) {
        uint8_t active = (uint8_t)(elapsed / MLED_BOOT_STEP_MS);
        for (uint8_t i = 0; i < MOTOR_NUM; i++) {
            uint8_t on = (i == active) ? 1u : 0u;
            mled_set_pair(i, on, on);
        }
        return;
    }

    /* 公共节拍相位 */
    fs_on       = ((now % 1000u) < 80u) ? 1u : 0u;      /* 断线心跳：每 1s 亮 80ms */
    alarm_phase = ((now / 100u) & 1u) ? 1u : 0u;        /* 超时报警：5Hz 交替急闪 */
    zero_on     = ((now / 250u) & 1u) ? 1u : 0u;        /* 归零中：2Hz 双灯同闪 */
    hold_phase  = now % 1600u;                          /* 手动停止锁：1.6s 双闪 */
    hold_on     = (hold_phase < 80u || (hold_phase >= 160u && hold_phase < 240u)) ? 1u : 0u;

    for (uint8_t i = 0; i < MOTOR_NUM; i++) {
        const Stepper_t *m = &motors[i];

        if (is_digital) {
            const DMX_Motor_Control_t *dm = &dmx_motors[i];

            /* 2. 归零真实超时故障（30s）：左右交替 5Hz 急闪 */
            if (dm->zero_timed_out) {
                s_pul_phase[i] = 0u;
                mled_set_pair(i, alarm_phase, (uint8_t)(!alarm_phase));
                continue;
            }

            /* 3. 归零进行中（即使无 DMX 也独立完成）：双灯同步 2Hz 闪烁 */
            if (dm->_ZeroState != GUILING_CHENGGONG && !dm->stop_hold) {
                s_pul_phase[i] = 0u;
                mled_set_pair(i, zero_on, zero_on);
                continue;
            }
        }

        /* 4. DMX/Art-Net 断线安全停机：双灯同步心跳闪 */
        if (fail_safe) {
            s_pul_phase[i] = 0u;
            mled_set_pair(i, fs_on, fs_on);
            continue;
        }

        if (is_digital) {
            const DMX_Motor_Control_t *dm = &dmx_motors[i];

            /* 5. 手动停止锁：左灯每 1.6s 双闪，右灯灭 */
            if (dm->stop_hold) {
                s_pul_phase[i] = 0u;
                mled_set_pair(i, hold_on, 0u);
                continue;
            }
        }

        /* 6. 正常运行中：左灯指示方向（正灭/反亮），右灯随速度变频闪烁 */
        if (m->is_running) {
            uint32_t half = mled_pul_half_period(m);
            if ((uint32_t)(now - s_pul_toggle_ms[i]) >= half) {
                s_pul_toggle_ms[i] = now;
                s_pul_phase[i] ^= 1u;
            }
            mled_set_pair(i, (m->dir < 0) ? 1u : 0u, s_pul_phase[i]);
            continue;
        }

        /* 7. 空闲静止：右灯灭，左灯实时反映 PE15..PE8 零位/触发输入（低有效） */
        s_pul_phase[i] = 0u;
        s_pul_toggle_ms[i] = now;
        mled_set_pair(i, (GPIOE->INDR & s_sensor_pin[i]) ? 0u : 1u, 0u);
    }
}
