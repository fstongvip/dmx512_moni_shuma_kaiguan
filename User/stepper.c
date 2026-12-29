#include "stepper.h"
// 参数名称	协议/结构体类型	安全取值范围	推荐默认值	单位	说明
// 1. 细分 (步/圈)	uint16_t	800 ~ 25600	6400	步/圈	必须匹配驱动器拨码，禁止填 0
// 2. 最大速度	漂浮/ 'uint1uint16_t	500 ~ 25000	25000	Hz （步/秒）	受 50kHz 定时器物理上限约束
// 3. 加速度	漂浮/ 'uint16_tuint16_t	1000 ~ 50000	5000 ~ 35000	Hz/s （步/秒²）	重载填 5000，轻载跟手填 35000
// 4. 归零速度	漂浮/ 'uiuint16_t	300 ~ 2500	1000	Hz （步/秒）	过快会导致光电消抖滞后而冲过头
// 5. 零点偏移	int32_t/ 'int16_tint16_t	-3200 ~ +3200
// (或 0 ~ 细分数)	0	步	对应机械装配公差校准（±半圈内）
// 6. 归零前偏移	int32_t/ 'uint16uint16_t	0 ~ 2000	500	步	建议不超过细分数的 1/4，防撞死
// 7. 上电自动归零	uint8_t	0 或 1	1	布尔开关	0 = 关（待机），1 = 开（自动归零）
Stepper_t motors[MOTOR_NUM];
#define STEPPER_ACC_MAX            16777216u
#define SPEED_TO_STEP_RATE_FACTOR  ((float)STEPPER_ACC_MAX / (float)TICK_FREQ)

/* 引脚映射严格对应原理图 xqpq_64et_1（喷泉数码量控制板单芯片 2.0，CH32V307VCT6）：
 *   M1: D1=PC10, P1=PC11   M2: D2=PC12, P2=PD0    M3: D3=PD1, P3=PD2    M4: D4=PD3, P4=PD4
 *   M5: D5=PD5,  P5=PD6    M6: D6=PD7,  P6=PB3    M7: D7=PB4, P7=PB5    M8: D8=PB6, P8=PB7
 * 已彻底消除旧版 PB9 与 DMX_EN（RS485 DE/RE）冲突；CH32V307 无 JTAG，仅使用 PA13/PA14 SWD，
 * 切勿调用 GPIO_Remap_SWJ_Disable，以免锁死 SWD 调试口。
 */
static const struct {
    GPIO_TypeDef* pul_port; uint16_t pul_pin; uint32_t rcc_pul;
    GPIO_TypeDef* dir_port; uint16_t dir_pin; uint32_t rcc_dir;
} pin_cfg[MOTOR_NUM] = {
    {GPIOC, GPIO_Pin_11, RCC_APB2Periph_GPIOC, GPIOC, GPIO_Pin_10, RCC_APB2Periph_GPIOC}, /* M1 */
    {GPIOD, GPIO_Pin_0,  RCC_APB2Periph_GPIOD, GPIOC, GPIO_Pin_12, RCC_APB2Periph_GPIOC}, /* M2 */
    {GPIOD, GPIO_Pin_2,  RCC_APB2Periph_GPIOD, GPIOD, GPIO_Pin_1,  RCC_APB2Periph_GPIOD}, /* M3 */
    {GPIOD, GPIO_Pin_4,  RCC_APB2Periph_GPIOD, GPIOD, GPIO_Pin_3,  RCC_APB2Periph_GPIOD}, /* M4 */
    {GPIOD, GPIO_Pin_6,  RCC_APB2Periph_GPIOD, GPIOD, GPIO_Pin_5,  RCC_APB2Periph_GPIOD}, /* M5 */
    {GPIOB, GPIO_Pin_3,  RCC_APB2Periph_GPIOB, GPIOD, GPIO_Pin_7,  RCC_APB2Periph_GPIOD}, /* M6 */
    {GPIOB, GPIO_Pin_5,  RCC_APB2Periph_GPIOB, GPIOB, GPIO_Pin_4,  RCC_APB2Periph_GPIOB}, /* M7 */
    {GPIOB, GPIO_Pin_7,  RCC_APB2Periph_GPIOB, GPIOB, GPIO_Pin_6,  RCC_APB2Periph_GPIOB}  /* M8 */
};

/* 【核心新增】：动态更新参数函数（不会复位定时器和引脚，保证安全） */
void Stepper_SetParam(uint8_t id, float max_speed, float accel, float decel)
{
    if (id >= MOTOR_NUM) return;
    Stepper_t *m = &motors[id];

    // 参数合理性保护
    if (max_speed < 500.0f)   max_speed = 500.0f;
    if (max_speed > 25000.0f) max_speed = 25000.0f; // 硬件 50kHz 最高支持 25000Hz
    if (accel < 500.0f)       accel = 500.0f;
    if (decel < 500.0f)       decel = 500.0f;

    m->max_speed = max_speed;
    m->accel     = accel;
    m->decel     = decel;
    m->inv_2_decel = 1.0f / (2.0f * decel); // 自动预计算倒数，消灭运行时的除法
}

void Stepper_Init_All(void)
{
    for (uint8_t i = 0; i < MOTOR_NUM; i++) {
        RCC_APB2PeriphClockCmd(pin_cfg[i].rcc_pul | pin_cfg[i].rcc_dir, ENABLE);

        GPIO_InitTypeDef gpio = {0};
        gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
        gpio.GPIO_Speed = GPIO_Speed_50MHz;

        gpio.GPIO_Pin = pin_cfg[i].pul_pin;
        GPIO_Init(pin_cfg[i].pul_port, &gpio);
        STEPPER_PIN_HIGH(pin_cfg[i].pul_port, pin_cfg[i].pul_pin);

        gpio.GPIO_Pin = pin_cfg[i].dir_pin;
        GPIO_Init(pin_cfg[i].dir_port, &gpio);
        STEPPER_PIN_HIGH(pin_cfg[i].dir_port, pin_cfg[i].dir_pin);

        motors[i].pul_port     = pin_cfg[i].pul_port;
        motors[i].pul_pin      = pin_cfg[i].pul_pin;
        motors[i].dir_port     = pin_cfg[i].dir_port;
        motors[i].dir_pin      = pin_cfg[i].dir_pin;
        motors[i].current_pos  = 0;
        motors[i].target_pos   = 0;
        motors[i].dir          = 1;
        motors[i].is_running   = false;
        motors[i].accumulator  = 0;
        motors[i].step_rate    = 0;
        motors[i].pulse_state  = 0;
        motors[i].cur_speed    = 500.0f;
        motors[i].min_speed    = 500.0f;
        motors[i].mode         = MODE_IDLE;

        // 默认初始化一套基础参数（后续上位机数据下发会调用 Stepper_SetParam 覆盖）
        Stepper_SetParam(i, 25000.0f, 35000.0f, 45000.0f);
    }

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    TIM_TimeBaseInitTypeDef tb = {0};
    tb.TIM_Period        = (1000000 / TICK_FREQ) - 1;       // 20us 精准周期
    tb.TIM_Prescaler     = (SystemCoreClock / 1000000) - 1; // 1MHz
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &tb);

    TIM2->INTFR = (uint16_t)~TIM_IT_Update;
    TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);

    NVIC_InitTypeDef nvic = {0};
    nvic.NVIC_IRQChannel                   = TIM2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority        = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    TIM_Cmd(TIM2, ENABLE);
}

void Stepper_Stop(uint8_t id)
{
    uint16_t tim2_ie;
    if (id >= MOTOR_NUM) return;
    /* 只屏蔽并按原状态恢复更新中断，避免嵌套调用提前打开或影响其余 7 路节拍 */
    tim2_ie = TIM2->DMAINTENR & TIM_IT_Update;
    TIM2->DMAINTENR &= (uint16_t)~TIM_IT_Update;
    motors[id].is_running  = false;
    motors[id].step_rate   = 0;
    motors[id].cur_speed   = 0.0f;
    motors[id].accumulator = 0;
    motors[id].pulse_state = 0;
    STEPPER_PIN_HIGH(motors[id].pul_port, motors[id].pul_pin);
    if (tim2_ie) TIM2->DMAINTENR |= TIM_IT_Update;
}

void Stepper_SetMode(uint8_t id, Motor_Mode_e mode, int32_t target_pos, float speed)
{
    uint16_t tim2_ie;
    if (id >= MOTOR_NUM) return;
    Stepper_t *m = &motors[id];

    // 约束在当前电机独立的 max_speed 和 min_speed 之间
    if (speed > m->max_speed) speed = m->max_speed;
    if (speed < m->min_speed) speed = m->min_speed;

    if (mode == MODE_4_ZERO) {
        Stepper_Stop(id);
        tim2_ie = TIM2->DMAINTENR & TIM_IT_Update;
        TIM2->DMAINTENR &= (uint16_t)~TIM_IT_Update;
        m->mode        = mode;
        m->target_speed = speed;
        m->current_pos = 0;
        m->target_pos  = 0;
        if (tim2_ie) TIM2->DMAINTENR |= TIM_IT_Update;
        return;
    }

    tim2_ie = TIM2->DMAINTENR & TIM_IT_Update;
    TIM2->DMAINTENR &= (uint16_t)~TIM_IT_Update;

    m->mode = mode;
    m->target_speed = speed;

    if (mode == MODE_3_POS) {
        if (!m->is_running) {
            if (target_pos != m->current_pos) {
                m->target_pos = target_pos;
                m->dir = (target_pos > m->current_pos) ? 1 : -1;

                if (m->dir > 0) STEPPER_PIN_LOW(m->dir_port, m->dir_pin);
                else            STEPPER_PIN_HIGH(m->dir_port, m->dir_pin);

                m->cur_speed = m->min_speed;
                m->step_rate = (uint32_t)(m->cur_speed * SPEED_TO_STEP_RATE_FACTOR);
                m->accumulator = 0;
                m->is_running = true;
            }
        } else {
            m->target_pos = target_pos;
        }
    }
    else if (mode == MODE_1_CW) {
        m->dir = 1;
        STEPPER_PIN_LOW(m->dir_port, m->dir_pin);
        if (!m->is_running) {
            m->cur_speed = m->min_speed;
            m->is_running = true;
        }
        m->step_rate = (uint32_t)(m->cur_speed * SPEED_TO_STEP_RATE_FACTOR);
    }
    else if (mode == MODE_2_CCW) {
        m->dir = -1;
        STEPPER_PIN_HIGH(m->dir_port, m->dir_pin);
        if (!m->is_running) {
            m->cur_speed = m->min_speed;
            m->is_running = true;
        }
        m->step_rate = (uint32_t)(m->cur_speed * SPEED_TO_STEP_RATE_FACTOR);
    }

    if (tim2_ie) TIM2->DMAINTENR |= TIM_IT_Update;
}

void Stepper_Plan_Update(uint8_t id, float dt_sec)
{
    if (id >= MOTOR_NUM || dt_sec <= 0.0f) return;
    if (dt_sec > 0.05f) dt_sec = 0.05f; /* 防止写 Flash 等短暂阻塞造成速度突跳 */

    Stepper_t *m = &motors[id];
    if (!m->is_running) return;

    if (m->mode == MODE_3_POS) {
        int32_t cur_pos = m->current_pos;
        int32_t tgt_pos = m->target_pos;
        int32_t distance_to_go = tgt_pos - cur_pos;

        if (distance_to_go == 0) {
            Stepper_Stop(id);
            return;
        }

        int8_t needed_dir = (distance_to_go > 0) ? 1 : -1;
        uint32_t steps_left = (distance_to_go > 0) ? (uint32_t)distance_to_go : (uint32_t)(-distance_to_go);

        if (m->dir != needed_dir) {
            m->cur_speed -= m->decel * dt_sec;
            if (m->cur_speed <= 0.0f) {
                m->step_rate   = 0;
                m->accumulator = 0;
                m->dir = needed_dir;

                if (m->dir > 0) STEPPER_PIN_LOW(m->dir_port, m->dir_pin);
                else            STEPPER_PIN_HIGH(m->dir_port, m->dir_pin);

                m->cur_speed = m->min_speed;
            }
        } 
        else {
            float decel_distance = ((m->cur_speed * m->cur_speed) * m->inv_2_decel) * 1.15f;

            if ((float)steps_left <= decel_distance) {
                m->cur_speed -= m->decel * dt_sec;
                if (m->cur_speed < m->min_speed) m->cur_speed = m->min_speed;
            } else if (m->cur_speed < m->target_speed) {
                m->cur_speed += m->accel * dt_sec;
                if (m->cur_speed > m->target_speed) m->cur_speed = m->target_speed;
            } else if (m->cur_speed > m->target_speed) {
                m->cur_speed -= m->decel * dt_sec;
                if (m->cur_speed < m->target_speed) m->cur_speed = m->target_speed;
            }
        }
    } 
    else {
        if (m->cur_speed < m->target_speed) {
            m->cur_speed += m->accel * dt_sec;
            if (m->cur_speed > m->target_speed) m->cur_speed = m->target_speed;
        } else if (m->cur_speed > m->target_speed) {
            m->cur_speed -= m->decel * dt_sec;
            if (m->cur_speed < m->target_speed) m->cur_speed = m->target_speed;
        }
    }

    if (m->cur_speed < 0.0f) m->cur_speed = 0.0f;
    m->step_rate = (uint32_t)(m->cur_speed * SPEED_TO_STEP_RATE_FACTOR);
}

void TIM2_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void TIM2_IRQHandler(void)
{
    if (TIM2->INTFR & TIM_IT_Update) {
        TIM2->INTFR = (uint16_t)~TIM_IT_Update;

        for (uint8_t i = 0; i < MOTOR_NUM; i++) {
            Stepper_t *m = &motors[i];

            if (m->pulse_state) {
                m->pul_port->BSHR = m->pul_pin;
                m->pulse_state = 0;
            }

            if (!m->is_running) continue;

            uint32_t acc = m->accumulator + m->step_rate;
            if (acc >= STEPPER_ACC_MAX) {
                acc -= STEPPER_ACC_MAX;
                m->current_pos += m->dir;

                m->pul_port->BCR = m->pul_pin;
                m->pulse_state = 1;

                if (m->mode == MODE_3_POS && m->current_pos == m->target_pos) {
                    m->is_running = false;
                    m->step_rate  = 0;
                }
            }
            m->accumulator = acc;
        }
    }
}