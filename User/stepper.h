#ifndef __STEPPER_H
#define __STEPPER_H

#include "ch32v30x.h"
#include <stdbool.h>

#define MOTOR_NUM       8
#define TICK_FREQ       50000 // 50kHz 基准

#define STEPPER_PIN_HIGH(port, pin) ((port)->BSHR = (pin))
#define STEPPER_PIN_LOW(port, pin)  ((port)->BCR  = (pin))

typedef enum {
    MODE_IDLE = 0,
    MODE_1_CW,
    MODE_2_CCW,
    MODE_3_POS,
    MODE_4_ZERO
} Motor_Mode_e;

typedef struct {
    GPIO_TypeDef* pul_port;
    uint16_t      pul_pin;
    GPIO_TypeDef* dir_port;
    uint16_t      dir_pin;

    volatile int32_t current_pos;
    volatile int32_t target_pos;
    volatile int8_t  dir;
    volatile bool    is_running;

    uint32_t accumulator;
    volatile uint32_t step_rate;
    uint8_t  pulse_state;

    float cur_speed;
    float target_speed;
    float min_speed;
    
    // 【解耦硬件参数】：支持上位机独立配置
    float max_speed;        // 上位机：最大速度 (Hz)
    float accel;            // 上位机：加速度 (Hz/s)
    float decel;            // 刹车减速度 (Hz/s)
    float inv_2_decel;      // 预计算倒数：1 / (2 * decel)

    volatile Motor_Mode_e mode;
} Stepper_t;

extern Stepper_t motors[MOTOR_NUM];

void Stepper_Init_All(void);
void Stepper_Stop(uint8_t id);
void Stepper_SetMode(uint8_t id, Motor_Mode_e mode, int32_t target_pos, float speed);
void Stepper_Plan_Update(uint8_t id, float dt_sec);

// 【新增】：给上位机随时热更新参数的初始化/重配置函数
void Stepper_SetParam(uint8_t id, float max_speed, float accel, float decel);

#endif