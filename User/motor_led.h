#ifndef USER_MOTOR_LED_H_
#define USER_MOTOR_LED_H_

#include "ch32v30x.h"

/* 初始化 8 路步进电机双状态灯（S_LED_1_1..S_LED_2_8，仅数码量 / 跳泉板调用）。
 * 调用后会启动 400ms 非阻塞流水自检（M1->M8 依次点亮 50ms）。 */
void MotorLed_Init(void);

/* 周期刷新函数，建议每 20ms 在主循环中调用一次（基于 g_ms_tick，非阻塞）。
 *   is_digital : 1 = 数码量模式（含归零/超时/手动停止锁显示）
 *                0 = 跳泉模式
 *   fail_safe  : 1 = DMX/Art-Net 断线安全停机中 */
void MotorLed_Update(uint8_t is_digital, uint8_t fail_safe);

#endif /* USER_MOTOR_LED_H_ */
