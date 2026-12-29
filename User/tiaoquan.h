#ifndef __TIAOQUAN_H
#define __TIAOQUAN_H

#include "ch32v30x.h"
#include "stepper.h"
#include "ART_NET.h"

/* ================= 跳泉控制（简化版，从原跳泉工程搬进通用固件） =================
 * 每一路只有两个参数：
 *   N  脉冲数量  1 ~ 65535 步
 *   V  速度      500 ~ 25000 Hz
 *
 * 运行规则：
 *   1) 上电：8 路各以 V 顺时针跑 N 个脉冲（只跑一次）
 *   2) 零位检测针（PE15..PE8）当开关用：
 *        针电平 1 -> 该路以 V 逆时针跑 N 个脉冲
 *        针电平 0 -> 该路以 V 顺时针跑 N 个脉冲
 *      按"电平变化"触发，一边跑一边变电平也不会重复触发
 *   3) DMX：从起始地址起每路占 1 个通道（共 8 路）
 *        通道值 >= 128 -> 逆时针 N 个脉冲
 *        通道值 <  128 -> 顺时针 N 个脉冲
 *      只在该通道跨过 128 时触发一次
 *   GPIO 与 DMX 同拍变化时，以 DMX 为准（后处理覆盖先处理）
 *
 * 注意：本模块的对外符号统一以 Tq 开头，避免和数码量 shumaliang.c 里
 *       的 ShuMa_* 符号在同一个工程里重名。
 * ======================================================================*/

#define TQ_N_MIN        1
#define TQ_N_MAX        65535
#define TQ_V_MIN        500
#define TQ_V_MAX        25000

/* 跳的方向 */
#define TQ_DIR_STOP     0
#define TQ_DIR_CW       1       /* 顺时针 */
#define TQ_DIR_CCW      2       /* 逆时针 */

typedef struct {
    uint16_t pulses;            /* N：每次跳多少个脉冲 */
    uint16_t speed;             /* V：脉冲频率 Hz */
} TQ_Axis_t;

extern TQ_Axis_t tq_axes[MOTOR_NUM];

void TqInit(void);
void TqLoop(void);

/* 跳控制：id = 0..7 单路，255 = 全部 */
void TqJump(uint8_t id, uint8_t dir);

/* 参数访问 */
uint8_t  TqSetAxis(uint8_t id, uint32_t pulses, uint32_t speed);
uint16_t TqGetPulses(uint8_t id);
uint16_t TqGetSpeed(uint8_t id);

/* 状态访问：开关针电平 / 该路 DMX 方向 */
uint8_t TqGpioLevel(uint8_t id);
uint8_t TqDmxDir(uint8_t id);

/* Flash 参数块：沿用 motor_param_cfg_t 的前两列
 *   xifen[i] = N   max_speed[i] = V   其余列一律 0
 */
void TqFillParamBlock(motor_param_cfg_t *p);
void TqApplyParamBlock(const motor_param_cfg_t *src);
u8 TqSaveParams(void);
void TqMarkParamChanged(uint8_t id);
void TqRequestSave(void);
void TqRequestReinit(uint8_t id);
void TqStopAll(void);

#endif
