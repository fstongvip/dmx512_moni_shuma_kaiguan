#ifndef USER_SHUMALIANG_H_
#define USER_SHUMALIANG_H_

#include "ch32v30x.h"
#include "stepper.h"
#include "ART_NET.h"

// 归零状态定义
#define GUILING_CHENGGONG           0
#define GUILING_PRE_OFFSET          1  // 【新增】：执行“归零前偏移(500步)”
#define SHUNSHIZHEN_ZHUNBEI         2  // 脱离光电
#define NISHIZHEN_ZHAOLING          3  // 全速找零
#define SHUNSHIZHEN_SHILING         4  // 慢速脱开
#define NISHIZHEN_JIANSU_ZHAOLING   5  // 精准触碰原点
#define GUILING_STOPPED             6

typedef struct {
    // 1. 细分换算相关
    float    _xishu;
    uint32_t _maxPos;          // 细分(步/圈) * 减速比
    int32_t  chushihua_bushu;  // 理论居中零点步数

    // 2. 上位机下发的 7 大核心运动参数
    float    _maxSpeed;        // 最大速度 (Hz)
    float    _accel;           // 加速度 (Hz/s)
    float    _ZeroSpeed;       // 归零速度 (Hz)
    int32_t  zero_offset;      // 零点偏移 (步)
    int32_t  pre_zero_offset;  // 归零前偏移 (步)
    uint8_t  auto_zero;        // 上电自动归零 (1=是, 0=否)

    // 3. 运行与状态控制
    uint8_t  _ZeroState;
    int32_t  pre_offset_target;// 预偏移目标步数
    uint8_t  last_dmx_speed;
    uint8_t  last_dmx_zero;
    uint16_t off_raw;          // 原始零点角度
    uint8_t  stop_hold;        // 1=手动停止锁：DMX 控制不再启动该电机
    uint8_t  hold_snap[5];     // 停车时锁存的 5 个控制通道，任一通道变化即自动解锁
    uint32_t zero_start_ms;    // 本轮归零开始时间
    uint8_t  zero_timed_out;   // 1=归零动作真实超时（30s），需报警
    uint8_t  zero_invalid;     // 1=断线安全停机导致原点失效（非超时故障）
} DMX_Motor_Control_t;

extern DMX_Motor_Control_t dmx_motors[MOTOR_NUM];

void ShuMaInit(void);
void ShuMaLoop(void);

/* 位置窗口安全钳位 */
int32_t ShuMa_PosMax(uint8_t id);
int32_t ShuMa_PosMin(uint8_t id);
int32_t ShuMa_ClampPos(uint8_t id, int32_t pos);

/* 上位机参数统一配置接口（下发 7 个参数时调用） */
void ShuMa_SetMotorParams(uint8_t id, 
                          uint16_t xifen, 
                          float max_spd, 
                          float accel, 
                          float zero_spd, 
                          int32_t zero_off, 
                          int32_t pre_zero_off, 
                          uint8_t auto_zero);

/* 参数变更 -> 延迟保存与重初始化机制 */
void ShuMa_SyncParamCache(void);
void ShuMa_MarkParamChanged(uint8_t id);
void ShuMa_ReinitMotor(uint8_t id);
void ShuMa_RequestReinit(uint8_t id);
void ShuMa_RequestSave(void);

/* 整机配置工具接口：参数块填充 / 整块覆盖生效 */
u8 ShuMa_SaveParams(void);
void ShuMa_FillParamBlock(motor_param_cfg_t *p);
void ShuMa_ApplyParamBlock(const motor_param_cfg_t *p);
void ShuMa_StartZero(uint8_t id);
void ShuMa_FailSafeStop(void);

#endif