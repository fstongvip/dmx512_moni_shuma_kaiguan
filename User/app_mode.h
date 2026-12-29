#ifndef __APP_MODE_H
#define __APP_MODE_H

#include "ch32v30x.h"
#include "ART_NET.h"

/* ================= 设备类型分发层 =================
 * 通用固件里四种板子编译成同一个 bin，靠 Flash 配置里的
 * shebeileixing（第 40 字节）在启动时选择跑哪套程序：
 *   1 = 开关量   16 路 GPIO 输出（DMX 通道 >127 = ON）
 *   2 = 模拟量   16 路 PWM      （DMX 通道值直接当占空比）
 *   3 = 数码量   8 路步进电机（角度 / 7 项参数 / 归零）
 *   4 = 跳泉     8 路步进电机（只要 N 脉冲数 / V 速度）
 *   0 = 未定义   只跑网络，不驱动任何输出（上电默认是 3）
 *
 * 类型只能用配置命令改（'C' 写整机配置，或 'T' 只改类型），
 * 改完必须重启：引脚 / 定时器要按新类型重新初始化。
 * ================================================= */

#define APP_TYPE_NONE      SHEBEI_TYPE_NONE
#define APP_TYPE_FROM_CFG  (CFG->shebeileixing)

void    App_Init(void);                 /* ARTNET_Init 之后调用：按类型初始化对应模块 */
void    App_Run(void);                  /* 类型只判断一次，进各自的 while(1)，永不返回 */

uint8_t App_GetType(void);              /* 当前生效的设备类型（已做过合法性归一） */
void    App_UpdateDmxBase(void);         /* 由 CFG->dmx_start_addr 重算 DMX_A */
uint8_t App_DmxWindowOk(void);          /* 当前类型所需 DMX 窗口是否合法 */
void    App_EnterSafeState(void);        /* 停止当前类型全部输出并清空 DMX 数据 */
void    App_TouchControlActivity(void); /* 网页/UDP 手动控制刷新活动时间，避免被 1s 断线保护清零 */
uint8_t App_HasControlActivity(void);   /* 1 = 上电后至少收到过一次 DMX/Art-Net/手动控制 */
uint8_t App_IsFailSafeActive(void);     /* 1 = 当前处于 DMX 超时安全停机态 */
void    App_ScheduleReboot(uint32_t delay_ms); /* 非阻塞延迟重启（让网络发完应答再复位） */
uint8_t App_IsRebootPending(void);      /* 1 = 正在等待延迟重启 */
const char *App_GetResetCause(void);    /* 最近一次复位原因字符串 */

/* 参数块：1/2 类没有运动参数，保留 Flash 里原有的那一块，避免整页擦写时被清零 */
void    App_FillParamBlock(motor_param_cfg_t *p);
void    App_ApplyParamBlock(const motor_param_cfg_t *src);
u8      App_SaveParams(void);
u8      App_SaveParamsUrgent(void);

#endif
