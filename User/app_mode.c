#include "app_mode.h"
#include "stepper.h"
#include "shumaliang.h"      /* 数码量：ShuMaInit / ShuMaLoop / 7 项参数 */
#include "tiaoquan.h"        /* 跳泉：  TqInit   / TqLoop   / N、V 参数 */
#include "kaiguanliang.h"    /* 开关量：KaiGuanInit / KaiGuanLoop */
#include "moniliang.h"       /* 模拟量：MoNiInit   / MoNiLoop   */
#include "ART_NET.h"
#include "LED.h"
#include "motor_led.h"
#include "ch32v30x_it.h"
#include "debug.h"
#include <string.h>

extern peizhi_cfg_t *CFG;
extern u8   Default_cfg[CFG_LEN];
extern u16  DMX_A;                          /* DMX 起始地址（0 基下标），定义在 main.c */
extern uint8_t dmx_data[512];
extern u32 Dmx_update_time;
extern uint32_t volatile LocalTime;

/* 各类型的节拍（沿用四份老固件里原来用的值，别改） */
#define APP_PLAN_MS   5u                    /* 步进速度规划 */
#define APP_FAST_MS   10u                   /* 跳泉：零位针 / DMX 响应 + 指示灯 */
#define APP_MLED_MS   20u                   /* 8 路步进双灯状态刷新 */
#define APP_SLOW_MS   30u                   /* 开关量 / 模拟量 / 数码量 */

static uint8_t s_type = SHEBEI_TYPE_DIGITAL;
static uint8_t s_dmx_fail_active = 0;
static uint8_t s_dmx_ever_seen = 0;
static uint8_t s_reboot_pending = 0;
static uint32_t s_reboot_start_ms = 0;
static uint32_t s_reboot_delay_ms = 0;
static const char *s_reset_cause = "POR";
#define APP_DMX_TIMEOUT_MS 1000u

static void App_CaptureResetCause(void)
{
    if (RCC_GetFlagStatus(RCC_FLAG_IWDGRST) != RESET)      s_reset_cause = "IWDG";
    else if (RCC_GetFlagStatus(RCC_FLAG_WWDGRST) != RESET) s_reset_cause = "WWDG";
    else if (RCC_GetFlagStatus(RCC_FLAG_SFTRST) != RESET)  s_reset_cause = "SFT";
    else if (RCC_GetFlagStatus(RCC_FLAG_LPWRRST) != RESET) s_reset_cause = "LPWR";
    else if (RCC_GetFlagStatus(RCC_FLAG_PORRST) != RESET)  s_reset_cause = "POR";
    else if (RCC_GetFlagStatus(RCC_FLAG_PINRST) != RESET)  s_reset_cause = "PIN";
    else                                                   s_reset_cause = "UNK";
    RCC_ClearFlag();
}

const char *App_GetResetCause(void)
{
    return s_reset_cause;
}

void App_TouchControlActivity(void)
{
    Dmx_update_time = LocalTime;
    s_dmx_ever_seen = 1u;
    s_dmx_fail_active = 0;
}

uint8_t App_HasControlActivity(void)
{
    return s_dmx_ever_seen;
}

uint8_t App_IsFailSafeActive(void)
{
    return s_dmx_fail_active;
}

void App_ScheduleReboot(uint32_t delay_ms)
{
    s_reboot_start_ms = g_ms_tick;
    s_reboot_delay_ms = delay_ms;
    s_reboot_pending = 1;
}

uint8_t App_IsRebootPending(void)
{
    return s_reboot_pending;
}

static void App_ServicePendingReboot(void)
{
    if (!s_reboot_pending) return;
    if ((uint32_t)(g_ms_tick - s_reboot_start_ms) >= s_reboot_delay_ms) {
        s_reboot_pending = 0;
        App_EnterSafeState();
        NVIC_SystemReset();
    }
}

void App_EnterSafeState(void)
{
    switch(s_type)
    {
    case SHEBEI_TYPE_SWITCH:   KaiGuanSafeOff(); break;
    case SHEBEI_TYPE_ANALOG:   MoNiSafeOff();    break;
    case SHEBEI_TYPE_DIGITAL:  ShuMa_FailSafeStop(); break;
    case SHEBEI_TYPE_TIAOQUAN: TqStopAll();      break;
    default: break;
    }
    memset(dmx_data, 0, sizeof(dmx_data));
    s_dmx_fail_active = 1;
}

static uint8_t App_ServiceFailSafe(void)
{
    if (Dmx_update_time != 0u) s_dmx_ever_seen = 1u;

    /* 数码量板刚上电尚未收到任何 DMX/Art-Net/手动指令前，允许开机自动归零完整走完，
       避免 t=1s 误触发安全停机并把 8 路误报为归零超时。 */
    if (s_type == SHEBEI_TYPE_DIGITAL && !s_dmx_ever_seen)
    {
        s_dmx_fail_active = 0;
        return 0;
    }

    if((uint32_t)(LocalTime - Dmx_update_time) > APP_DMX_TIMEOUT_MS)
    {
        if(!s_dmx_fail_active) App_EnterSafeState();
        return 1;
    }
    s_dmx_fail_active = 0;
    return 0;
}

/* 类型归一：0/越界都当作"未定义"，不驱动任何输出 */
static uint8_t App_NormalizeType (uint8_t t) {
    if (t >= SHEBEI_TYPE_SWITCH && t <= SHEBEI_TYPE_TIAOQUAN) return t;
    return SHEBEI_TYPE_NONE;
}

uint8_t App_GetType (void) {
    return s_type;
}

/* 每种类型实际消耗的 DMX 通道数，决定起始地址的上限： *   开关量 16 路 / 模拟量 16 路 / 数码量 8×6=48 / 跳泉 8 路 */

static u16 App_DmxNeedChannels (void) {
    switch (s_type) {
    case SHEBEI_TYPE_SWITCH:   return 16;
    case SHEBEI_TYPE_ANALOG:   return 16;
    case SHEBEI_TYPE_DIGITAL:  return (u16)(MOTOR_NUM * 6);
    case SHEBEI_TYPE_TIAOQUAN: return (u16)MOTOR_NUM;
    default:                   return 1;
    }
}
 
/* DMX 起始地址：合法范围 1..512，且必须给本类型留足窗口， 
* 否则 dmx_data[DMX_A + 47] 会写到数组外面去（旧固件的 HardFault 根因之一）。 
* 越界的起始地址统一回落为"最后一个合法值"，不报错、不断网。 */

void App_UpdateDmxBase (void) {
    u16 start = (u16)(((u16)CFG->dmx_start_addr[1] << 8) | CFG->dmx_start_addr[0]);
    u16 need  = App_DmxNeedChannels();
    u16 max_start;
 
    if (start < 1u || start > 512u) start = 1u;
    max_start = (512u >= need) ? (u16)(512u - need + 1u) : 1u;
    if (start > max_start) start = max_start;
 
    DMX_A = (u16)(start - 1u);
}
 
/* 供外部模块做防御性自检：本类型所需通道是否完整落在 dmx_data[0..511] 内 */
u8 App_DmxWindowOk (void) {
    return ((u32)DMX_A + (u32)App_DmxNeedChannels() <= 512u) ? 1u : 0u;
}

/* ARTNET_Init() 已经把 Flash 里的配置读进 CFG，这里按类型只初始化一套模块：
 * 四种类型的引脚 / 定时器互相冲突，绝对不能在同一个板子上全初始化。 */
void App_Init (void) {
    App_CaptureResetCause();
    s_type = App_NormalizeType(CFG->shebeileixing);
    App_UpdateDmxBase();

    printf("App: device type = %d, reset = %s\r\n", s_type, s_reset_cause);

    switch (s_type) {
    case SHEBEI_TYPE_SWITCH:   KaiGuanInit(); break;
    case SHEBEI_TYPE_ANALOG:   MoNiInit();    break;
    case SHEBEI_TYPE_TIAOQUAN: TqInit();    MotorLed_Init(); break;
    case SHEBEI_TYPE_DIGITAL:  ShuMaInit(); MotorLed_Init(); break;
    default:                                  break;   /* 未定义：只跑网络 */
    }
}

/* ==================== 定时小工具（循环里用，不带类型判断） ==================== */

/* 5ms 到点：使用 1ms 精确时基 g_ms_tick 跑 8 路步进速度规划 */
static void App_PlanTick (uint32_t *t) {
    uint32_t now = g_ms_tick;
    uint32_t span = (uint32_t)(now - *t);
    if (span < APP_PLAN_MS) return;
    *t += span;                                  /* 累加而不是赋值，避免长期漂移 */
    if (span > 50u) span = 50u;
    for (uint8_t i = 0; i < MOTOR_NUM; i++) {
        Stepper_Plan_Update(i, (float)span / 1000.0f);
    }
}

/* 10ms 到点：DMX 活动指示灯（LED2 = PE3） */
static void App_LedTick (uint32_t *t) {
    if ((uint32_t)(g_ms_tick - *t) < APP_FAST_MS) return;
    *t = g_ms_tick;
    LED_loop();
}

/* 20ms 到点：8 路步进双状态灯（S_LED_1_1..S_LED_2_8，仅数码量 / 跳泉板） */
static void App_MotorLedTick (uint32_t *t, uint8_t is_digital, uint8_t fail_safe) {
    if ((uint32_t)(g_ms_tick - *t) < APP_MLED_MS) return;
    *t = g_ms_tick;
    MotorLed_Update(is_digital, fail_safe);
}

/* ==================== 每个类型一条独立的死循环 ====================
 * 类型在 App_Run() 里只判断一次，进到各自的 while(1) 之后主循环里
 * 没有任何 switch / 类型分支，也不会每拍空转别的模块。
 * ================================================================= */

/* 1 = 开关量：16 路 GPIO，DMX 通道 >127 输出高 */
static void App_RunSwitch (void) {
    uint32_t t_io = g_ms_tick;
    while (1) {
        uint8_t fail;
        IWDG_ReloadCounter();
        ARTNET_LOOP();
        App_ServicePendingReboot();
        fail = App_ServiceFailSafe();
        if (!fail && (uint32_t)(g_ms_tick - t_io) >= APP_SLOW_MS) {
            t_io = g_ms_tick;
            KaiGuanLoop();
        }
        /* 开关量板上 PA1 / PA2 是输出，不运行会改写灯脚的 LED_loop。 */
    }
}

/* 2 = 模拟量：16 路 PWM，DMX 通道值直接当占空比 */
static void App_RunAnalog (void) {
    uint32_t t_io = g_ms_tick, t_led = g_ms_tick;
    while (1) {
        uint8_t fail;
        IWDG_ReloadCounter();
        ARTNET_LOOP();
        App_ServicePendingReboot();
        fail = App_ServiceFailSafe();
        if (!fail && (uint32_t)(g_ms_tick - t_io) >= APP_SLOW_MS) {
            t_io = g_ms_tick;
            MoNiLoop();
        }
        App_LedTick(&t_led);
    }
}

/* 3 = 数码量：8 路步进，7 项参数 + 归零 + 角度 */
static void App_RunDigital (void) {
    uint32_t t_plan = g_ms_tick, t_io = g_ms_tick, t_led = g_ms_tick, t_mled = g_ms_tick;
    while (1) {
        uint8_t fail;
        IWDG_ReloadCounter();
        ARTNET_LOOP();
        App_ServicePendingReboot();
        fail = App_ServiceFailSafe();
        /* 速度规划与归零状态机始终推进，不因 DMX 断线阻塞归零；DMX 控制在 ShuMaLoop 内部按 !fail 门控 */
        App_PlanTick(&t_plan);
        if ((uint32_t)(g_ms_tick - t_io) >= APP_SLOW_MS) {
            t_io = g_ms_tick;
            ShuMaLoop();
        }
        App_MotorLedTick(&t_mled, 1u, fail);
        App_LedTick(&t_led);
    }
}

/* 4 = 跳泉：8 路步进，只要 N 脉冲数 / V 速度；零位针当开关 */
static void App_RunJump (void) {
    uint32_t t_plan = g_ms_tick, t_io = g_ms_tick, t_led = g_ms_tick, t_mled = g_ms_tick;
    while (1) {
        uint8_t fail;
        IWDG_ReloadCounter();
        ARTNET_LOOP();
        App_ServicePendingReboot();
        fail = App_ServiceFailSafe();
        if(!fail) {
            App_PlanTick(&t_plan);
            if ((uint32_t)(g_ms_tick - t_io) >= APP_FAST_MS) {
                t_io = g_ms_tick;
                TqLoop();
            }
        }
        App_MotorLedTick(&t_mled, 0u, fail);
        App_LedTick(&t_led);
    }
}

/* 0 = 未定义：什么输出都不驱动，只保网络 / 配置，方便先配好类型再重启 */
static void App_RunNetworkOnly (void) {
    uint32_t t_led = g_ms_tick;
    while (1) {
        IWDG_ReloadCounter();
        ARTNET_LOOP();
        App_ServicePendingReboot();
        App_ServiceFailSafe();
        App_LedTick(&t_led);
    }
}

/* main.c 只调这一个：按类型选一条死循环，之后再也不判断类型 */
void App_Run (void) {
    switch (s_type) {
    case SHEBEI_TYPE_SWITCH:   App_RunSwitch();      return;
    case SHEBEI_TYPE_ANALOG:   App_RunAnalog();      return;
    case SHEBEI_TYPE_DIGITAL:  App_RunDigital();     return;
    case SHEBEI_TYPE_TIAOQUAN: App_RunJump();        return;
    default:                   App_RunNetworkOnly(); return;
    }
}

/* ---------------- 参数块（153 字节配置报文里的 motor_param_cfg_t） ---------------- */

void App_FillParamBlock (motor_param_cfg_t *p) {
    if (p == NULL) return;

    if (s_type == SHEBEI_TYPE_TIAOQUAN) { TqFillParamBlock(p);    return; }
    if (s_type == SHEBEI_TYPE_DIGITAL)  { ShuMa_FillParamBlock(p); return; }

    /* 开关量 / 模拟量不消费运动参数：把 Flash 里原有的那一块原样带回。
       注意：调用方可能传的是 packed 结构里偏移 41 的 &cfg->param（奇数地址），
       所以先读进局部对齐变量，再整体赋回去，绝不能让 CFG_READ 直接写这个指针。 */
    motor_param_cfg_t t;
    ARTNET_ReadParam(&t, (u32)sizeof(t));
    if (t.magic != PARAM_MAGIC) t = Default_param_cfg;
    {
        /* 逐字节搬回去：p 可能仍是奇数地址，绝不能让编译器生成 sw/sh */
        u8 *d = (u8 *)p;
        const u8 *s = (const u8 *)&t;
        u32 i;
        for (i = 0; i < sizeof(t); i++) d[i] = s[i];
    }
}

void App_ApplyParamBlock (const motor_param_cfg_t *src) {
    if (src == NULL) return;

    if (s_type == SHEBEI_TYPE_TIAOQUAN) { TqApplyParamBlock(src);    return; }
    if (s_type == SHEBEI_TYPE_DIGITAL)  { ShuMa_ApplyParamBlock(src); return; }
    /* 1/2 类型没有运动参数，收到什么都不生效 */
}

static u8 App_SaveParamsImpl(u8 urgent) {
    if (s_type == SHEBEI_TYPE_TIAOQUAN) {
        motor_param_cfg_t p;
        TqFillParamBlock(&p);
        return urgent ? ARTNET_SaveConfigExUrgent((const u8 *)&p, (u32)sizeof(p))
                      : TqSaveParams();
    }
    if (s_type == SHEBEI_TYPE_DIGITAL) {
        motor_param_cfg_t p;
        ShuMa_FillParamBlock(&p);
        return urgent ? ARTNET_SaveConfigExUrgent((const u8 *)&p, (u32)sizeof(p))
                      : ShuMa_SaveParams();
    }

    /* 1/2 类型：整页擦写时把原来的参数块写回去，别让 ShuMa 的参数被清掉 */
    motor_param_cfg_t keep;
    ARTNET_ReadParam(&keep, (u32)sizeof(keep));
    if (keep.magic != PARAM_MAGIC) keep = Default_param_cfg;
    return urgent ? ARTNET_SaveConfigExUrgent((const u8 *)&keep, (u32)sizeof(keep))
                  : ARTNET_SaveConfigEx((const u8 *)&keep, (u32)sizeof(keep));
}

u8 App_SaveParams (void) {
    return App_SaveParamsImpl(0u);
}

u8 App_SaveParamsUrgent (void) {
    return App_SaveParamsImpl(1u);
}
