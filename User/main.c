#include "debug.h"
#include "DMX512.h"
#include "ART_NET.h"
#include "LED.h"
#include "udp_debug.h"
#include "app_mode.h"

extern peizhi_cfg_t *CFG;
uint8_t dmx_data[512];
u16 DMX_A = 0;
extern uint32_t volatile LocalTime;


/* IWDG：LSI≈40kHz，64 分频 = 625Hz，重装 625 → 约 1s 超时。 * 原来只调 IWDG_ReloadCounter() 却从未 IWDG_Enable()， * 看门狗实际是关闭的 —— HardFault / 死循环都不会自恢复。 */

static void IWDG_Init_1s (void) {
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_64);
    IWDG_SetReload(625);
    IWDG_ReloadCounter();
    IWDG_Enable();
}

/* ============================================================================
 * 通用固件 main —— 开关量 / 模拟量 / 数码量 / 跳泉 四合一
 *
 * 不再分四个工程烧四份固件，一律由 Flash 配置里的 shebeileixing 决定跑哪套：
 *   1 = 开关量（16 路 GPIO）      2 = 模拟量（16 路 PWM）
 *   3 = 数码量（8 路步进 / 角度）  4 = 跳泉（8 路步进 / N、V）
 * 各类型的初始化与主循环都在 app_mode.c 里分发，这里只保留公共骨架。
 * ==========================================================================*/

int main (void) {
    NVIC_PriorityGroupConfig (NVIC_PriorityGroup_2);
    SystemCoreClockUpdate();
    IWDG_Init_1s();                 /* 尽早开狗：后面 Flash 初始化再慢也只有几 ms */
    Delay_Init();
    USART_Printf_Init (115200);

    printf ("SystemCoreClock: %ld\r\n", (long)SystemCoreClock);
    printf ("ID: %08lx\r\n", (long)DBGMCU_GetCHIPID());

    /* 公共部分：配置读取、DMX512、指示灯、UDP 调试口 */
    ARTNET_Init();
    DMX_Init();
    LED_init();
    UDP_Debug_Init();

    /* 按设备类型只初始化对应的一套模块（四种类型的引脚/定时器互相冲突） */
    App_Init();

    /* 类型在这里判断一次，之后直接进各自的 while(1) 死循环，主循环里不再判断类型。
     * 已初始化过外设，所以进入死循环前先喂一次狗。 */
    IWDG_ReloadCounter();
    App_Run();

    return 0;                       /* 到不了，App_Run 不返回 */
}
