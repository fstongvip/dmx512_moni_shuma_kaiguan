/*
 * udp_debug.c —— 通用固件调试口（UDP 8080）
 *
 * 同一个 bin 支持四种板子，命令语义按当前设备类型（CFG->shebeileixing）分派：
 *
 *   's'                        读实时状态          -> 'S' + 8x28B（字段按类型重解释）
 *   'g'                        读 8 路参数         -> 'G' + 8x28B（字段按类型重解释）
 *   'm' <id> <val>             控制：数码量 = 模式 / 跳泉 = 方向（0=停 1=顺 2=逆）
 *   'z' <id>                   数码量 = 回零 / 跳泉 = 停止；id 255 = 全部
 *   'd' <ch_hi> <ch_lo> <val>  写 DMX 通道（四种类型通用）
 *   'p' <id> <idx> <val_i32>   单参数：数码量 7 项 / 跳泉 idx0=N idx1=V
 *   'w' <id> + 28B             整路参数（数码量 7 项 / 跳泉只用 N、V 两列）
 *   'i' <id>                   重新载入该路参数（id 255 = 全部）
 *   'P'                        参数延迟落盘
 *   'c'                        读设备配置          -> 'C' + device_cfg_t(153)
 *   'C' + device_cfg_t(153)    写设备配置          -> 'K' + status
 *   'T' <type(1..4)>           只改设备类型（1 开关量 2 模拟量 3 数码量 4 跳泉）
 *                              自动保存并重启 -> 'K' + DEV_ST_NEED_REBOOT
 *   'R'                        恢复出厂            -> 'K' + status
 *   'b'                        重启                -> 'K' + status
 *
 * 报文线序在四种类型下完全一致（28 字节一组），上位机按设备类型解释即可。
 */

#include "udp_debug.h"
#include "wchnet.h"
#include "ART_NET.h"
#include "shumaliang.h"
#include "tiaoquan.h"
#include "app_mode.h"
#include "stepper.h"
#include <string.h>
#include "debug.h"

extern peizhi_cfg_t      *CFG;
extern shumaliang_cfg_t  *SM_CFG;
extern uint8_t            dmx_data[512];
extern u16                DMX_A;
extern uint32_t volatile  LocalTime;
extern DMX_Motor_Control_t dmx_motors[MOTOR_NUM];
extern Stepper_t          motors[MOTOR_NUM];

#define UDP_DEBUG_RXBUF_LEN     512

static u8 s_udp_sockid = 0xFF;
__attribute__((aligned(4))) static u8 s_recv_buf[UDP_DEBUG_RXBUF_LEN];
__attribute__((aligned(4))) static u8 s_send_buf[UDP_DEBUG_RXBUF_LEN];

/* ---------------- 二进制协议结构（小端字节序，Flutter packed 对齐） --------------- */

/* 单路状态 28 字节。字段名沿用数码量的命名，但线序四种类型共用：
 *   数码量：zero_ok = 归零状态, mode = 运动模式, max_pos = 细分(步/圈)
 *   跳泉  ：zero_ok = 零位针电平, mode = DMX 方向,  max_pos = 该路 N 脉冲数
 *   开关量/模拟量：全部填 0（这两类没有电机）
 */
typedef struct __attribute__((packed)) {
    int32_t  pos;         /* 当前绝对步数 / 跳泉=累计脉冲 */
    int32_t  target;      /* 目标步数 */
    int32_t  speed;       /* 当前速度 (Hz) */
    uint8_t  zero_ok;     /* 数码量=回零状态(1=OK) / 跳泉=零位针电平 */
    uint8_t  is_running;  /* 运行状态 (1=RUN, 0=IDLE) */
    uint8_t  mode;        /* 数码量=模式(0/1/2) / 跳泉=DMX 方向(1=顺 2=逆) */
    uint8_t  reserved;
    uint32_t max_pos;     /* 数码量=细分(步/圈) / 跳泉=N 脉冲数 */
} Motor_Status_Bin_t;

typedef struct __attribute__((packed)) {
    uint8_t  cmd;         /* 'S' (0x53) */
    uint8_t  motor_num;   /* 8 */
    uint16_t reserved;
    uint32_t uptime_ms;   /* LocalTime */
    Motor_Status_Bin_t motors[MOTOR_NUM];
    uint8_t  dmx[24];     /* 前 24 个 DMX 通道 */
} Packet_Status_t;

/* 单路参数 28 字节：
 *   数码量：7 项（细分/最大速度/加速/归零速度/零点偏移/归零前偏移/自归零）
 *   跳泉  ：第 0 列 N 脉冲数、第 1 列 V 速度，其余 5 列填 0
 *   开关量/模拟量：全部填 0
 */
typedef struct __attribute__((packed)) {
    uint32_t xifen;           /* 0: 细分 (步/圈) —— 跳泉：N 脉冲数 */
    uint32_t max_speed;       /* 1: 最大速度 (Hz) —— 跳泉：V 速度 */
    uint32_t accel;           /* 2: 加速度 (Hz/s) */
    uint32_t zero_speed;      /* 3: 归零速度 (Hz) */
    int32_t  zero_offset;      /* 4: 零点偏移 (步) */
    int32_t  pre_zero_offset;  /* 5: 归零前偏移 (步) */
    uint8_t  auto_zero;        /* 6: 上电自动归零 (1=是, 0=否) */
    uint8_t  reserved[3];      /* 4 字节对齐填充 */
} Motor_Params_Bin_t;

typedef struct __attribute__((packed)) {
    uint8_t  cmd;         /* 'G' (0x47) */
    uint8_t  motor_num;   /* 8 */
    uint16_t reserved;
    Motor_Params_Bin_t params[MOTOR_NUM];
} Packet_Params_t;

/* ---------------- 内部工具 ---------------- */

static void UDP_Debug_Reply(u8 sockid, u32 ipaddr, u16 port, u32 len)
{
    u8 err = WCHNET_SocketUdpSendTo(sockid, s_send_buf, &len, (u8 *)&ipaddr, port);
    if (err != WCHNET_ERR_SUCCESS) {
        printf("UDP debug reply error: %02X\r\n", (u16)err);
    }
}

/* ---------------- 整机配置工具：网络 + 设备信息 + 8 路参数 ---------------- */

__attribute__((aligned(4))) static device_cfg_t s_dev_cfg;   /* 放静态区：UDP 回调栈只有 2K */

/* 按当前设备类型校验 8 路参数：
 *   1/2  没有运动参数，直接放过（配置报文里那一块是原样带回的）
 *   3    7 项全查（范围与上位机数码量面板一致）
 *   4    只查 N / V 两列
 */
static u8 DevCfg_CheckParams (const motor_param_cfg_t *p)
{
    u8 t = App_GetType();

    if (t == SHEBEI_TYPE_SWITCH || t == SHEBEI_TYPE_ANALOG) return DEV_ST_OK;

    if (t == SHEBEI_TYPE_TIAOQUAN) {
        for (u8 i = 0; i < MOTOR_NUM; i++) {
            if (p->xifen[i]     < TQ_N_MIN) return DEV_ST_BAD_RANGE; /* uint16_t 已天然不大于 65535 */
            if (p->max_speed[i] < TQ_V_MIN || p->max_speed[i] > TQ_V_MAX) return DEV_ST_BAD_RANGE;
        }
        return DEV_ST_OK;
    }

    for (u8 i = 0; i < MOTOR_NUM; i++) {
        if (p->xifen[i]           < 800   || p->xifen[i]           > 25600) return DEV_ST_BAD_RANGE;
        if (p->max_speed[i]       < 500   || p->max_speed[i]       > 25000) return DEV_ST_BAD_RANGE;
        if (p->accel[i]           < 1000  || p->accel[i]           > 50000) return DEV_ST_BAD_RANGE;
        if (p->zero_speed[i]      < 300   || p->zero_speed[i]      > 2500)  return DEV_ST_BAD_RANGE;
        if (p->zero_offset[i]     < -3200 || p->zero_offset[i]     > 3200)  return DEV_ST_BAD_RANGE;
        if (p->pre_zero_offset[i] > 2000)                                   return DEV_ST_BAD_RANGE;
        if (p->auto_zero[i]       > 1)                                      return DEV_ST_BAD_RANGE;
    }
    return DEV_ST_OK;
}

/* 读：把当前配置组装成一条 153 字节报文（参数块由 app_mode 按类型填） */
void DevCfg_Fill(device_cfg_t *p)
{
    memcpy(p->shebei_name, CFG->shebei_name, sizeof(p->shebei_name));
    p->shebei_name[sizeof(p->shebei_name) - 1u] = '\0';
    memcpy(p->src_ip,      CFG->src_ip,      sizeof(p->src_ip));
    memcpy(p->mask,        CFG->mask,        sizeof(p->mask));
    memcpy(p->gateway,     CFG->gateway,     sizeof(p->gateway));
    memcpy(p->dest_ip,     CFG->dest_ip,     sizeof(p->dest_ip));
    p->dmx_start_addr = (u16)(((u16)CFG->dmx_start_addr[1] << 8) | CFG->dmx_start_addr[0]);
    p->gongzuo_moshi  = CFG->gongzuo_moshi;
    p->shebeileixing  = CFG->shebeileixing;
    {
        motor_param_cfg_t t;
        App_FillParamBlock(&t);
        memcpy(&p->param, &t, sizeof(t));
    }
}

/* 仅比较各板型实际使用的参数字段（忽略 magic / rsv[3] / check），防止保留字节非 0 误触发重装 */
static u8 param_has_diff(u8 type, const motor_param_cfg_t *a, const motor_param_cfg_t *b)
{
    if (type == SHEBEI_TYPE_SWITCH || type == SHEBEI_TYPE_ANALOG) return 0u;
    if (type == SHEBEI_TYPE_TIAOQUAN) {
        for (u8 i = 0; i < MOTOR_NUM; i++) {
            if (a->xifen[i] != b->xifen[i] || a->max_speed[i] != b->max_speed[i]) return 1u;
        }
        return 0u;
    }
    for (u8 i = 0; i < MOTOR_NUM; i++) {
        if (a->xifen[i]           != b->xifen[i]           ||
            a->max_speed[i]       != b->max_speed[i]       ||
            a->accel[i]           != b->accel[i]           ||
            a->zero_speed[i]      != b->zero_speed[i]      ||
            a->zero_offset[i]     != b->zero_offset[i]     ||
            a->pre_zero_offset[i] != b->pre_zero_offset[i] ||
            a->auto_zero[i]       != b->auto_zero[i]) {
            return 1u;
        }
    }
    return 0u;
}

/* 写：校验 -> 立即生效 -> 整页落盘；返回 status */
u8 DevCfg_Apply(const device_cfg_t *p)
{
    u8 st;
    u8 need_reboot = 0;
    static u8 old_cfg[CFG_LEN];
    u16 need = 16u;
    static motor_param_cfg_t old_param;
    static motor_param_cfg_t new_param;

    if (!Cfg_ValidateIp(p->src_ip, 0u) ||
        !Cfg_ValidateMask(p->mask) ||
        !Cfg_ValidateIp(p->gateway, 1u)) {
        return DEV_ST_BAD_IP;
    }
    if (p->gongzuo_moshi > GONGZUO_MODE_DMX_OUT_NET_IN)              return DEV_ST_BAD_RANGE;
    if (p->shebeileixing != App_GetType())                           return DEV_ST_BAD_RANGE; /* 类型切换用 'T' */
    if (App_GetType() == SHEBEI_TYPE_DIGITAL) need = MOTOR_NUM * 6u;
    if (App_GetType() == SHEBEI_TYPE_TIAOQUAN) need = MOTOR_NUM;
    if (p->dmx_start_addr < 1 || p->dmx_start_addr > (512u - need + 1u)) return DEV_ST_BAD_RANGE;

    memcpy(&new_param, &p->param, sizeof(new_param));
    st = DevCfg_CheckParams(&new_param);
    if (st != DEV_ST_OK) return st;

    memcpy(old_cfg, CFG, CFG_LEN);
    App_FillParamBlock(&old_param);

    if ((memcmp(p->src_ip, CFG->src_ip, 4) != 0) ||
        (memcmp(p->mask, CFG->mask, 4) != 0) ||
        (memcmp(p->gateway, CFG->gateway, 4) != 0) ||
        (p->gongzuo_moshi != CFG->gongzuo_moshi)) {
        need_reboot = 1;
    }

    memcpy(CFG->shebei_name, p->shebei_name, sizeof(p->shebei_name));
    CFG->shebei_name[sizeof(CFG->shebei_name) - 1u] = '\0';
    memcpy(CFG->src_ip,      p->src_ip,      sizeof(p->src_ip));
    memcpy(CFG->mask,        p->mask,        sizeof(p->mask));
    memcpy(CFG->gateway,     p->gateway,     sizeof(p->gateway));
    memcpy(CFG->dest_ip,     p->dest_ip,     sizeof(p->dest_ip));
    CFG->dmx_start_addr[0] = (u8)(p->dmx_start_addr & 0xFF);
    CFG->dmx_start_addr[1] = (u8)((p->dmx_start_addr >> 8) & 0xFF);
    CFG->gongzuo_moshi     = p->gongzuo_moshi;

    App_UpdateDmxBase();
    {
        /* 仅当运动参数本身有变化时才重装参数，避免改设备名/IP/DMX地址或保留字时误停并重回零 8 路电机 */
        u8 param_changed = param_has_diff(App_GetType(), &new_param, &old_param);
        u8 save_ok;
        if (param_changed) {
            App_ApplyParamBlock(&new_param);
        }

        if (need_reboot) {
            App_EnterSafeState();
            save_ok = App_SaveParamsUrgent();
        } else {
            save_ok = App_SaveParams();
        }

        if(!save_ok)
        {
            /* Flash 失败时恢复 RAM，避免界面显示新配置、实际却仍使用旧网络参数。 */
            memcpy(CFG, old_cfg, CFG_LEN);
            App_UpdateDmxBase();
            if (param_changed) {
                App_ApplyParamBlock(&old_param);
            }
            return DEV_ST_FLASH_ERR;
        }
    }

    printf("DevCfg: %d.%d.%d.%d dmx=%d mode=%d type=%d\r\n",
           p->src_ip[0], p->src_ip[1], p->src_ip[2], p->src_ip[3],
           p->dmx_start_addr, p->gongzuo_moshi, p->shebeileixing);

    return need_reboot ? DEV_ST_NEED_REBOOT : DEV_ST_OK;
}

/* 切换设备类型（1 开关量 2 模拟量 3 数码量 4 跳泉），写入成功后需重启 */
u8 DevCfg_SwitchType(u8 new_type)
{
    u8 old_type;
    if (new_type < SHEBEI_TYPE_SWITCH || new_type > SHEBEI_TYPE_TIAOQUAN) {
        return DEV_ST_BAD_RANGE;
    }
    if (new_type == CFG->shebeileixing) {
        return DEV_ST_OK;
    }
    old_type = CFG->shebeileixing;
    App_EnterSafeState();
    CFG->shebeileixing = new_type;
    if (!App_SaveParamsUrgent()) {
        CFG->shebeileixing = old_type;
        return DEV_ST_FLASH_ERR;
    }
    return DEV_ST_NEED_REBOOT;
}

/* 恢复出厂：网络配置 + 参数块都回默认（默认类型 = 数码量），需重启生效 */
u8 DevCfg_Factory(void)
{
    App_EnterSafeState();
    if(!ARTNET_FactoryDefaults()) return DEV_ST_FLASH_ERR;
    App_UpdateDmxBase();
    printf("Factory config restored\r\n");
    return DEV_ST_NEED_REBOOT;
}

/* ---------------- 对外接口 ---------------- */

u8 UDP_Debug_Init(void)
{
    SOCK_INF sockinf;
    memset(&sockinf, 0, sizeof(sockinf));

    sockinf.SourPort       = UDP_DEBUG_PORT;
    sockinf.ProtoType      = PROTO_TYPE_UDP;
    sockinf.RecvStartPoint = (u32)s_recv_buf;
    sockinf.RecvBufLen     = sizeof(s_recv_buf);
    sockinf.AppCallBack    = UDP_Debug_Recv;

    u8 err = WCHNET_SocketCreat(&s_udp_sockid, &sockinf);
    if (err == WCHNET_ERR_SUCCESS) {
        printf("UDP Debug Ready on port %d! SockID=%d\r\n", UDP_DEBUG_PORT, s_udp_sockid);
    } else {
        printf("UDP Debug socket create failed: %02X\r\n", (u16)err);
    }
    return err;
}

/* ---------------- 接收回调：解析 Flutter 命令并应答 ---------------- */
void UDP_Debug_Recv(struct _SOCK_INF *socinf, u32 ipaddr, u16 port, u8 *buf, u32 len)
{
    u8 sockid;

    if (buf == NULL || len == 0) return;
    if (len > UDP_DEBUG_RXBUF_LEN) len = UDP_DEBUG_RXBUF_LEN;

    sockid = (u8)socinf->SockIndex;
    u8 cmd = buf[0];
    u8 t   = App_GetType();

    /* 1. 's' : 读取实时状态（字段按设备类型重解释） */
    if (cmd == 's') {
        u32 send_len;
        u32 dmx_count = (t == SHEBEI_TYPE_DIGITAL) ? (MOTOR_NUM * 6u) :
                        (t == SHEBEI_TYPE_TIAOQUAN) ? MOTOR_NUM : 16u;
        u32 dmx_avail = (DMX_A < 512u) ? (512u - (u32)DMX_A) : 0u;
        Packet_Status_t *pkg = (Packet_Status_t *)s_send_buf;
        if (dmx_count > dmx_avail) dmx_count = dmx_avail;
        if (dmx_count > sizeof(pkg->dmx)) dmx_count = sizeof(pkg->dmx);
        memset(pkg, 0, sizeof(*pkg));
        pkg->cmd       = 'S';
        pkg->motor_num = MOTOR_NUM;
        pkg->uptime_ms = LocalTime;

        for (int i = 0; i < MOTOR_NUM; i++) {
            if (t == SHEBEI_TYPE_TIAOQUAN) {
                /* 跳泉：零位针电平 / DMX 方向 / 该路 N */
                pkg->motors[i].pos        = motors[i].current_pos;
                pkg->motors[i].target     = motors[i].target_pos;
                pkg->motors[i].speed      = motors[i].is_running ? (int32_t)motors[i].cur_speed : 0;
                pkg->motors[i].zero_ok    = TqGpioLevel((uint8_t)i);
                pkg->motors[i].is_running = motors[i].is_running ? 1 : 0;
                pkg->motors[i].mode       = TqDmxDir((uint8_t)i);
                pkg->motors[i].max_pos    = tq_axes[i].pulses;
            } else if (t == SHEBEI_TYPE_DIGITAL) {
                /* 数码量：保留原来的全套字段 */
                pkg->motors[i].pos        = motors[i].current_pos;
                pkg->motors[i].target     = motors[i].target_pos;
                pkg->motors[i].speed      = motors[i].is_running ? (int32_t)motors[i].cur_speed : 0;
                pkg->motors[i].zero_ok    = (dmx_motors[i]._ZeroState == GUILING_CHENGGONG && !dmx_motors[i].zero_timed_out && !dmx_motors[i].zero_invalid) ? 1 : 0;
                pkg->motors[i].is_running = motors[i].is_running ? 1 : 0;
                pkg->motors[i].mode       = motors[i].mode;
                pkg->motors[i].max_pos    = dmx_motors[i]._maxPos;
            } else {
                /* 开关量 / 模拟量：没有电机，全 0（上位机按类型不看这些字段） */
                pkg->motors[i].pos        = 0;
                pkg->motors[i].target     = 0;
                pkg->motors[i].speed      = 0;
                pkg->motors[i].zero_ok    = 0;
                pkg->motors[i].is_running = 0;
                pkg->motors[i].mode       = 0;
                pkg->motors[i].max_pos    = 0;
            }
            pkg->motors[i].reserved = 0;
        }
        if(dmx_count > 0) memcpy(pkg->dmx, &dmx_data[DMX_A], dmx_count);

        send_len = sizeof(Packet_Status_t);
        UDP_Debug_Reply(sockid, ipaddr, port, send_len);
    }
    /* 2. 'g' : 读取 8 路参数（字段按设备类型重解释） */
    else if (cmd == 'g') {
        u32 send_len;
        Packet_Params_t *pkg = (Packet_Params_t *)s_send_buf;
        memset(pkg, 0, sizeof(*pkg));
        pkg->cmd       = 'G';
        pkg->motor_num = MOTOR_NUM;

        for (int i = 0; i < MOTOR_NUM; i++) {
            if (t == SHEBEI_TYPE_TIAOQUAN) {
                pkg->params[i].xifen           = tq_axes[i].pulses;   /* 第 0 列 = N */
                pkg->params[i].max_speed       = tq_axes[i].speed;    /* 第 1 列 = V */
                pkg->params[i].accel           = 0;
                pkg->params[i].zero_speed      = 0;
                pkg->params[i].zero_offset     = 0;
                pkg->params[i].pre_zero_offset = 0;
                pkg->params[i].auto_zero       = 0;
            } else if (t == SHEBEI_TYPE_DIGITAL) {
                pkg->params[i].xifen           = dmx_motors[i]._maxPos;
                pkg->params[i].max_speed       = (uint32_t)dmx_motors[i]._maxSpeed;
                pkg->params[i].accel           = (uint32_t)dmx_motors[i]._accel;
                pkg->params[i].zero_speed      = (uint32_t)dmx_motors[i]._ZeroSpeed;
                pkg->params[i].zero_offset     = dmx_motors[i].zero_offset;
                pkg->params[i].pre_zero_offset = dmx_motors[i].pre_zero_offset;
                pkg->params[i].auto_zero       = dmx_motors[i].auto_zero;
            } else {
                pkg->params[i].xifen           = 0;
                pkg->params[i].max_speed       = 0;
                pkg->params[i].accel           = 0;
                pkg->params[i].zero_speed      = 0;
                pkg->params[i].zero_offset     = 0;
                pkg->params[i].pre_zero_offset = 0;
                pkg->params[i].auto_zero       = 0;
            }
            pkg->params[i].reserved[0] = 0;
            pkg->params[i].reserved[1] = 0;
            pkg->params[i].reserved[2] = 0;
        }

        send_len = sizeof(Packet_Params_t);
        UDP_Debug_Reply(sockid, ipaddr, port, send_len);
    }
    /* 3. 'm' : 控制 m:<id>,<val>   数码量=模式(0/1/2) 跳泉=方向(0=停 1=顺 2=逆) */
    else if (cmd == 'm' && len >= 3) {
        u8 id  = buf[1];
        u8 val = buf[2];
        App_TouchControlActivity();

        if (t == SHEBEI_TYPE_TIAOQUAN) {
            TqJump(id, val);                       /* 跳泉：直接按方向跳 / 停 */
        } else if (t == SHEBEI_TYPE_SWITCH || t == SHEBEI_TYPE_ANALOG) {
            /* 这两类没有电机，'m' 无意义，忽略 */
        } else if (id < MOTOR_NUM) {
            if (App_DmxWindowOk()) {
                dmx_data[DMX_A + id * 6 + 1] = val;
            }
            if (val == 0) {
                Stepper_Stop(id);
                dmx_motors[id]._ZeroState = GUILING_CHENGGONG;
                /* 置停止锁：不然主循环下一拍又会照 DMX 通道把它重启 */
                dmx_motors[id].stop_hold = 1;
                if (App_DmxWindowOk()) {
                    for (int k = 0; k < 5; k++) {
                        dmx_motors[id].hold_snap[k] = dmx_data[DMX_A + id * 6 + k];
                    }
                }
            } else {
                dmx_motors[id].stop_hold = 0;   /* 顺/逆时针指令 -> 解锁 */
            }
        } else if (id == 255) {
            /* 全部停止：停车 / 上锁与 DMX 窗口无关，必须先做；               hold_snap 要读通道值，窗口不合法时跳过（保持上一次快照） */
            for (int i = 0; i < MOTOR_NUM; i++) {
                Stepper_Stop(i);
                dmx_motors[i]._ZeroState = GUILING_CHENGGONG;
                dmx_motors[i].stop_hold  = 1;
                if (App_DmxWindowOk()) {
                    dmx_data[DMX_A + i * 6 + 1] = 0;
                    for (int k = 0; k < 5; k++) {
                        dmx_motors[i].hold_snap[k] = dmx_data[DMX_A + i * 6 + k];
                    }
                }
            }
        }
    }
    /* 4. 'z' : 数码量=回零 / 跳泉=停止    z:<id>（id 255 = 全部） */
    else if (cmd == 'z' && len >= 2) {
        u8 id = buf[1];
        App_TouchControlActivity();

        if (t == SHEBEI_TYPE_TIAOQUAN) {
            TqJump(id, TQ_DIR_STOP);
        } else if (t == SHEBEI_TYPE_SWITCH || t == SHEBEI_TYPE_ANALOG) {
            /* 忽略 */
        } else if (id < MOTOR_NUM) {
            ShuMa_StartZero(id);
        } else if (id == 255) {
            for (int i = 0; i < MOTOR_NUM; i++) ShuMa_StartZero((uint8_t)i);
        }
    }
    /* 5. 'd' : 修改 DMX 通道值 d:<ch_u16>,<val_u8> —— 四种类型通用 */
    else if (cmd == 'd' && len >= 4) {
        u16 ch = ((u16)buf[1] << 8) | buf[2];
        u8  val = buf[3];
        /* DMX_A + ch - 1 必须落在 dmx_data[0..511] 内：
           起始地址靠后（如 500）+ 16 路会越界写坏后面的全局变量 */
        if (ch >= 1 && ch <= 512 && ((u32)DMX_A + ch - 1u) < 512u) {
            dmx_data[(u32)DMX_A + ch - 1u] = val;
            App_TouchControlActivity();
        }
    }
    /* 6. 'p' : 修改单个参数 p:<id>,<param_idx>,<val_i32> */
    else if (cmd == 'p' && len >= 7) {
        u8      id    = buf[1];
        u8      param = buf[2];
        int32_t val   = (int32_t)((u32)buf[3] | ((u32)buf[4] << 8) |
                                  ((u32)buf[5] << 16) | ((u32)buf[6] << 24));

        if (t == SHEBEI_TYPE_TIAOQUAN) {
            /* 跳泉：idx 0 = N，idx 1 = V */
            if (id < MOTOR_NUM) {
                if (param == 0 && val >= TQ_N_MIN && val <= TQ_N_MAX) {
                    TqSetAxis(id, (uint16_t)val, tq_axes[id].speed);
                    TqMarkParamChanged(id);
                } else if (param == 1 && val >= TQ_V_MIN && val <= TQ_V_MAX) {
                    TqSetAxis(id, tq_axes[id].pulses, (uint16_t)val);
                }
            }
        } else if (t == SHEBEI_TYPE_SWITCH || t == SHEBEI_TYPE_ANALOG) {
            /* 忽略 */
        } else if (id < MOTOR_NUM) {
            switch (param) {
            /* 0：细分 (步/圈) —— 改坐标系，需要重新标定 */
            case 0:
                if (val >= 800 && val <= 25600) {
                    dmx_motors[id]._maxPos = (uint32_t)val;
                    dmx_motors[id]._xishu  = (float)val / 65535.0f;
                    if (SM_CFG != NULL) {
                        SM_CFG->xinfen[id * 2]     = (u8)(val & 0xFF);
                        SM_CFG->xinfen[id * 2 + 1] = (u8)((val >> 8) & 0xFF);
                    }
                    ShuMa_MarkParamChanged(id);
                }
                break;

            /* 1：最大速度 (Hz) —— 立即生效，不卡顿 */
            case 1:
                if (val >= 500 && val <= 25000) {
                    dmx_motors[id]._maxSpeed = (float)val;
                    Stepper_SetParam(id, (float)val, dmx_motors[id]._accel, dmx_motors[id]._accel * 1.25f);
                    ShuMa_SyncParamCache();
                }
                break;

            /* 2：加速度 (Hz/s) —— 立即生效 */
            case 2:
                if (val >= 1000 && val <= 50000) {
                    dmx_motors[id]._accel = (float)val;
                    Stepper_SetParam(id, dmx_motors[id]._maxSpeed, (float)val, (float)val * 1.25f);
                    ShuMa_SyncParamCache();
                }
                break;

            /* 3：归零速度 (Hz) */
            case 3:
                if (val >= 300 && val <= 2500) {
                    dmx_motors[id]._ZeroSpeed = (float)val;
                    ShuMa_SyncParamCache();
                }
                break;

            /* 4：零点偏移 (步) */
            case 4:
                if(val >= -3200 && val <= 3200)
                {
                    dmx_motors[id].zero_offset = val;
                    if (SM_CFG != NULL) {
                        SM_CFG->lingdianweizhi[id]     = (u8)(((uint16_t)val >> 8) & 0xFF);
                        SM_CFG->lingdianweizhi[id + 8] = (u8)((uint16_t)val & 0xFF);
                    }
                    ShuMa_MarkParamChanged(id);
                }
                break;

            /* 5：归零前偏移 (步) */
            case 5:
                if (val >= 0 && val <= 2000) {
                    dmx_motors[id].pre_zero_offset = val;
                    ShuMa_SyncParamCache();
                }
                break;

            /* 6：上电自动归零 (1=是, 0=否) */
            case 6:
                dmx_motors[id].auto_zero = (val != 0) ? 1 : 0;
                ShuMa_SyncParamCache();
                break;

            default:
                break;
            }
        }
    }
    /* 7. 'w' : 一键写入单路参数 w:<id(1B)><Motor_Params_Bin_t(28B)> */
    else if (cmd == 'w' && len >= (2 + sizeof(Motor_Params_Bin_t))) {
        u8 id = buf[1];

        if (t == SHEBEI_TYPE_TIAOQUAN) {
            /* 跳泉：只用 N、V 两列；先拷进对齐局部变量，避免 RISC-V 非对齐访问。 */
            if (id < MOTOR_NUM) {
                Motor_Params_Bin_t param;
                memcpy(&param, &buf[2], sizeof(param));
                if(TqSetAxis(id, param.xifen, param.max_speed)) TqMarkParamChanged(id);
            }
        } else if (t == SHEBEI_TYPE_SWITCH || t == SHEBEI_TYPE_ANALOG) {
            /* 忽略 */
        } else if (id < MOTOR_NUM) {
            Motor_Params_Bin_t param;
            memcpy(&param, &buf[2], sizeof(param));
            if(param.xifen >= 800u && param.xifen <= 25600u &&
               param.max_speed >= 500u && param.max_speed <= 25000u &&
               param.accel >= 1000u && param.accel <= 50000u &&
               param.zero_speed >= 300u && param.zero_speed <= 2500u &&
               param.zero_offset >= -3200 && param.zero_offset <= 3200 &&
               param.pre_zero_offset >= 0 && param.pre_zero_offset <= 2000 &&
               param.auto_zero <= 1u)
            {
                ShuMa_SetMotorParams(id,
                                     (uint16_t)param.xifen,
                                     (float)param.max_speed,
                                     (float)param.accel,
                                     (float)param.zero_speed,
                                     param.zero_offset,
                                     param.pre_zero_offset,
                                     param.auto_zero);
                ShuMa_SyncParamCache();
            }
        }
    }
    /* 8. 'i' : 立即重新载入该路参数 i:<id>（id 255 = 全部） */
    else if (cmd == 'i' && len >= 2) {
        if (t == SHEBEI_TYPE_TIAOQUAN) {
            TqRequestReinit(buf[1]);
        } else if (t == SHEBEI_TYPE_SWITCH || t == SHEBEI_TYPE_ANALOG) {
            /* 忽略 */
        } else {
            ShuMa_RequestReinit(buf[1]);
        }
    }
    /* 9. 'P' : 参数落盘 */
    else if (cmd == 'P') {
        if (t == SHEBEI_TYPE_TIAOQUAN) {
            TqRequestSave();
        } else if (t == SHEBEI_TYPE_SWITCH || t == SHEBEI_TYPE_ANALOG) {
            /* 忽略：这两类没有参数 */
        } else {
            ShuMa_RequestSave();
        }
    }
    /* 10. 'c' : 读整机配置 -> 回 'C' + 153 字节 */
    else if (cmd == 'c') {
        u32 send_len;
        DevCfg_Fill(&s_dev_cfg);
        s_send_buf[0] = DEV_CMD_DATA;
        memcpy(&s_send_buf[1], &s_dev_cfg, sizeof(device_cfg_t));
        send_len = 1 + DEV_CFG_LEN;
        UDP_Debug_Reply(sockid, ipaddr, port, send_len);
    }
    /* 11. 'C' : 写整机配置（网络 + 设备信息 + 8 路参数）-> 回 'K' + status */
    else if (cmd == 'C' && len >= (1 + DEV_CFG_LEN)) {
        u8 st;
        memcpy(&s_dev_cfg, &buf[1], DEV_CFG_LEN);
        st = DevCfg_Apply(&s_dev_cfg);
        s_send_buf[0] = DEV_CMD_ACK;
        s_send_buf[1] = st;
        UDP_Debug_Reply(sockid, ipaddr, port, 2);
    }
    /* 12. 'T' : 只改设备类型（1 开关量 2 模拟量 3 数码量 4 跳泉），保存后非阻塞重启 */
    else if (cmd == 'T' && len >= 2) {
        u8 new_type = buf[1];
        u8 st = DevCfg_SwitchType(new_type);

        s_send_buf[0] = DEV_CMD_ACK;
        s_send_buf[1] = st;
        UDP_Debug_Reply(sockid, ipaddr, port, 2);

        if (st == DEV_ST_NEED_REBOOT) {
            printf("Device type -> %d, schedule restart\r\n", new_type);
            App_ScheduleReboot(80u);
        }
    }
    /* 13. 'R' : 恢复出厂配置 */
    else if (cmd == 'R') {
        u8 st = DevCfg_Factory();
        s_send_buf[0] = DEV_CMD_ACK;
        s_send_buf[1] = st;
        UDP_Debug_Reply(sockid, ipaddr, port, 2);
        if (st == DEV_ST_NEED_REBOOT) {
            printf("Factory restored, schedule restart\r\n");
            App_ScheduleReboot(80u);
        }
    }
    /* 14. 'b' : 重启设备（改 IP / 类型后生效） */
    else if (cmd == 'b') {
        s_send_buf[0] = DEV_CMD_ACK;
        s_send_buf[1] = DEV_ST_OK;
        UDP_Debug_Reply(sockid, ipaddr, port, 2);
        App_ScheduleReboot(80u);
    }
}
