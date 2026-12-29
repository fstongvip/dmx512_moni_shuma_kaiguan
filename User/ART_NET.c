/*
 * ART_NET.c
 *
 *  Created on: 2023??11??1??
 *      Author: 75219
 */

#include "eth_driver.h"
#include "ch32v30x_eth.h"
#include <string.h>
#include "ART_NET.h"
#include <stdlib.h>
#include "udp_debug.h"
#include "app_mode.h"
#include "ch32v30x_it.h"
#include "web_server.h"
#include "DMX512.h"

#define UDP_RECE_BUF_LEN 1472
#define UDP_SOCKET_BUF_COUNT 2u  /* 配置口(Socket 0)、Art-Net(Socket 1)；调试口使用独立缓冲 */
// 全局变量
u8 SocketId_UDP = 0;
u8 SocketId_ARTNET = 0;
u8 IPAddr[4] = {192, 168, 1, 100};
u8 GWIPAddr[4] = {192, 168, 1, 1};
u8 IPMask[4] = {255, 255, 255, 0};
u8 MACAddr[6];
u8 SocketRecvBuf[UDP_SOCKET_BUF_COUNT][UDP_RECE_BUF_LEN];
u8 Configbuf[CFG_LEN];
peizhi_cfg_t *CFG = (peizhi_cfg_t *)Configbuf;
static T_ArtDmx_t s_artnet_tx;
T_ArtDmx_t *SendData = &s_artnet_tx;
u32 artnet_send_dmx_time = 0;
shumaliang_cfg_t *SM_CFG;
extern uint8_t dmx_data[512];
/*Host computer communication parameters*/
u8 brocastIp[4] = {255, 255, 255, 255};  // Broadcast IP address, cannot be changed
u16 brocastPort = 60000;                 // Host computer communication port
u16 localPort = 50000;
u32 xintiaotime = 0;                     // local communication port

extern u32 Dmx_update_time;
// u32 Dmx_update_time1;
extern uint32_t volatile LocalTime;


/* ============================================================
 * 出厂默认配置：配置页 93 字节（CFG_LEN），写入 Flash 页首
 * 字段顺序必须与 ART_NET.h 里的 peizhi_cfg_t 完全一致
 * ------------------------------------------------------------
 *  偏移 字节 字段             默认值          说明
 *    0   21  shebei_name      "DMX-ART"       设备名（不足补 0）
 *   21    4  src_ip           192.168.1.10    本机 IP
 *   25    4  mask             255.255.255.0   子网掩码
 *   29    4  gateway          192.168.1.1     网关
 *   33    4  dest_ip          192.168.1.100   Art-Net / DMX 目的 IP
 *   37    2  dmx_start_addr   1               起始 DMX 地址（低字节在前）
 *   39    1  gongzuo_moshi    DMX_OUT_NET_IN  工作模式
 *   40    1  shebeileixing    DIGITAL         设备类型
 *   41   50  peizhixinxi      ——              见下方拆解
 *   91    2  cfg_flag         0x11 / 0x22     配置页校验码
 * ------------------------------------------------------------
 *  peizhixinxi[50] 拆解（shumaliang_cfg_t 只占 41 字节，余 9 字节闲置）
 *   41    1  lingdian        0     弃用
 *   42   16  xinfen          6400  8 路 × 2 字节，低字节在前：0,25 = 25*256+0
 *   58    8  jiansubi        1     8 路减速比（代码里未参与换算）
 *   66   16  lingdianweizhi  0     8 路 × 2 字节：前 8 字节是高字节、后 8 字节是低字节
 *   82    9  闲置
 * ------------------------------------------------------------
 * 注意：这 50 字节只装得下「细分 + 零点位置」两项；
 *       其余 5 项（最大速度/加速度/归零速度/归零前偏移/自动归零）
 *       存在同页偏移 96 的 motor_param_cfg_t 参数块里，
 *       出厂默认值见紧跟其后的 Default_param_cfg。
 * ============================================================ */
__attribute__((aligned(4))) u8 Default_cfg[CFG_LEN] = {
    // Module default configuration
    'D', 'M', 'X', '-', 'A', 'R', 'T', 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,  // [0..20]   shebei_name[21]
    192, 168, 1, 10,                                                              // [21..24]  src_ip
    255, 255, 255, 0,                                                             // [25..28]  mask
    192, 168, 1, 1,                                                               // [29..32]  gateway
    192, 168, 1, 100,                                                             // [33..36]  dest_ip
    1 % 256, 1 / 256,                                                             // [37..38]  dmx_start_addr = 1
    GONGZUO_MODE_DMX_OUT_NET_IN,                                                  // [39]      gongzuo_moshi
    SHEBEI_TYPE_DIGITAL,                                                          // [40]      shebeileixing
    // ---- peizhixinxi[50]：41..90 ----
    0,                                                       // [41]      lingdian（弃用）
    0, 25, 0, 25, 0, 25, 0, 25, 0, 25, 0, 25, 0, 25, 0, 25,  // [42..57]  xinfen[16]：8 路细分 = 6400
    1, 1, 1, 1, 1, 1, 1, 1,                                  // [58..65]  jiansubi[8]：8 路减速比 = 1
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,          // [66..81]  lingdianweizhi[16]：零点位置 = 0
    0, 0, 0, 0, 0, 0, 0, 0, 0,                               // [82..90]  闲置 9 字节
    CHECKCODE1, CHECKCODE2                                   // [91..92]  cfg_flag
};

/* ============================================================
 * 8 路电机 7 项参数的出厂默认值（与旧固件 ShuMa_ApplyCfg 的硬编码完全一致）
 *   细分       6400 步/圈      （必须匹配驱动器拨码，禁止填 0）
 *   最大速度   25000 Hz        （受 50kHz 定时器上限约束）
 *   加速度     5000 Hz/s       （重载 5000，轻载跟手可到 35000）
 *   归零速度   1000 Hz
 *   零点偏移   0 步            （有符号，±3200 内）
 *   归零前偏移 500 步
 *   自动归零   1               （1 = 上电自动归零）
 * magic = 0 表示「本表只做数值默认源，不参与固化判定」；
 * 真正写进 Flash 的块由 ShuMa_SaveParams() 生成，那时才置 PARAM_MAGIC。
 * ============================================================ */
const motor_param_cfg_t Default_param_cfg = {
    0, /* magic：0 = 非固化数据 */
    {6400, 6400, 6400, 6400, 6400, 6400, 6400, 6400}, /* xifen[]           步/圈 */
    {25000, 25000, 25000, 25000, 25000, 25000, 25000, 25000}, /* max_speed[]       Hz */
    {5000, 5000, 5000, 5000, 5000, 5000, 5000, 5000}, /* accel[]           Hz/s */
    {1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000}, /* zero_speed[]      Hz */
    {0, 0, 0, 0, 0, 0, 0, 0}, /* zero_offset[]     步（有符号） */
    {500, 500, 500, 500, 500, 500, 500, 500}, /* pre_zero_offset[] 步 */
    {1, 1, 1, 1, 1, 1, 1, 1}, /* auto_zero[]       1=上电自动归零 */
    {0, 0, 0}, /* rsv */
    0  /* check：本表不参与校验 */
};

/* ============================================================
 * Art-Net ArtPollReply 报文模板（共 240 字节；sizeof 直接决定发包长度）
 * ------------------------------------------------------------
 * 字节序列与原工程完全一致（只重排行 + 补注释），勿增删任何字节，
 * 否则 sizeof 变化 → 发包长度错 → Art-Net 发现失效。
 * 偏移按 Art-Net 4 标准排布：[10..13] 本机 IP、[207..210] BindIp，
 * 这两处由 ARTNET_Init() 用实际 IPAddr 覆盖。
 * ============================================================ */
__attribute__((aligned(4))) u8 ArtPollReply[] = {
    // ArtPollReply 模板
    65, 114, 116, 45, 78, 101, 116, 0,   // [0..7] ID "Art-Net\0"（Art-Net 固定标识）
    0, 33,                               // [8..9] OpCode = 0x2100（小端 00,21）
    192, 168, 0, 10,                     // [10..13] IP[4]  ★ARTNET_Init 用 IPAddr 覆盖
    54, 25,                              // [14..15] Port = 0x1936（小端 54,25）= 6454
    0, 1,                                // [16..17] VersInfoH / VersInfoL
    0, 0, 0, 0, 0, 0, 0, 0,              // [18..25] NetSwitch/SubSwitch/OemHi/OemLo/UbeaVersion/Status1/EstaManLo/EstaManHi
    65, 114, 116, 78, 111, 100, 101, 0,  // [26..33] ShortName[18]（1/3 段）
    0, 0, 0, 0, 0, 0, 0, 0,              // [34..41] ShortName[18]（2/3 段）
    0, 0,                                // [42..43] ShortName[18]（3/3 段）
    65, 114, 116, 78, 111, 100, 101, 0,  // [44..51] LongName[64]（1/8 段）
    0, 0, 0, 0, 0, 0, 0, 0,              // [52..59] LongName[64]（2/8 段）
    0, 0, 0, 0, 0, 0, 0, 0,              // [60..67] LongName[64]（3/8 段）
    0, 0, 0, 0, 0, 0, 0, 0,              // [68..75] LongName[64]（4/8 段）
    0, 0, 0, 0, 0, 0, 0, 0,              // [76..83] LongName[64]（5/8 段）
    0, 0, 0, 0, 0, 0, 0, 0,              // [84..91] LongName[64]（6/8 段）
    0, 0, 0, 0, 0, 0, 0, 0,              // [92..99] LongName[64]（7/8 段）
    0, 0, 0, 0, 0, 0, 0, 0,              // [100..107] LongName[64]（8/8 段）
    0, 0, 0, 0, 0, 0, 0, 0,              // [108..115] NodeReport[64]（1/8 段）
    0, 0, 0, 0, 0, 0, 0, 0,              // [116..123] NodeReport[64]（2/8 段）
    0, 0, 0, 0, 0, 0, 0, 0,              // [124..131] NodeReport[64]（3/8 段）
    0, 0, 0, 0, 0, 0, 0, 0,              // [132..139] NodeReport[64]（4/8 段）
    0, 0, 0, 0, 0, 0, 0, 0,              // [140..147] NodeReport[64]（5/8 段）
    0, 0, 0, 0, 0, 0, 0, 0,              // [148..155] NodeReport[64]（6/8 段）
    0, 0, 0, 0, 0, 0, 0, 0,              // [156..163] NodeReport[64]（7/8 段）
    0, 0, 0, 0, 0, 0, 0, 0,              // [164..171] NodeReport[64]（8/8 段）
    0, 4, 128, 128, 128, 128, 8, 8,      // [172..179] NumPortsHi/Lo + PortTypes[4] + GoodInput[4] + GoodOutput[4] + SwIn[4] + SwOut[4] + AcnPriority/SwMacro/SwRemote/Spare（1/4 段）
    8, 8, 128, 128, 128, 128, 0, 0,      // [180..187] NumPortsHi/Lo + PortTypes[4] + GoodInput[4] + GoodOutput[4] + SwIn[4] + SwOut[4] + AcnPriority/SwMacro/SwRemote/Spare（2/4 段）
    0, 0, 0, 1, 2, 3, 0, 0,              // [188..195] NumPortsHi/Lo + PortTypes[4] + GoodInput[4] + GoodOutput[4] + SwIn[4] + SwOut[4] + AcnPriority/SwMacro/SwRemote/Spare（3/4 段）
    0, 0, 0, 0,                          // [196..199] NumPortsHi/Lo + PortTypes[4] + GoodInput[4] + GoodOutput[4] + SwIn[4] + SwOut[4] + AcnPriority/SwMacro/SwRemote/Spare（4/4 段）
    0,                                   // [200..200] Style
    92, 83, 16, 137, 8, 103,             // [201..206] MAC[6]（原工程 92,83,16,137,8,103）
    192, 168, 0, 10,                     // [207..210] BindIp[4]  ★ARTNET_Init 用 IPAddr 覆盖（原代码误写到 [200..203]，已纠正）
    0,                                   // [211..211] BindIndex
    8,                                   // [212..212] Status2
    0, 0, 0, 0,                          // [213..216] GoodOutputB[4]
    0,                                   // [217..217] Status3
    0, 0, 0, 0, 0, 0,                    // [218..223] DefaultRespUID[6]
    0, 0, 0, 0, 0, 0, 0, 0,              // [224..231] 尾部保留（1/2 段）
    0, 0, 0, 0, 0, 0, 0, 0               // [232..239] 尾部保留（2/2 段）
};

/*********************************************************************
 * @fn      mStopIfError
 *
 * @brief   check if error.
 *
 * @param   iError - error constants.
 *
 * @return  none
 */
void mStopIfError(u8 iError)
{
    if(iError == WCHNET_ERR_SUCCESS)
        return;
    printf("Error: %02X\r\n", (u16)iError);
}

/*********************************************************************
 * @fn      TIM2_Init
 *
 * @brief   Initializes TIM2.
 *
 * @return  none
 */
void TIM7_Init(void)
{

    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure = {0};

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE);

    /* 144MHz / (144 * 1000) = 精确 1ms 节拍；TIM7_IRQHandler 内每 10ms 调一次 WCHNET_TimeIsr */
    TIM_TimeBaseStructure.TIM_Period = (SystemCoreClock / 1000000u) - 1u;
    TIM_TimeBaseStructure.TIM_Prescaler = 1000u - 1u;
    TIM_TimeBaseStructure.TIM_ClockDivision = 0;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM7, &TIM_TimeBaseStructure);
    TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
    TIM_ITConfig(TIM7, TIM_IT_Update, ENABLE);

    /* 抢占优先级低于 TIM2(1) 与 TIM6(0)，避免 1ms 网络节拍抖动步进脉冲与 DMX 时序 */
    {
        NVIC_InitTypeDef nvic = {0};
        nvic.NVIC_IRQChannel = TIM7_IRQn;
        nvic.NVIC_IRQChannelPreemptionPriority = 2;
        nvic.NVIC_IRQChannelSubPriority = 0;
        nvic.NVIC_IRQChannelCmd = ENABLE;
        NVIC_Init(&nvic);
    }

    TIM_Cmd(TIM7, ENABLE);
}

u8 ParseConfigbuf(u8 *buf, u32 ipaddr, u32 packet_len)
{
    u32 len;
    const net_comm_t *req;
    net_comm_t *resp;
    static u8 s_cfg_tx_buf[sizeof(net_comm_t)] __attribute__((aligned(4)));
    static u8 old_cfg[CFG_LEN];
    static motor_param_cfg_t keep;

    if(buf == NULL || packet_len < 24u) return 0; /* flag/cmd/MAC/len 完整后再访问 */
    req = (const net_comm_t *)buf;
    if(memcmp(req->flag, NET_MODULE_FLAG, sizeof(NET_MODULE_FLAG) - 1) != 0) return 0;

    /* 使用独立静态发送缓冲组包，绝不向 WCHNET 接收环形缓冲回写导致越界 */
    memset(s_cfg_tx_buf, 0, sizeof(s_cfg_tx_buf));
    resp = (net_comm_t *)s_cfg_tx_buf;
    memcpy(resp->flag, req->flag, sizeof(resp->flag));
    resp->cmd = req->cmd;
    memcpy(resp->id, req->id, sizeof(resp->id));
    resp->len = req->len;

    switch(req->cmd)
    {
    case NET_MODULE_CMD_SEARCH:
        memcpy(resp->id, MACAddr, 6);
        memcpy(resp->dat, Configbuf, CFG_LEN);
        len = sizeof(net_comm_t);
        WCHNET_SocketUdpSendTo(SocketId_UDP, s_cfg_tx_buf, &len, (u8 *)&ipaddr, brocastPort);
        return 0;

    case NET_MODULE_CMD_GET:
        if(memcmp(req->id, MACAddr, 6) != 0) return 0;
        memcpy(resp->dat, Configbuf, CFG_LEN);
        len = sizeof(net_comm_t);
        WCHNET_SocketUdpSendTo(SocketId_UDP, s_cfg_tx_buf, &len, (u8 *)&ipaddr, brocastPort);
        return 0;

    case NET_MODULE_CMD_SET:
    {
        peizhi_cfg_t incoming;
        if(packet_len < sizeof(net_comm_t) || memcmp(req->id, MACAddr, 6) != 0) return 0;
        memcpy(&incoming, req->dat, CFG_LEN);
        incoming.shebei_name[sizeof(incoming.shebei_name) - 1u] = '\0';
        if(!Cfg_ValidatePage(&incoming, 1u))
        {
            printf("UDP50000 SET rejected: invalid config\r\n");
            return 0;
        }
        ARTNET_ReadParam(&keep, (u32)sizeof(keep));
        if(keep.magic != PARAM_MAGIC || keep.check != ARTNET_ParamChecksum(&keep))
        {
            keep = Default_param_cfg;
            keep.magic = PARAM_MAGIC;
            keep.check = ARTNET_ParamChecksum(&keep);
        }
        App_EnterSafeState();
        memcpy(old_cfg, Configbuf, CFG_LEN);
        resp->len = 0;
        memcpy(Configbuf, &incoming, CFG_LEN);
        if(!ARTNET_SaveConfigEx((const u8 *)&keep, (u32)sizeof(keep)))
        {
            memcpy(Configbuf, old_cfg, CFG_LEN);
            printf("UDP50000 SET failed: flash write error\r\n");
            return 0; /* 保存失败不重启，避免设备按未落盘配置失联 */
        }
        resp->cmd = NET_MODULE_CMD_SET;
        len = sizeof(net_comm_t);
        WCHNET_SocketUdpSendTo(SocketId_UDP, s_cfg_tx_buf, &len, (u8 *)&ipaddr, brocastPort);
        App_ScheduleReboot(80u);
        return 0;
    }

    case NET_MODULE_CMD_RESET:
        if(memcmp(req->id, MACAddr, 6) != 0) return 0;
        App_EnterSafeState();
        if(!ARTNET_FactoryDefaults()) return 0;
        resp->cmd = NET_MODULE_CMD_RESET;
        len = sizeof(net_comm_t);
        WCHNET_SocketUdpSendTo(SocketId_UDP, s_cfg_tx_buf, &len, (u8 *)&ipaddr, brocastPort);
        App_ScheduleReboot(80u);
        return 0;

    default:
        return 0;
    }
}

void WCHNET_UdpSRecv(struct _SOCK_INF *socinf, u32 ipaddr, u16 port, u8 *buf, u32 len)
{
    (void)socinf;
    (void)port;
    if(ParseConfigbuf(buf, ipaddr, len)) App_ScheduleReboot(80u);
}

/*********************************************************************
 * @fn      WCHNET_UdpServerRecv
 *
 * @brief   UDP Receive data function
 *
 *@param    socinf - socket information.
 *          ipaddr - The IP address from which the data was sent
 *          port - source port
 *          buf - pointer to the data buffer
 *          len - received data length
 * @return  none
 */
void WCHNET_UdpServerRecv(struct _SOCK_INF *socinf, u32 ipaddr, u16 port, u8 *buf, u32 len)
{
    if((CFG->gongzuo_moshi == GONGZUO_MODE_NET_IN) ||
       (CFG->gongzuo_moshi == GONGZUO_MODE_DMX_NET_IN) ||
       (CFG->gongzuo_moshi == GONGZUO_MODE_DMX_OUT_NET_IN))
    {
        if(buf != NULL && len >= sizeof(T_ArtHeader) && memcmp(buf, "Art-Net", 8) == 0)
        {
            u16 opcode;
            memcpy(&opcode, buf + 8, sizeof(opcode));
            switch(opcode)
            {
            case OP_POLL:
            {
                u32 reply_len = sizeof(ArtPollReply);
                WCHNET_SocketUdpSendTo(socinf->SockIndex, (u8 *)ArtPollReply, &reply_len, (u8 *)&ipaddr, port);
            }
            break;

            case OP_DMX:
            {
                u32 dmx_len;
                const u32 hdr = 18u;

                /* Length 位于偏移 16，短于 18 字节时不能读取 ArtDmx 字段；
                   全部按字节读取，避免 RISC-V 非对齐半字访问异常。 */
                if(len < hdr || buf[10] != 0u || buf[11] < 14u) break;
                dmx_len = ((u32)buf[16] << 8) | (u32)buf[17];

                if(buf[15] == 0u && buf[14] == 0u &&
                   dmx_len > 0u && dmx_len <= (u32)MaxDataLength &&
                   (hdr + dmx_len) <= len)
                {
                    memcpy(dmx_data, buf + hdr, dmx_len);
                    /* 短包尾段清零，避免未更新的通道残留上一帧陈旧值 */
                    if(dmx_len < (u32)MaxDataLength)
                    {
                        memset(dmx_data + dmx_len, 0, (u32)MaxDataLength - dmx_len);
                    }
                    Dmx_update_time = LocalTime;
                }
            }
            break;

            default:
                break;
            }
        }
    }
}

void ART_NET_SEND_DATA(void)
{
    static u8 sequence = 0;
    u32 len = sizeof(T_ArtDmx_t);

    memcpy(SendData->Data, dmx_data, MaxDataLength);
    sequence++;
    if(sequence == 0) sequence = 1; /* Art-Net 中 0 表示不启用序号 */
    SendData->Sequence = sequence;
    WCHNET_SocketUdpSendTo(SocketId_ARTNET, (u8 *)SendData, &len, CFG->dest_ip, 6454);
    artnet_send_dmx_time = g_ms_tick;
}

/*********************************************************************
 65  114  116  45  78  101  116  0  0  80  0  14  0  0  0  0  0  0  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41  41
 65  114  116  78  111  100  101  0  0  0  0  0  0  0  0  0  0  0  68  77  88  45  65  82  84  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  4  128  128  128  128  8  8  8  8  128  128  128  128  0  0  0  0  0  1  2  3  0  0  0  0  0  0  0  92  83  16  137  8  103  192  168  0  10  0  8  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0  0
 * @fn      WCHNET_CreateUdpSocket
 *
 * @brief   Create UDP Socket
 *
 * @return  none
 */
void WCHNET_CreateUdpSocket0(void)
{
    SOCK_INF inf;
    memset(&inf, 0, sizeof(inf));
    inf.SourPort = localPort;
    inf.ProtoType = PROTO_TYPE_UDP;
    inf.RecvStartPoint = (u32)SocketRecvBuf[0];
    inf.RecvBufLen = UDP_RECE_BUF_LEN;
    inf.AppCallBack = WCHNET_UdpSRecv;
    u8 i = WCHNET_SocketCreat(&SocketId_UDP, &inf);
    if(i == WCHNET_ERR_SUCCESS)
    {
        printf("UDP socket created %d\r\n", SocketId_UDP);
    }
    else
    {
        printf("UDP socket create failed!\n");
    }
}

void WCHNET_CreateUdpSocket1(void)
{
    SOCK_INF inf;
    memset((void *)&inf, 0, sizeof(inf));
    inf.SourPort = 6454;
    inf.ProtoType = PROTO_TYPE_UDP;
    inf.RecvStartPoint = (u32)SocketRecvBuf[1];
    inf.RecvBufLen = UDP_RECE_BUF_LEN;
    inf.AppCallBack = WCHNET_UdpServerRecv;
    u8 i = WCHNET_SocketCreat(&SocketId_ARTNET, &inf);
    if(i == WCHNET_ERR_SUCCESS)
    {
        printf("Art-Net socket created %d\r\n", SocketId_ARTNET);
    }
    else
    {
        printf("Art-Net socket create failed!\n");
    }
}

void WCHNET_DataLoopback(u8 id)
{
    u32 len;
    u32 endAddr = SocketInf[id].RecvStartPoint + SocketInf[id].RecvBufLen;  // Receive buffer end address
    if((SocketInf[id].RecvReadPoint + SocketInf[id].RecvRemLen) > endAddr)
    {                                                                       // Calculate the length of the received data
        len = endAddr - SocketInf[id].RecvReadPoint;
    }
    else
    {
        len = SocketInf[id].RecvRemLen;
    }
    u8 i = WCHNET_SocketSend(id, (u8 *)SocketInf[id].RecvReadPoint, &len);  // send data
    if(i == WCHNET_ERR_SUCCESS)
    {
        WCHNET_SocketRecv(id, NULL, &len);  // Clear sent data
    }
}

/*********************************************************************
 * @fn      WCHNET_HandleSockInt
 *
 * @brief   Socket Interrupt Handle
 *
 * @param   socketid - socket id.
 *          intstat - interrupt status
 *
 * @return  none
 */
void WCHNET_HandleSockInt(u8 socketid, u8 initstat)
{
    if(socketid >= WCHNET_MAX_SOCKET_NUM)
    {
        return;
    }

    // 注册了 AppCallBack 的 socket（配置口 50000 / Art-Net 6454 / 调试口 8080）
    // 由网络库直接回调处理，这里不能再去回环，否则会重复收发
    if(SocketInf[socketid].AppCallBack != NULL)
    {
        return;
    }

    // 内置 Web Server (TCP 80) 由 web_server.c 处理
    if(SocketInf[socketid].ProtoType == PROTO_TYPE_TCP)
    {
        WebServer_HandleSockInt(socketid, initstat);
        return;
    }

    // 无回调的 UDP socket -> data loopback (default behavior)
    if(initstat & SINT_STAT_RECV)       // receive data
    {
        WCHNET_DataLoopback(socketid);  // Data loopback
    }
}

/*********************************************************************
 * @fn      WCHNET_HandleGlobalInt
 *
 * @brief   Global Interrupt Handle
 *
 * @return  none
 */
void WCHNET_HandleGlobalInt(void)
{
    static uint32_t s_last_unreach_log = 0;
    static uint32_t s_last_conflict_log = 0;
    u8 intstat;
    u8 socketint;
    u16 i;

    intstat = WCHNET_GetGlobalInt();  // get global interrupt flag
    if(intstat & GINT_STAT_UNREACH)   // Unreachable interrupt（节流打印，防洪水阻塞）
    {
        if((uint32_t)(g_ms_tick - s_last_unreach_log) >= 2000u)
        {
            s_last_unreach_log = g_ms_tick;
            printf("GINT_STAT_UNREACH\r\n");
        }
    }
    if(intstat & GINT_STAT_IP_CONFLI)  // IP conflict（节流打印）
    {
        if((uint32_t)(g_ms_tick - s_last_conflict_log) >= 2000u)
        {
            s_last_conflict_log = g_ms_tick;
            printf("GINT_STAT_IP_CONFLI\r\n");
        }
    }
    if(intstat & GINT_STAT_PHY_CHANGE)  // PHY status change
    {
        i = WCHNET_GetPHYStatus();      // socket related interrupt
        if(i & PHY_Linked_Status)
            printf("Network link up\r\n");
    }
    if(intstat & GINT_STAT_SOCKET)
    {
        for(i = 0; i < WCHNET_MAX_SOCKET_NUM; i++)
        {
            socketint = WCHNET_GetSocketInt(i);
            if(socketint)
                WCHNET_HandleSockInt(i, socketint);
        }
    }
}

/* 逐字节读：Buffer 可能落在奇数地址（packed 结构里的 param 在偏移 41），
   用 *(u32*)Buffer 直接写字会触发 RISC-V「写地址未对齐」异常 -> HardFault。
   Flash 侧按字读（地址恒 4 对齐），目标侧按字节写，天然不会错位。 */
void CFG_READ(u32 StartAddr, u8 *Buffer, u32 Length)
{
    u32 address = StartAddr;
    u32 i = 0;
    u32 w;

    if(Buffer == NULL || Length == 0) return;

    while(i < Length)
    {
        w = (*(volatile u32 *)address);
        Buffer[i] = (u8)(w & 0xFF);
        if(i + 1 < Length)
            Buffer[i + 1] = (u8)((w >> 8) & 0xFF);
        if(i + 2 < Length)
            Buffer[i + 2] = (u8)((w >> 16) & 0xFF);
        if(i + 3 < Length)
            Buffer[i + 3] = (u8)((w >> 24) & 0xFF);
        address += 4;
        i += 4;
    }
}

void CFG_ERASE(uint32_t Page_Address, u32 Length)
{
    u32 NbrOfPage, EraseCounter;

    FLASH_Unlock_Fast();
    NbrOfPage = Length / FLASH_PAGE_SIZE;

    for(EraseCounter = 0; EraseCounter < NbrOfPage; EraseCounter++)
    {
        FLASH_ErasePage_Fast(Page_Address + (FLASH_PAGE_SIZE * EraseCounter));
    }
    FLASH_Lock_Fast();
}

/* 逐字节写：源指针同样可能非对齐（见 CFG_READ 注释），
   先拼到一个 4 字节对齐的临时字再 FLASH_ProgramWord，
   不足 4 字节的尾巴补 0xFF（保持擦除态）。 */
FLASH_Status CFG_WRITE(u32 StartAddr, const u8 *Buffer, u32 Length)
{
    u32 address = StartAddr;
    u32 i = 0;
    FLASH_Status FLASHStatus = FLASH_COMPLETE;

    if(Buffer == NULL || Length == 0) return FLASH_COMPLETE;

    FLASH_Unlock();
    while((i < Length) && (FLASHStatus == FLASH_COMPLETE))
    {
        u32 word_value = 0xFFFFFFFFu;
        u32 j;
        for(j = 0; j < 4 && (i + j) < Length; j++)
        {
            word_value &= ~(0xFFu << (j * 8u));
            word_value |= ((u32)Buffer[i + j]) << (j * 8u);
        }
        FLASHStatus = FLASH_ProgramWord(address, word_value);
        address += 4;
        i += 4;
    }
    FLASH_Lock();
    return FLASHStatus;
}

/*********************************************************************
 * @fn      ARTNET_SaveConfig
 *
 * @brief   把 Configbuf 里的当前参数写回 Flash（细分/减速比/零点位置等都存在这里）
 *
 * @return  none
 */
void ARTNET_ReadParam(void *buf, u32 len)
{
    CFG_READ(PAGE_WRITE_START_ADDR + PARAM_OFFSET_IN_PAGE, (u8 *)buf, len);
}

u8 ARTNET_SaveConfig(void)
{
    return ARTNET_SaveConfigEx(NULL, 0);
}

u8 ARTNET_ParamChecksum(const motor_param_cfg_t *p)
{
    const u8 *raw = (const u8 *)p;
    u8 sum = 0x5A;
    u32 i;
    for(i = 0; i < (u32)(sizeof(*p) - 1u); i++) sum ^= raw[i];
    return sum;
}

u8 Cfg_ValidateIp(const u8 ip[4], u8 allow_zero)
{
    if(ip == NULL) return 0;
    if(ip[0] == 0 && ip[1] == 0 && ip[2] == 0 && ip[3] == 0) return allow_zero ? 1u : 0u;
    if(ip[0] == 0 || ip[0] == 127 || ip[0] >= 224) return 0;
    if(ip[3] == 0 || ip[3] == 255) return 0;
    return 1u;
}

u8 Cfg_ValidateMask(const u8 mask[4])
{
    u32 m, inv;
    if(mask == NULL) return 0;
    m = ((u32)mask[0] << 24) | ((u32)mask[1] << 16) | ((u32)mask[2] << 8) | (u32)mask[3];
    if(m == 0u || m == 0xFFFFFFFFu) return 0;
    inv = ~m;
    /* 合法连续子网掩码取反后应为 2^k - 1，即 inv & (inv + 1) == 0 */
    return ((inv & (inv + 1u)) == 0u) ? 1u : 0u;
}

u8 Cfg_ValidatePage(const peizhi_cfg_t *c, u8 check_type_range)
{
    u16 start;
    if(c == NULL) return 0;
    if(!Cfg_ValidateIp(c->src_ip, 0u)) return 0;
    if(!Cfg_ValidateMask(c->mask)) return 0;
    if(!Cfg_ValidateIp(c->gateway, 1u)) return 0;
    if(c->gongzuo_moshi > GONGZUO_MODE_DMX_OUT_NET_IN) return 0;
    if(check_type_range &&
       (c->shebeileixing < SHEBEI_TYPE_SWITCH || c->shebeileixing > SHEBEI_TYPE_TIAOQUAN))
        return 0;
    start = (u16)(((u16)c->dmx_start_addr[1] << 8) | c->dmx_start_addr[0]);
    if(start < 1u || start > 512u) return 0;
    return 1u;
}

/* 配置与参数必须在同一页内完整写入、完整回读；任何一步失败都返回 0。
   增加未变更跳过与最小写间隔保护，避免异常重试耗尽片内 Flash 寿命。 */
static uint32_t s_last_flash_save_ms = 0;
static u8 s_flash_save_done_once = 0;

u32 ARTNET_SaveCooldownLeftMs(void)
{
    uint32_t elapsed;
    if(!s_flash_save_done_once) return 0u;
    elapsed = (uint32_t)(g_ms_tick - s_last_flash_save_ms);
    return (elapsed < 2000u) ? (2000u - elapsed) : 0u;
}

static u8 ARTNET_SaveConfigImpl(const u8 *param, u32 len, u32 min_gap_ms)
{
    static u8 s_chk[sizeof(motor_param_cfg_t)] __attribute__((aligned(4)));
    FLASH_Status status = FLASH_COMPLETE;
    u8 ok = 1;
    u8 same_cfg = 0;
    u8 same_param = 1;

    if((param == NULL && len != 0) || len > sizeof(motor_param_cfg_t) ||
       (PARAM_OFFSET_IN_PAGE + len) > FLASH_PAGE_SIZE) return 0;

    CFG->cfg_flag[0] = CHECKCODE1;
    CFG->cfg_flag[1] = CHECKCODE2;
    CFG->shebei_name[sizeof(CFG->shebei_name) - 1u] = '\0';

    /* 若 Flash 里内容已完全一致，直接跳过擦写 */
    CFG_READ(PAGE_WRITE_START_ADDR, s_chk, CFG_LEN);
    same_cfg = (memcmp(s_chk, Configbuf, CFG_LEN) == 0) ? 1u : 0u;
    if(param != NULL && len > 0)
    {
        CFG_READ(PAGE_WRITE_START_ADDR + PARAM_OFFSET_IN_PAGE, s_chk, len);
        same_param = (memcmp(s_chk, param, len) == 0) ? 1u : 0u;
    }
    if(same_cfg && same_param) return 1u;

    /* 写盘冷却限制：常规操作 2s（延迟保存会等待重试），关键单次操作 250ms 防洪水包 */
    if(s_flash_save_done_once && (uint32_t)(g_ms_tick - s_last_flash_save_ms) < min_gap_ms)
    {
        printf("Flash save rate-limited\r\n");
        return 0;
    }

    IWDG_ReloadCounter();
    /* 擦写期间屏蔽已开启时钟的 TIM2/TIM6/TIM7 更新中断，并屏蔽 ETH/DMX 相关 NVIC，
       防止半频时钟下发生外设中断或访问未开时钟寄存器。 */
    {
        uint32_t apb1_en = RCC->APB1PCENR;
        uint16_t tim2_ie = (apb1_en & RCC_APB1Periph_TIM2) ? (TIM2->DMAINTENR & TIM_IT_Update) : 0u;
        uint16_t tim6_ie = (apb1_en & RCC_APB1Periph_TIM6) ? (TIM6->DMAINTENR & TIM_IT_Update) : 0u;
        uint16_t tim7_ie = (apb1_en & RCC_APB1Periph_TIM7) ? (TIM7->DMAINTENR & TIM_IT_Update) : 0u;
        uint32_t eth_en  = NVIC_GetStatusIRQ(ETH_IRQn);
        uint32_t u4_en   = NVIC_GetStatusIRQ(UART4_IRQn);
        uint32_t dma_en  = NVIC_GetStatusIRQ(DMA2_Channel3_IRQn);

        if(tim2_ie) TIM2->DMAINTENR &= (uint16_t)~TIM_IT_Update;
        if(tim6_ie) TIM6->DMAINTENR &= (uint16_t)~TIM_IT_Update;
        if(tim7_ie) TIM7->DMAINTENR &= (uint16_t)~TIM_IT_Update;
        if(eth_en)  NVIC_DisableIRQ(ETH_IRQn);
        if(u4_en)   NVIC_DisableIRQ(UART4_IRQn);
        if(dma_en)  NVIC_DisableIRQ(DMA2_Channel3_IRQn);

        RCC->CFGR0 |= (uint32_t)RCC_HPRE_DIV2;

        CFG_ERASE(PAGE_WRITE_START_ADDR, FLASH_PAGE_SIZE);
        status = CFG_WRITE(PAGE_WRITE_START_ADDR, Configbuf, CFG_LEN);
        if(status == FLASH_COMPLETE && param != NULL && len > 0)
            status = CFG_WRITE(PAGE_WRITE_START_ADDR + PARAM_OFFSET_IN_PAGE, param, len);

        RCC->CFGR0 &= ~(uint32_t)RCC_HPRE_DIV2;

        if(dma_en)  NVIC_EnableIRQ(DMA2_Channel3_IRQn);
        if(u4_en)   NVIC_EnableIRQ(UART4_IRQn);
        if(eth_en)  NVIC_EnableIRQ(ETH_IRQn);
        if(tim7_ie) TIM7->DMAINTENR |= TIM_IT_Update;
        if(tim6_ie) TIM6->DMAINTENR |= TIM_IT_Update;
        if(tim2_ie) TIM2->DMAINTENR |= TIM_IT_Update;
    }
    IWDG_ReloadCounter();

    if(status != FLASH_COMPLETE) ok = 0;
    CFG_READ(PAGE_WRITE_START_ADDR, s_chk, CFG_LEN);
    if(memcmp(s_chk, Configbuf, CFG_LEN) != 0) ok = 0;

    if(param != NULL && len > 0)
    {
        CFG_READ(PAGE_WRITE_START_ADDR + PARAM_OFFSET_IN_PAGE, s_chk, len);
        if(memcmp(s_chk, param, len) != 0) ok = 0;
    }

    s_flash_save_done_once = 1u;
    s_last_flash_save_ms = g_ms_tick;

    if(!ok) printf("Flash save/verify FAILED\r\n");
    return ok;
}

u8 ARTNET_SaveConfigEx(const u8 *param, u32 len)
{
    return ARTNET_SaveConfigImpl(param, len, 2000u);
}

u8 ARTNET_SaveConfigExUrgent(const u8 *param, u32 len)
{
    return ARTNET_SaveConfigImpl(param, len, 250u);
}

u8 ARTNET_FactoryDefaults(void)
{
    u8 old_cfg[CFG_LEN];
    u8 ok;
    motor_param_cfg_t p = Default_param_cfg;

    memcpy(old_cfg, Configbuf, CFG_LEN);
    memcpy(Configbuf, Default_cfg, CFG_LEN);
    p.magic = PARAM_MAGIC;
    p.check = ARTNET_ParamChecksum(&p);
    ok = ARTNET_SaveConfigExUrgent((const u8 *)&p, (u32)sizeof(p));
    if(!ok) memcpy(Configbuf, old_cfg, CFG_LEN);
    return ok;
}

/*********************************************************************
 * @fn      main
 *
 * @brief   Main program
 *
 * @return  none
 */
void ARTNET_Init(void)
{
    // 读取配置
    CFG_READ(PAGE_WRITE_START_ADDR, Configbuf, CFG_LEN);  // Read the configuration information saved in the EEPROM
    // 校验
    if((CFG->cfg_flag[0] != CHECKCODE1) || (CFG->cfg_flag[1] != CHECKCODE2))
    {  // Check whether the information in the EEPROM is valid
        /* 配置页读不出来：先写一份出厂默认值。
           写完必须回读确认：确认成功才复位做一次干净启动；
           确认失败（页地址不对 / Flash 保护 / 写坏）就带默认配置继续跑。
           绝不能在这里盲目 NVIC_SystemReset —— 那会变成无限重启，设备彻底失联。 */
        printf("Writing default config...\r\n");
        memcpy(Configbuf, Default_cfg, CFG_LEN);
        if(ARTNET_SaveConfigEx(NULL, 0))
        {
            printf("Default config written, restart...\r\n");
            NVIC_SystemReset();
        }
        memcpy(Configbuf, Default_cfg, CFG_LEN);
        printf("Config page NOT writable, running with default config in RAM\r\n");
    }

    u8 i;
    // 网络库版本检??
    if(WCHNET_LIB_VER != WCHNET_GetVer())
    {
        printf("version error.\r\n");
    }
    WCHNET_GetMacAddr(MACAddr);  // get the chip MAC address
    printf("MAC:");
    for(i = 0; i < 6; i++)
        printf("%x ", MACAddr[i]);
    printf("\r\n");

    TIM7_Init();
    printf("Network timer init OK\r\n");
    memcpy(IPAddr, CFG->src_ip, sizeof(CFG->src_ip));
    memcpy(GWIPAddr, CFG->gateway, sizeof(CFG->gateway));
    memcpy(IPMask, CFG->mask, sizeof(CFG->mask));
    i = ETH_LibInit(IPAddr, GWIPAddr, IPMask, MACAddr);  // Ethernet library initialize
    mStopIfError(i);
    if(i == WCHNET_ERR_SUCCESS)
    {
        printf("Network init OK!\r\n");
        printf("IP:");
        for(i = 0; i < 4; i++)
            printf("%d ", IPAddr[i]);
        printf("\r\n");
        printf("Mask:");
        for(i = 0; i < 4; i++)
            printf("%d ", IPMask[i]);
        printf("\r\n");
        printf("Gateway:");
        for(i = 0; i < 4; i++)
            printf("%d ", GWIPAddr[i]);
        printf("\r\n");
    }

    WCHNET_CreateUdpSocket0();  // Create  UDP Socket
    printf("Config UDP socket OK\r\n");
    // ARTNET_DMA_Init();
    if(CFG->gongzuo_moshi > 1)
    {
        WCHNET_CreateUdpSocket1();
        printf("Art-Net UDP socket OK\r\n");
    }
    WebServer_Init();
    if(CFG->shebeileixing == SHEBEI_TYPE_DIGITAL || CFG->shebeileixing == SHEBEI_TYPE_TIAOQUAN)
    {
        SM_CFG = (shumaliang_cfg_t *)CFG->peizhixinxi;
        // memcpy(SM_CFG,CFG->peizhixinxi,41);
    }
    memcpy(&ArtPollReply[10], IPAddr, 4);
    memcpy(&ArtPollReply[201], MACAddr, 6);
    /* 原代码把 IP 写到 [200..203]（那是 Style + MAC 前 3 字节，属笔误），改写到标准 BindIp 位置 [207..210] */
    memcpy(&ArtPollReply[207], IPAddr, 4);
    memset(&s_artnet_tx, 0, sizeof(s_artnet_tx));
    memcpy(SendData->ID, "Art-Net", 8);
    SendData->OpCode = OP_DMX;
    SendData->ProtVerHi = 0;
    SendData->ProtVerLo = 14;
    SendData->Sequence = 0;
    SendData->Physical = 0;
    SendData->SubUni = 0;
    SendData->Net = 0;
    SendData->Length = ((512 & 0xFF) << 8) | (512 >> 8);
}

void ARTNET_LOOP(void)
{
    DMX_Poll();
    WCHNET_MainTask();
    if(WCHNET_QueryGlobalInt())
    {
        WCHNET_HandleGlobalInt();
    }
    WebServer_Poll();
    if(CFG->gongzuo_moshi == GONGZUO_MODE_DMX_IN_NET_OUT)
    {
        if((uint32_t)(g_ms_tick - artnet_send_dmx_time) > 30u)
        {
            ART_NET_SEND_DATA();
        }
    }
    if((uint32_t)(g_ms_tick - xintiaotime) > 2000u)
    {
        xintiaotime = g_ms_tick;
        u8 buf[] = "T";
        u32 len = sizeof(buf);
        WCHNET_SocketUdpSendTo(SocketId_UDP, buf, &len, brocastIp, brocastPort);
    }
}
