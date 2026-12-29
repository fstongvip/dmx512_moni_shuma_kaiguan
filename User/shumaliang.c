#include "shumaliang.h"
#include "app_mode.h"
#include "ART_NET.h"
#include <stdio.h>
#include <string.h>

extern peizhi_cfg_t *CFG;
extern uint8_t dmx_data[512];
extern u16 DMX_A;
extern shumaliang_cfg_t *SM_CFG;
extern uint32_t volatile LocalTime;

DMX_Motor_Control_t dmx_motors[MOTOR_NUM];

// 软件消抖计数器数组
static uint8_t sensor_filter_cnt[MOTOR_NUM] = {0};

/* 延迟处理参数 */
#define PARAM_SETTLE_MS 300
#define PARAM_SETTLE_MAX 15
#define SAVE_DELAY_MS 500
#define SAVE_DELAY_MAX 20
#define SHUMA_ZERO_TIMEOUT_MS 30000u

static uint8_t s_dirty_mask = 0;
static uint32_t s_dirty_tick = 0;
static uint16_t s_dirty_frames = 0;
static uint8_t s_reinit_mask = 0;
static uint8_t s_save_req = 0;
static uint32_t s_save_tick = 0;
static uint16_t s_save_frames = 0;

static const uint16_t s_zero_pin[MOTOR_NUM] = {
    GPIO_Pin_15, GPIO_Pin_14, GPIO_Pin_13, GPIO_Pin_12,
    GPIO_Pin_11, GPIO_Pin_10, GPIO_Pin_9,  GPIO_Pin_8
};

// 读取原始引脚电平
static u8 lingdian_raw (u8 biaohao) {
    if (biaohao >= MOTOR_NUM) return 0;
    return GPIO_ReadInputDataBit (GPIOE, s_zero_pin[biaohao]) ? 0u : 1u;  // 遮挡接地返回 1
}

// 稳定滤波输入
static u8 lingdian_filtered (u8 biaohao) {
    if (biaohao >= MOTOR_NUM) return 0;
    if (lingdian_raw (biaohao)) {
        if (sensor_filter_cnt[biaohao] < 3) sensor_filter_cnt[biaohao]++;
    } else {
        if (sensor_filter_cnt[biaohao] > 0) sensor_filter_cnt[biaohao]--;
    }
    return (sensor_filter_cnt[biaohao] >= 3) ? 1u : 0u;
}

/* 位置边界函数 */
int32_t ShuMa_PosMax (uint8_t id) {
    if (id >= MOTOR_NUM) return 0;
    return (int32_t)(dmx_motors[id]._maxPos / 2);
}

int32_t ShuMa_PosMin (uint8_t id) {
    return -ShuMa_PosMax(id);
}

int32_t ShuMa_ClampPos (uint8_t id, int32_t pos) {
    int32_t hi = ShuMa_PosMax(id);
    if (pos > hi)  pos = hi;
    if (pos < -hi) pos = -hi;
    return pos;
}

void ShuMa_StartZero(uint8_t id)
{
    DMX_Motor_Control_t *dm;
    if(id >= MOTOR_NUM) return;
    dm = &dmx_motors[id];

    Stepper_Stop(id);
    dm->stop_hold = 0;
    dm->zero_start_ms = LocalTime;
    dm->zero_timed_out = 0;
    dm->zero_invalid = 0;
    if(dm->pre_zero_offset > 0)
    {
        dm->_ZeroState = GUILING_PRE_OFFSET;
        dm->pre_offset_target = motors[id].current_pos + dm->pre_zero_offset;
        Stepper_SetMode(id, MODE_3_POS, dm->pre_offset_target, dm->_ZeroSpeed);
    }
    else
    {
        dm->_ZeroState = SHUNSHIZHEN_ZHUNBEI;
    }
}

void ShuMa_FailSafeStop(void)
{
    for(uint8_t i = 0; i < MOTOR_NUM; i++)
    {
        /* 正在执行归零的轴允许继续归零完成（未找零前 DMX 值本身无意义），其余轴立即安全停车 */
        if (dmx_motors[i]._ZeroState != GUILING_CHENGGONG &&
            dmx_motors[i]._ZeroState != GUILING_STOPPED &&
            !dmx_motors[i].stop_hold &&
            !dmx_motors[i].zero_timed_out)
        {
            continue;
        }
        Stepper_Stop(i);
        dmx_motors[i].stop_hold = 0;
        dmx_motors[i]._ZeroState = GUILING_CHENGGONG;
        dmx_motors[i].zero_timed_out = 0; /* 断线停机不是归零动作超时，避免双灯误报 5Hz 故障 */
        dmx_motors[i].zero_invalid = 1;   /* 原点状态仍标为无效，提示重连后按需重新归零 */
    }
}

/* 【核心参数应用函数】：上位机下发或开机时调用，一次性装配 7 大参数 */
void ShuMa_SetMotorParams(uint8_t id, 
                          uint16_t xifen, 
                          float max_spd, 
                          float accel, 
                          float zero_spd, 
                          int32_t zero_off, 
                          int32_t pre_zero_off, 
                          uint8_t auto_zero) 
{
    if (id >= MOTOR_NUM) return;
    DMX_Motor_Control_t *dm = &dmx_motors[id];

    // 1. 关停并同步底层 Stepper 的最大速度和加速度（刹车 decel 自动配置为 1.25 倍加速）
    Stepper_Stop(id);
    if (max_spd < 500.0f)    max_spd = 25000.0f;
    if (max_spd > 25000.0f)  max_spd = 25000.0f;
    if (accel < 500.0f)      accel = 5000.0f;
    if (accel > 50000.0f)    accel = 50000.0f;
    dm->_maxSpeed = max_spd;
    dm->_accel    = accel;
    Stepper_SetParam(id, dm->_maxSpeed, dm->_accel, dm->_accel * 1.25f);

    // 2. 细分与换算比例配置
    if (xifen == 0) xifen = 1600; // 防除零
    dm->_maxPos = (uint32_t)xifen;
    dm->_xishu  = (float)dm->_maxPos / 65535.0f;

    // 3. 归零相关参数装载
    if (zero_spd <= 100.0f)  zero_spd = 1000.0f;
    if (zero_spd > 2500.0f)  zero_spd = 2500.0f;
    dm->_ZeroSpeed       = zero_spd;
    dm->zero_offset      = zero_off;
    dm->pre_zero_offset  = pre_zero_off;
    dm->auto_zero        = auto_zero;

    // 4. 先建立坐标基准，再决定是否启动归零运动。
    // 旧流程先启动预偏移、随后覆盖位置和 mode，会导致运动距离及状态机异常。
    int32_t home = ShuMa_ClampPos(id, dm->zero_offset - ShuMa_PosMax(id));
    motors[id].current_pos = home;
    motors[id].target_pos  = home;
    motors[id].mode        = MODE_IDLE;

    if (dm->auto_zero) {
        ShuMa_StartZero(id);
    } else {
        dm->_ZeroState = GUILING_CHENGGONG;
        dm->zero_start_ms = LocalTime;
        dm->zero_timed_out = 0;
        dm->zero_invalid = 0;
    }
}

/* ---------------- Flash 固化的 8 路参数 ---------------- */
static __attribute__((aligned(4))) motor_param_cfg_t s_param_cfg;
static u8 s_param_valid = 0;

/* 开机从 Flash 读参数块：magic 或校验不对，就退回老配置页 + 默认值 */
static void ShuMa_LoadParamCfg (void) {
    ARTNET_ReadParam(&s_param_cfg, (u32)sizeof(s_param_cfg));
    if ((s_param_cfg.magic == PARAM_MAGIC) &&
        (s_param_cfg.check == ARTNET_ParamChecksum(&s_param_cfg))) {
        s_param_valid = 1;
        printf("Motor params loaded from flash\r\n");
    } else {
        s_param_valid = 0;
        memset(&s_param_cfg, 0, sizeof(s_param_cfg));
        printf("No valid motor param block, use legacy cfg / default\r\n");
    }
}

static void ShuMa_ApplyCfg (uint8_t id);   /* 前向声明：ApplyParamBlock 会用到 */

/* 把 8 路当前 7 项参数填进参数块（含 magic / 校验，并同步老配置页兼容字段） */
void ShuMa_FillParamBlock (motor_param_cfg_t *p) {
    u8 i;
    memset(p, 0, sizeof(*p));
    for (i = 0; i < MOTOR_NUM; i++) {
        p->xifen[i]           = (u16)dmx_motors[i]._maxPos;
        p->max_speed[i]       = (u16)dmx_motors[i]._maxSpeed;
        p->accel[i]           = (u16)dmx_motors[i]._accel;
        p->zero_speed[i]      = (u16)dmx_motors[i]._ZeroSpeed;
        p->zero_offset[i]     = (int16_t)dmx_motors[i].zero_offset;
        p->pre_zero_offset[i] = (u16)dmx_motors[i].pre_zero_offset;
        p->auto_zero[i]       = dmx_motors[i].auto_zero;

        /* 老配置页的 xinfen / lingdianweizhi 同步一份，兼容原配置工具 */
        if (SM_CFG != NULL) {
            u16 xf = (u16)dmx_motors[i]._maxPos;
            u16 zo = (u16)(int16_t)dmx_motors[i].zero_offset;
            SM_CFG->xinfen[i * 2]         = (u8)(xf & 0xFF);
            SM_CFG->xinfen[i * 2 + 1]     = (u8)((xf >> 8) & 0xFF);
            SM_CFG->lingdianweizhi[i]     = (u8)((zo >> 8) & 0xFF);
            SM_CFG->lingdianweizhi[i + 8] = (u8)(zo & 0xFF);
        }
    }
    p->magic = PARAM_MAGIC;
    p->check = ARTNET_ParamChecksum(p);
}

/* 整块覆盖：逐路比对，仅重装参数真正变化的那一路，避免改单路波及全部 8 路停机归零 */
void ShuMa_ApplyParamBlock (const motor_param_cfg_t *src) {
    u8 i;
    s_param_cfg = *src;
    s_param_cfg.magic = PARAM_MAGIC;
    s_param_cfg.check = ARTNET_ParamChecksum(&s_param_cfg);
    s_param_valid = 1;
    for (i = 0; i < MOTOR_NUM; i++) {
        DMX_Motor_Control_t *dm = &dmx_motors[i];
        u8 changed = (dm->_maxPos != (uint32_t)src->xifen[i] ||
                      (u16)dm->_maxSpeed != src->max_speed[i] ||
                      (u16)dm->_accel != src->accel[i] ||
                      (u16)dm->_ZeroSpeed != src->zero_speed[i] ||
                      dm->zero_offset != (int32_t)src->zero_offset[i] ||
                      dm->pre_zero_offset != (int32_t)src->pre_zero_offset[i] ||
                      dm->auto_zero != src->auto_zero[i]) ? 1u : 0u;
        if (changed) {
            ShuMa_ApplyCfg(i);
        }
    }
    s_dirty_mask = 0;   /* 已直接生效，别再让延迟重初始化覆盖一次 */
}

/* 把 8 路当前 7 项参数抓进参数块并写 Flash（'P' / 配置工具最终走到这里） */
u8 ShuMa_SaveParams (void) {
    ShuMa_FillParamBlock(&s_param_cfg);
    s_param_valid = 1;
    return ARTNET_SaveConfigEx((const u8 *)&s_param_cfg, (u32)sizeof(s_param_cfg));
}

/* 兼容原有 SM_CFG 结构读取 */
static void ShuMa_ApplyCfg (uint8_t id) {
    if (id >= MOTOR_NUM) return;

    /* 优先使用 Flash 里固化的 7 项参数 */
    if (s_param_valid) {
        ShuMa_SetMotorParams(id,
                             s_param_cfg.xifen[id],
                             (float)s_param_cfg.max_speed[id],
                             (float)s_param_cfg.accel[id],
                             (float)s_param_cfg.zero_speed[id],
                             (int32_t)s_param_cfg.zero_offset[id],
                             (int32_t)s_param_cfg.pre_zero_offset[id],
                             s_param_cfg.auto_zero[id]);
        return;
    }

    if (SM_CFG == NULL) return;

    uint16_t xifen = (uint16_t)(SM_CFG->xinfen[id * 2 + 1] * 256 + SM_CFG->xinfen[id * 2]);
    uint16_t raw   = (uint16_t)(SM_CFG->lingdianweizhi[id] * 256 + SM_CFG->lingdianweizhi[id + 8]);

    /* 细分 / 零点偏移仍以老配置页里的用户设置为准，其余 5 项取 Default_param_cfg */
    ShuMa_SetMotorParams(id,
                         (xifen == 0) ? Default_param_cfg.xifen[id] : xifen,
                         (float)Default_param_cfg.max_speed[id],
                         (float)Default_param_cfg.accel[id],
                         (float)Default_param_cfg.zero_speed[id],
                         (int32_t)(int16_t)raw,   /* 老 CFG 存的是 u16，按 int16 解释才能拿回负偏移 */
                         (int32_t)Default_param_cfg.pre_zero_offset[id],
                         Default_param_cfg.auto_zero[id]);
}

void ShuMaInit (void) {
    Stepper_Init_All();

    RCC_APB2PeriphClockCmd (RCC_APB2Periph_GPIOE, ENABLE);
    GPIO_InitTypeDef gpio = {0};
    gpio.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10 | GPIO_Pin_11 |
                    GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init (GPIOE, &gpio);

    ShuMa_LoadParamCfg();

    for (uint8_t i = 0; i < MOTOR_NUM; i++) {
        sensor_filter_cnt[i] = 0;
        ShuMa_ApplyCfg(i);
        if ((u32)DMX_A + (u32)(i * 6u + 4u) < 512u) {
            dmx_data[DMX_A + i * 6 + 4] = 128;
        }
    }
}

/* 手动停止锁
 * 返回 1 = 仍锁住（电机保持停止，归零 / DMX 控制都不推进）
 * 返回 0 = 未锁；若此前锁着但控制通道已变（上位机滑杆 / 控台 / 新指令），
 *          这里顺手解锁并放弃原归零流程，交回 DMX 控制
 */
static uint8_t ShuMa_StopHold (uint8_t id) {
    DMX_Motor_Control_t *dm = &dmx_motors[id];
    const uint8_t *ch = &dmx_data[DMX_A + id * 6];

    if (!dm->stop_hold) return 0;
    if (ch[0] == dm->hold_snap[0] && ch[1] == dm->hold_snap[1] &&
        ch[2] == dm->hold_snap[2] && ch[3] == dm->hold_snap[3] &&
        ch[4] == dm->hold_snap[4]) {
        return 1;
    }

    dm->stop_hold = 0;
    dm->_ZeroState = GUILING_CHENGGONG;
    return 0;
}

/* 完美执行 7 大参数的连续平滑归零状态机 */
static uint8_t Process_Zeroing (uint8_t id, uint8_t sensor_input) {
    DMX_Motor_Control_t *dm = &dmx_motors[id];
    Stepper_t *m = &motors[id];

    /* 手动停车锁：锁住期间连归零状态机也不推进，真正停在原地 */
    if (ShuMa_StopHold(id)) return 0;

    if (dm->_ZeroState == GUILING_CHENGGONG) return 1;
    if (dm->_ZeroState == GUILING_STOPPED)   return 0;

    if((uint32_t)(LocalTime - dm->zero_start_ms) >= SHUMA_ZERO_TIMEOUT_MS)
    {
        Stepper_Stop(id);
        dm->_ZeroState = GUILING_CHENGGONG; /* 允许 DMX 接管，但 zero_timed_out 保持报警 */
        dm->zero_timed_out = 1;
        printf("Motor %d zero TIMEOUT, stopped\r\n", id);
        return 1;
    }

    switch (dm->_ZeroState) {
    case GUILING_PRE_OFFSET:
        // 【落地参数】：执行“归零前偏移 500 步”
        if (!m->is_running || m->current_pos == dm->pre_offset_target) {
            Stepper_Stop(id);
            dm->_ZeroState = SHUNSHIZHEN_ZHUNBEI; // 走完偏移，再开始光电找零
        }
        break;

    case SHUNSHIZHEN_ZHUNBEI:
        // 如果已经在光电区，顺时针脱离
        if (sensor_input) {
            if (!m->is_running || m->mode != MODE_1_CW) {
                Stepper_SetMode (id, MODE_1_CW, 0, 800.0f);
            }
        } else {
            Stepper_Stop (id);
            dm->_ZeroState = NISHIZHEN_ZHAOLING;
        }
        break;

    case NISHIZHEN_ZHAOLING:
        // 【落地参数】：按上位机设定的“归零速度”逆时针找零
        if (!m->is_running || m->mode != MODE_2_CCW) {
            Stepper_SetMode (id, MODE_2_CCW, 0, dm->_ZeroSpeed);
        }
        if (sensor_input) {
            Stepper_Stop (id);
            dm->_ZeroState = SHUNSHIZHEN_SHILING;
        }
        break;

    case SHUNSHIZHEN_SHILING:
        // 慢速 400Hz 脱开遮挡
        if (!m->is_running || m->mode != MODE_1_CW) {
            Stepper_SetMode (id, MODE_1_CW, 0, 400.0f);
        }
        if (!sensor_input) {
            Stepper_Stop (id);
            dm->_ZeroState = NISHIZHEN_JIANSU_ZHAOLING;
        }
        break;

    case NISHIZHEN_JIANSU_ZHAOLING:
        // 150Hz 极低速精确定位原点边沿
        if (!m->is_running || m->mode != MODE_2_CCW) {
            Stepper_SetMode (id, MODE_2_CCW, 0, 150.0f);
        }
        if (sensor_input) {
            Stepper_Stop (id);
            
            // 【落地参数】：将当前位置校准为“零点偏移”
            int32_t home = ShuMa_ClampPos (id, dm->zero_offset - ShuMa_PosMax(id));
            m->current_pos = home;
            m->target_pos  = home;
            dm->_ZeroState = GUILING_CHENGGONG;
            dm->zero_timed_out = 0;
            dm->zero_invalid = 0;
            printf ("Motor %d zero OK, offset_pos=%ld\r\n", id, (long)home);
            return 1;
        }
        break;

    default:
        break;
    }

    return 0;
}

static void ShuMa_SetContinuous(uint8_t id, Motor_Mode_e mode, float speed)
{
    Stepper_t *m = &motors[id];
    int8_t wanted_dir = (mode == MODE_1_CW) ? 1 : -1;

    /* 连续运行中反向：先把目标速度降为零，下一拍仍由本函数完成换向。 */
    if(m->is_running &&
       (m->mode == MODE_1_CW || m->mode == MODE_2_CCW) &&
       m->dir != wanted_dir && m->cur_speed > 1.0f)
    {
        m->target_speed = 0.0f;
        return;
    }
    Stepper_SetMode(id, mode, 0, speed);
}

static void Process_DMX_Control (uint8_t id, uint8_t *RxData_dmx) {
    DMX_Motor_Control_t *dm = &dmx_motors[id];
    Stepper_t *m = &motors[id];

    uint8_t ch_zero = RxData_dmx[0];
    uint8_t ch_mode = RxData_dmx[1];
    uint8_t ch_cu   = RxData_dmx[2];
    uint8_t ch_xi   = RxData_dmx[3];
    uint8_t ch_spd  = RxData_dmx[4];

    if (dm->stop_hold) return; // 手动停止锁生效中

    // DMX 触发重新归零
    if (ch_zero > 50 && dm->last_dmx_zero <= 50) {
        ShuMa_StartZero(id);
        dm->last_dmx_zero = ch_zero;
        return;
    }
    dm->last_dmx_zero = ch_zero;

    // 【落地参数】：根据上位机设置的 _maxSpeed 动态缩放 DMX 速度通道
    float target_speed = 500.0f + ((float)ch_spd / 255.0f) * (dm->_maxSpeed - 500.0f);

    if (ch_mode < 90) {
        uint32_t dmx_val = ((uint32_t)ch_cu << 8) | ch_xi;
        int32_t target_steps = (int32_t)(dm->_xishu * (float)dmx_val) - ShuMa_PosMax (id);
        target_steps = ShuMa_ClampPos (id, target_steps);

        int32_t diff = target_steps - m->target_pos;
        if (diff < 0) diff = -diff;

        if (diff > 1 || ch_spd != dm->last_dmx_speed || m->mode != MODE_3_POS) {
            dm->last_dmx_speed = ch_spd;
            Stepper_SetMode (id, MODE_3_POS, target_steps, target_speed);
        }
    } else if (ch_mode < 170) {
        if (m->mode != MODE_1_CW || ch_spd != dm->last_dmx_speed) {
            dm->last_dmx_speed = ch_spd;
            ShuMa_SetContinuous(id, MODE_1_CW, target_speed);
        }
    } else {
        if (m->mode != MODE_2_CCW || ch_spd != dm->last_dmx_speed) {
            dm->last_dmx_speed = ch_spd;
            ShuMa_SetContinuous(id, MODE_2_CCW, target_speed);
        }
    }
}

/* 延迟重初始化单路 */
void ShuMa_ReinitMotor (uint8_t id) {
    if (id >= MOTOR_NUM) return;
    ShuMa_ApplyCfg(id);
}

void ShuMa_SyncParamCache (void) {
    ShuMa_FillParamBlock(&s_param_cfg);
    s_param_valid = 1;
}

void ShuMa_MarkParamChanged (uint8_t id) {
    if (id >= MOTOR_NUM) return;
    /* 同步当前运行时参数到 s_param_cfg，防止 300ms 延迟重初始化时被旧 Flash 参数覆盖 */
    ShuMa_SyncParamCache();
    s_dirty_mask |= (uint8_t)(1u << id);
    s_dirty_tick = LocalTime;
    s_dirty_frames = 0;
}

void ShuMa_RequestReinit (uint8_t id) {
    if (id == 0xFF) {
        s_reinit_mask = (uint8_t)((1u << MOTOR_NUM) - 1u);
    } else if (id < MOTOR_NUM) {
        s_reinit_mask |= (uint8_t)(1u << id);
    }
}

void ShuMa_RequestSave (void) {
    s_save_req = 1;
    s_save_tick = LocalTime;
    s_save_frames = 0;
}

static void ShuMa_HandlePending (void) {
    if (s_reinit_mask) {
        uint8_t mask = s_reinit_mask;
        s_reinit_mask = 0;
        for (uint8_t i = 0; i < MOTOR_NUM; i++) {
            if (mask & (uint8_t)(1u << i)) ShuMa_ReinitMotor (i);
        }
    }

    if (s_dirty_mask) {
        if (s_dirty_frames < 0xFFFF) s_dirty_frames++;
        if (((uint32_t)(LocalTime - s_dirty_tick) >= PARAM_SETTLE_MS) || (s_dirty_frames >= PARAM_SETTLE_MAX)) {
            uint8_t mask = s_dirty_mask;
            s_dirty_mask = 0;
            for (uint8_t i = 0; i < MOTOR_NUM; i++) {
                if (mask & (uint8_t)(1u << i)) ShuMa_ReinitMotor (i);
            }
        }
    }

    if (s_save_req) {
        if (s_save_frames < 0xFFFF) s_save_frames++;
        if (s_reinit_mask == 0 && s_dirty_mask == 0 &&
            (((uint32_t)(LocalTime - s_save_tick) >= SAVE_DELAY_MS) || (s_save_frames >= SAVE_DELAY_MAX))) {
            /* 处于 2s 写盘冷却期内时保留 s_save_req，到期自动补写，避免丢配置 */
            if (ARTNET_SaveCooldownLeftMs() > 0u) return;
            s_save_req = 0;
            if(ShuMa_SaveParams()) printf("ShuMa params saved\r\n");
        }
    }
}

static void ShuMa_WrapContinuous (uint8_t id) {
    Stepper_t *m = &motors[id];
    if (m->mode != MODE_1_CW && m->mode != MODE_2_CCW) return;

    int32_t span = (int32_t)dmx_motors[id]._maxPos;
    if (span <= 0) return;

    int32_t half = span / 2;
    int32_t pos  = m->current_pos;
    if (pos >= -half && pos <= half) return;

    {
        uint16_t tim2_ie = TIM2->DMAINTENR & TIM_IT_Update;
        TIM2->DMAINTENR &= (uint16_t)~TIM_IT_Update;
        pos = m->current_pos;
        int32_t off = pos + half;
        off %= span;
        if (off < 0) off += span;
        m->current_pos = off - half;
        if (tim2_ie) TIM2->DMAINTENR |= TIM_IT_Update;
    }
}

// 主循环入口
void ShuMaLoop (void) {
    u8 dmx_ok = ((u32)DMX_A + (u32)(MOTOR_NUM * 6u) <= 512u) ? 1u : 0u;
    u8 allow_dmx = (App_HasControlActivity() && !App_IsFailSafeActive()) ? 1u : 0u;
    ShuMa_HandlePending();

    for (uint8_t i = 0; i < MOTOR_NUM; i++) {
        // 1. 连续旋转防溢出
        ShuMa_WrapContinuous (i);

        // 2. 滤波输入
        uint8_t stable_sensor = lingdian_filtered (i);

        // 3. 无论是否收到 DMX 都必须推进归零；归零完成后仅在有有效控制信号时跟随 DMX
        if (Process_Zeroing (i, stable_sensor) && dmx_ok && allow_dmx) {
            Process_DMX_Control (i, &dmx_data[DMX_A + i * 6]);
        }
    }
}