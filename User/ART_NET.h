/*
 * ART_NET.h
 *
 *  Created on: 2023��11��1��
 *      Author: 75219
 */

#ifndef USER_ART_NET_H_
#define USER_ART_NET_H_

#include <stdint.h>

#ifdef __cplusplus
 extern "C" {
#endif
// ================== ������ ==================
#define NET_MODULE_FLAG           "xinqi_config"        // ���ñ�־
#define NET_MODULE_FLAG_LEN       16

#define NET_MODULE_CMD_SEARCH     0                     // �����豸
#define NET_MODULE_CMD_GET        1                     // ��ȡ��Ϣ
#define NET_MODULE_CMD_SET        2                     // ������Ϣ
#define NET_MODULE_CMD_RESET      3                     // �����豸

/* CH32V307VCT6 物理 Flash 为 480KB（0x08000000~0x08077FFF），此处取末尾 256B 页；
 * Ld/Link.ld 限制程序区为 192KB，避免覆盖配置页。移植到 256KB 芯片务必修改此地址！ */
#define PAGE_WRITE_START_ADDR     ((uint32_t)0x08077F00)
#define FLASH_PAGE_SIZE           256
#define CFG_LEN                   93
#define CHECKCODE1                0x11
#define CHECKCODE2                0x22
/* ---- Flash �ڵ�� 7 ������飺������ҳͬҳ������ CFG_LEN ֮�� ---- */
#define PARAM_OFFSET_IN_PAGE      96                                  /* 4 �ֽڶ��� */
#define PARAM_MAGIC               0x5354524Du                        /* ��������Ч��� */
// ================== ����ģʽ ==================
#define GONGZUO_MODE_NONE                 0x0  // �����������
#define GONGZUO_MODE_DMX_IN               0x1  // DMX ����
#define GONGZUO_MODE_NET_IN               0x2  // ��������
#define GONGZUO_MODE_DMX_NET_IN           0x3  // ����+DMX����
#define GONGZUO_MODE_DMX_IN_NET_OUT       0x4 // DMX���룬�������
#define GONGZUO_MODE_DMX_OUT_NET_IN       0x5 // DMX�������������
// ================== �豸���� ==================
#define SHEBEI_TYPE_NONE          0x0
#define SHEBEI_TYPE_SWITCH        0x1  // ������
#define SHEBEI_TYPE_ANALOG        0x2  // ģ����
#define SHEBEI_TYPE_DIGITAL       0x3  // ������
#define SHEBEI_TYPE_TIAOQUAN       0x4  // ��Ȫ
// ================== Art-Net OpCode (Big Endian) ==================
#define OP_POLL           0x2000
#define OP_POLL_REPLY     0x2100
#define OP_OUTPUT         0x5000
#define OP_DMX            0x5000
#define OP_ADDRESS        0x6000
#define OP_INPUT          0x7000
// ================== ���� ==================
#define MaxDataLength 512
// ================== �ṹ�� ==================
/* �Զ���ͨ��Э�飨UDP 50000�������ù����շ��ã����ȹ̶� 117 �ֽڣ���ģ� */
typedef struct {
    u8 flag[NET_MODULE_FLAG_LEN];   /* [ 0..15] "xinqi_config" */
    u8 cmd;                         /* [16]     ���� */
    u8 id[6];                       /* [17..22] MAC */
    u8 len;                         /* [23]     ���ݳ��� */
    u8 dat[CFG_LEN];                /* [24..116] ����ҳ 93 �ֽ� */
} net_comm_t;

/* ����ҳ��93 �ֽڣ�CFG_LEN����Flash ҳ���� UDP ���ð� dat[] ������һ�ݲ���
 * ------------------------------------------------------------
 *  ƫ�� �ֽ� �ֶ�             ˵��
 *    0   21  shebei_name      �豸�������㲹 0��
 *   21    4  src_ip           ���� IP
 *   25    4  mask             ��������
 *   29    4  gateway          ���أ�ԭƴд getway���Ѹ�����
 *   33    4  dest_ip          Art-Net / DMX Ŀ�� IP
 *   37    2  dmx_start_addr   ��ʼ DMX ��ַ�����ֽ���ǰ��
 *   39    1  gongzuo_moshi    ����ģʽ
 *   40    1  shebeileixing    �豸����
 *   41   50  peizhixinxi      ǰ 41 �ֽ��� shumaliang_cfg_t���� 9 �ֽ�����
 *   91    2  cfg_flag         {CHECKCODE1, CHECKCODE2}
 * ------------------------------------------------------------
 * ע�⣺�ߴ类 UDP ���ð��������ù��������� 93 �ֽڣ���ֹ��ɾ�ֶΣ�
 */
typedef struct {
    u8  shebei_name[21];
    u8  src_ip[4];
    u8  mask[4];
    u8  gateway[4];       // ԭ getway �� ����ƴд
    u8  dest_ip[4];
    u8  dmx_start_addr[2];
    u8  gongzuo_moshi;
    u8  shebeileixing;
    u8  peizhixinxi[50];
    u8  cfg_flag[2];      // ӦΪ {CHECKCODE1, CHECKCODE2}
} peizhi_cfg_t;

/* peizhixinxi[50] ��ǰ 41 �ֽڣ�shumaliang_cfg_t����ֻװ���¡�ϸ�� + ���λ�á�
 * ------------------------------------------------------------
 *  ƫ�� �ֽ� �ֶ�             ˵��
 *    0    1  lingdian         ����
 *    1   16  xinfen           8 · �� 2 �ֽڣ�xinfen[2i] ���ֽڡ�xinfen[2i+1] ���ֽ�
 *   17    8  jiansubi         8 ·���ٱȣ�������δ���뻻�㣩
 *   25   16  lingdianweizhi   8 · �� 2 �ֽڣ�[0..7] �Ǹ��ֽڡ�[8..15] �ǵ��ֽ�
 *                             u16 �޷��Ŵ洢����������밴 (int16_t) ���ͣ�
 *                             ����ƫ�ƣ��� -3200���ᱻ���� 62336
 *   41    9  �����ã������Ժ�
 * ------------------------------------------------------------
 * ���� 5 �����ٶ�/���ٶ�/�����ٶ�/����ǰƫ��/�Զ����㣩�������
 * ����ͬһ Flash ҳƫ�� 96 �� motor_param_cfg_t �������
 * �� PARAM_MAGIC + У�������֣����߳ߴ綼���ܶ���
 */
typedef struct {
    u8  lingdian;         // ����
    u8  xinfen[16];
    u8  jiansubi[8];
    u8  lingdianweizhi[16];
} shumaliang_cfg_t;

/* �����ڶ��ף��ṹ��ߴ�һ�ģ����漸�����̱��뱨������ֹ��Ĭ��λ�� */
typedef char CFG_SIZE_CHECK[(sizeof(peizhi_cfg_t) == CFG_LEN) ? 1 : -1];
typedef char SHUMA_SIZE_CHECK[(sizeof(shumaliang_cfg_t) == 41) ? 1 : -1];
typedef char PZX_FIT_CHECK[(sizeof(shumaliang_cfg_t) <= 50) ? 1 : -1];
typedef char NET_COMM_SIZE_CHECK[(sizeof(net_comm_t) == 117) ? 1 : -1];   /* 16+1+6+1+93 */

/* �̻��� Flash �� 8 ·���������ֵ���� 16 λ�ڣ�256 �ֽ�ҳװ���� */
typedef struct __attribute__((packed)) {
    u32     magic;                 /* PARAM_MAGIC */
    u16     xifen[8];              /* ϸ�� (��/Ȧ) */
    u16     max_speed[8];          /* ����ٶ� (Hz) */
    u16     accel[8];              /* ���ٶ� (Hz/s) */
    u16     zero_speed[8];         /* �����ٶ� (Hz) */
    int16_t zero_offset[8];        /* ���ƫ�� (��, �з���) */
    u16     pre_zero_offset[8];    /* ����ǰƫ�� (��) */
    u8      auto_zero[8];          /* �ϵ��Զ����� 1/0 */
    u8      rsv[3];
    u8      check;                 /* ǰ 111 �ֽ� XOR У�� */
} motor_param_cfg_t;

/* �����ڶ��ף��ṹ����� 112 �ֽڣ�������������� 1 �� Flash ҳ�� */
typedef char ART_PARAM_SIZE_CHECK[(sizeof(motor_param_cfg_t) == 112) ? 1 : -1];
typedef char ART_PARAM_PAGE_CHECK[((PARAM_OFFSET_IN_PAGE + sizeof(motor_param_cfg_t)) <= FLASH_PAGE_SIZE) ? 1 : -1];

/* ============ ��λ���������ã�8080 ͨ����һ���������꣩ ============
 * ��  'c'(0x63)                      -> �� 'C' + device_cfg_t(153) = 154 �ֽ�
 * д  'C'(0x43) + device_cfg_t(153)  -> �� 'K' + status(1)
 * ����'R'(0x52)                      -> �� 'K' + status(1)
 * ����'b'(0x62)                      -> �� 'K' + status(1)�����λ
 * ------------------------------------------------------------
 *  ƫ�� �ֽ� �ֶ�             ˵��
 *    0   21  shebei_name      �豸�������㲹 0��
 *   21    4  src_ip           ���� IP
 *   25    4  mask             ����
 *   29    4  gateway          ����
 *   33    4  dest_ip          Ŀ�� IP�����ͼ���Ч������������
 *   37    2  dmx_start_addr   ��ʼ DMX ��ַ 1..512
 *   39    1  gongzuo_moshi    ����ģʽ GONGZUO_MODE_*
 *   40    1  shebeileixing    �豸���� SHEBEI_TYPE_*
 *   41  112  param            8 · 7 �������magic/check �ɹ̼����λ��д 0��
 * =153 �ֽ�
 */
#define DEV_CFG_LEN                   153
#define DEV_CMD_READ                  'c'
#define DEV_CMD_WRITE                 'C'
#define DEV_CMD_DATA                  'C'
#define DEV_CMD_ACK                   'K'
#define DEV_CMD_FACTORY               'R'
#define DEV_CMD_REBOOT                'b'

/* 'K' Ӧ����� status �� */
#define DEV_ST_OK                     0   /* �ѱ��棬�������� */
#define DEV_ST_NEED_REBOOT            1   /* �ѱ��棬IP/ģʽ/���ͱ��ˣ���������Ч */
#define DEV_ST_BAD_IP                 2   /* IP / ����Ƿ� */
#define DEV_ST_BAD_RANGE              3   /* ��ֵԽ�� */
#define DEV_ST_FLASH_ERR              4   /* �����Ƿ���ϸ�ֵȣ� */

typedef struct __attribute__((packed)) {
    u8  shebei_name[21];
    u8  src_ip[4];
    u8  mask[4];
    u8  gateway[4];
    u8  dest_ip[4];
    u16 dmx_start_addr;
    u8  gongzuo_moshi;
    u8  shebeileixing;
    motor_param_cfg_t param;
} device_cfg_t;

typedef char DEV_CFG_SIZE_CHECK[(sizeof(device_cfg_t) == DEV_CFG_LEN) ? 1 : -1];

typedef struct S_ArtHeader {
    u8 ID[8];                    // protocol ID = "Art-Net"
    ushort OpCode;
} T_ArtHeader;

// Art-Net DMX �������� packed��
#pragma pack(push, 1)
typedef struct {
    u8   ID[8];           // "Art-Net"
    u16  OpCode;           // OP_DMX (0x5000)
    u8   ProtVerHi;
    u8   ProtVerLo;        // �Ƽ� 14
    u8   Sequence;
    u8   Physical;
    u8   SubUni;           // Universe LSB
    u8   Net;              // Universe MSB (7 bits)
    u16  Length;           // 16-bit length (network byte order)
    u8   Data[MaxDataLength];
} T_ArtDmx_t;
#pragma pack(pop)

// ================== �������� ==================

// Flash ����
void CFG_READ(u32 StartAddr, u8 *Buffer, u32 Length);
void CFG_ERASE(u32 Page_Address, u32 Length);
FLASH_Status CFG_WRITE(u32 StartAddr, const u8 *Buffer, u32 Length);
void ARTNET_ReadParam(void *buf, u32 len);                        /* 读取参数块 */
u8 ARTNET_ParamChecksum(const motor_param_cfg_t *p);               /* 参数块 XOR 校验 */
u32 ARTNET_SaveCooldownLeftMs(void);                             /* 距下次可写 Flash 剩余毫秒数 */
u8 ARTNET_SaveConfigEx(const u8 *param, u32 len);                /* 完整写入并回读校验，1=成功 */
u8 ARTNET_SaveConfigExUrgent(const u8 *param, u32 len);          /* 关键单次操作（250ms 最小间隔），1=成功 */
u8 ARTNET_FactoryDefaults(void);                                 /* 默认配置+默认参数，1=成功 */
u8 Cfg_ValidateIp(const u8 ip[4], u8 allow_zero);                /* IPv4 合法性校验 */
u8 Cfg_ValidateMask(const u8 mask[4]);                           /* 连续子网掩码校验 */
u8 Cfg_ValidatePage(const peizhi_cfg_t *c, u8 check_type_range); /* 配置页合法性校验 */
extern u8 Default_cfg[CFG_LEN];                              /* factory default config page */
extern const motor_param_cfg_t Default_param_cfg;            /* default 7 params, defined in ART_NET.c */               /* ����ҳ + ������һ��д�� */

// ��ʼ������ѭ��
void ARTNET_Init(void);
void ARTNET_LOOP(void);

// ���ͺ���
void ART_NET_SEND_DATA(void);
u8 ARTNET_SaveConfig(void);        // 完整写入并回读校验，1=成功

// �ص�����
void WCHNET_CreateUdpSocket0(void);
void WCHNET_CreateUdpSocket1(void);
void WCHNET_HandleGlobalInt(void);

#ifdef __cplusplus
}
#endif

#endif /* USER_ART_NET_H_ */
