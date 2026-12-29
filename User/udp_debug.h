#ifndef __UDP_DEBUG_H__
#define __UDP_DEBUG_H__

#include "ch32v30x.h"
#include "wchnet.h"
#include "ART_NET.h"

#define UDP_DEBUG_PORT      8080

u8   UDP_Debug_Init(void);
void UDP_Debug_Recv(struct _SOCK_INF *socinf, u32 ipaddr, u16 port, u8 *buf, u32 len);

/* 供内置 Web Server 共用的配置/类型/出厂重置接口（与 UDP 8080 完全一致） */
void DevCfg_Fill(device_cfg_t *p);
u8   DevCfg_Apply(const device_cfg_t *p);
u8   DevCfg_SwitchType(u8 new_type);
u8   DevCfg_Factory(void);

#endif