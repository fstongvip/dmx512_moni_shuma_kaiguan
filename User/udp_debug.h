#ifndef __UDP_DEBUG_H__
#define __UDP_DEBUG_H__

#include "ch32v30x.h"
#include "wchnet.h"

#define UDP_DEBUG_PORT      8080

u8   UDP_Debug_Init(void);
void UDP_Debug_Recv(struct _SOCK_INF *socinf, u32 ipaddr, u16 port, u8 *buf, u32 len);

#endif