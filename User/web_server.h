#ifndef __WEB_SERVER_H__
#define __WEB_SERVER_H__

#include "ch32v30x.h"

/* 内置 MCU Web 上位机（TCP 端口 80，直接由 CH32V30x 片内 Flash 提供页面与 JSON API）
 * 适配 User/net_config.h 中 WCHNET_NUM_TCP = 1 / WCHNET_NUM_TCP_LISTEN = 1：
 *   - 全部响应使用 Connection: close
 *   - 大响应（HTML）在 WebServer_Poll() 中按 <=1400B 分片发送
 *   - 空闲/发送超时自动释放连接，避免单个浏览器标签页卡死唯一 TCP 槽位
 */
#define WEB_SERVER_PORT   80u

void WebServer_Init(void);
void WebServer_HandleSockInt(u8 socketid, u8 initstat);
void WebServer_Poll(void);

#endif /* __WEB_SERVER_H__ */
