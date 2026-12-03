#ifndef VOFA_UDP_BRIDGE_H
#define VOFA_UDP_BRIDGE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define UDP_MAX_COMMAND 256U
/** 回环单实例。一个 socket 绑定 1348，向 1347 发波形。 */
bool udp_open(void);
void udp_close(void);
bool udp_send_wave(const uint8_t *bytes, size_t length);
/** 返回字节数；0 无数据，-1 丢弃非法数据报，-2 I/O 错误。 */
int udp_receive(uint8_t bytes[UDP_MAX_COMMAND + 1U]);
#endif
