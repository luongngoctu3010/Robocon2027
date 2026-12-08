#ifndef ROBOT_UDP_H
#define ROBOT_UDP_H

#include "lwip/ip_addr.h"
#include <stdint.h>

void UDP_Manager_Init(void);
void UDP_Manager_RememberPeer(const ip_addr_t *address);
void UDP_Manager_SendStatus(const char *message);
void UDP_Manager_SendEncoderTelemetry(uint32_t sequence,
                                     uint32_t tick,
                                     const int32_t counts[4]);

#endif
