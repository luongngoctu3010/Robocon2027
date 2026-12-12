#ifndef ROBOT_UDP_H
#define ROBOT_UDP_H

#include "lwip/ip_addr.h"
#include <stdint.h>

void UDP_Manager_Init(void);
void UDP_Manager_RememberPeer(const ip_addr_t *address);
void UDP_Manager_SendStatus(const char *message);
void UDP_Manager_SendV1Ack(uint16_t acknowledged_sequence,
                          uint16_t command_id,
                          uint16_t result_code,
                          uint32_t firmware_tick_ms);
void UDP_Manager_SendV1Fault(uint16_t fault_code,
                             uint16_t source_id,
                             uint16_t related_sequence,
                             uint32_t firmware_tick_ms);
void UDP_Manager_SendEncoderTelemetry(uint32_t sequence,
                                     uint32_t tick,
                                     const int32_t counts[4]);
void UDP_Manager_SendV1Telemetry(const uint8_t *payload, uint16_t length);

#endif
