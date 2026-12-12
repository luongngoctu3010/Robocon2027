#include "udp.h"
#include "robot_app.h"
#include "protocol.h"
#include "lwip/pbuf.h"
#include "lwip/sys.h"
#include "lwip/udp.h"
#include <string.h>

#define UDP_CONTROL_PORT       5005U
#define UDP_SERVO_PORT         5006U
#define UDP_ENCODER_PORT       5001U
#define UDP_STATUS_PORT        5002U
#define CONTROL_BUFFER_SIZE     128U
#define ENCODER_PACKET_SIZE      28U

static struct udp_pcb *control_pcb;
static struct udp_pcb *servo_pcb;
static ip_addr_t peer_address;
static ip_addr_t configured_minipc_address;
static uint8_t peer_known;
static uint16_t v1_tx_sequence;

static uint8_t UDP_IsConfiguredMiniPC(const ip_addr_t *address)
{
    return (uint8_t)((address != NULL) &&
                     (ip_addr_cmp(address, &configured_minipc_address) != 0));
}

static void WriteLE16(uint8_t *destination, uint16_t value)
{
    destination[0] = (uint8_t)value;
    destination[1] = (uint8_t)(value >> 8);
}

static void WriteLE32(uint8_t *destination, uint32_t value)
{
    destination[0] = (uint8_t)value;
    destination[1] = (uint8_t)(value >> 8);
    destination[2] = (uint8_t)(value >> 16);
    destination[3] = (uint8_t)(value >> 24);
}

static void UDP_ControlReceive(void *argument,
                               struct udp_pcb *pcb,
                               struct pbuf *packet,
                               const ip_addr_t *address,
                               u16_t port)
{
    uint8_t data[CONTROL_BUFFER_SIZE];
    u16_t length;
    (void)argument;
    (void)pcb;
    (void)port;

    if (packet == NULL)
    {
        return;
    }

    if (UDP_IsConfiguredMiniPC(address) == 0U)
    {
        pbuf_free(packet);
        return;
    }

    length = packet->tot_len;
    if ((length > 0U) && (length <= sizeof(data)))
    {
        if (pbuf_copy_partial(packet, data, length, 0U) == length)
        {
            UDP_Manager_RememberPeer(address);

            if ((length >= 2U) && (data[0] == 'B') && (data[1] == 'R'))
            {
                Robot_ProtocolV1Packet decoded;

                if ((Protocol_DecodeV1(data, length, &decoded) != 0U) &&
                    (decoded.message_type == ROBOT_V1_MESSAGE_COMMAND))
                {
                    if (Protocol_ValidateCommandV1(&decoded) == 0U)
                    {
                        UDP_Manager_SendV1Ack(decoded.sequence, decoded.command_id,
                                              ROBOT_V1_ACK_BAD_VALUE, sys_now());
                    }
                    else if (RobotApp_QueueV1Control(data, length) == 0U)
                    {
                        UDP_Manager_SendV1Ack(decoded.sequence, decoded.command_id,
                                              ROBOT_V1_ACK_BUSY, sys_now());
                    }
                }
            }
            else if (RobotApp_QueueControl(data, length) == 0U)
            {
                UDP_Manager_SendStatus("COMMAND_REJECTED:QUEUE_FULL");
            }
        }
    }
    else
    {
        UDP_Manager_RememberPeer(address);
        UDP_Manager_SendStatus("COMMAND_REJECTED:BAD_LENGTH");
    }

    pbuf_free(packet);
}

static void UDP_ServoReceive(void *argument,
                             struct udp_pcb *pcb,
                             struct pbuf *packet,
                             const ip_addr_t *address,
                             u16_t port)
{
    uint8_t data[CONTROL_BUFFER_SIZE];
    u16_t length;
    (void)argument;
    (void)pcb;
    (void)port;

    if (packet == NULL)
    {
        return;
    }

    if (UDP_IsConfiguredMiniPC(address) == 0U)
    {
        pbuf_free(packet);
        return;
    }

    length = packet->tot_len;
    UDP_Manager_RememberPeer(address);
    if ((length > 0U) && (length <= sizeof(data)) &&
        (pbuf_copy_partial(packet, data, length, 0U) == length))
    {
        if (RobotApp_QueueServo(data, length) == 0U)
        {
            UDP_Manager_SendStatus("COMMAND_REJECTED:QUEUE_FULL");
        }
    }
    else
    {
        UDP_Manager_SendStatus("SERVO_REJECTED:BAD_LENGTH");
    }

    pbuf_free(packet);
}

void UDP_Manager_Init(void)
{
    IP_ADDR4(&configured_minipc_address, 192U, 168U, 10U, 2U);

    control_pcb = udp_new_ip_type(IPADDR_TYPE_V4);
    if (control_pcb == NULL)
    {
        Error_Handler();
    }

    if (udp_bind(control_pcb, IP_ADDR_ANY, UDP_CONTROL_PORT) != ERR_OK)
    {
        udp_remove(control_pcb);
        control_pcb = NULL;
        Error_Handler();
    }

    udp_recv(control_pcb, UDP_ControlReceive, NULL);

    servo_pcb = udp_new_ip_type(IPADDR_TYPE_V4);
    if (servo_pcb == NULL)
    {
        Error_Handler();
    }

    if (udp_bind(servo_pcb, IP_ADDR_ANY, UDP_SERVO_PORT) != ERR_OK)
    {
        udp_remove(servo_pcb);
        servo_pcb = NULL;
        Error_Handler();
    }

    udp_recv(servo_pcb, UDP_ServoReceive, NULL);
}

void UDP_Manager_RememberPeer(const ip_addr_t *address)
{
    if (address != NULL)
    {
        ip_addr_copy(peer_address, *address);
        peer_known = 1U;
    }
}

void UDP_Manager_SendStatus(const char *message)
{
    struct pbuf *packet;
    u16_t length;

    if ((control_pcb == NULL) || (peer_known == 0U) || (message == NULL))
    {
        return;
    }

    length = (u16_t)strlen(message);
    packet = pbuf_alloc(PBUF_TRANSPORT, length, PBUF_RAM);
    if (packet == NULL)
    {
        return;
    }

    if (pbuf_take(packet, message, length) == ERR_OK)
    {
        (void)udp_sendto(control_pcb,
                         packet,
                         &peer_address,
                         UDP_STATUS_PORT);
    }
    pbuf_free(packet);
}

void UDP_Manager_SendV1Ack(uint16_t acknowledged_sequence,
                           uint16_t command_id,
                           uint16_t result_code,
                           uint32_t firmware_tick_ms)
{
    Robot_ProtocolV1Packet response;
    uint8_t encoded[ROBOT_PROTOCOL_V1_HEADER_SIZE + 8U + ROBOT_PROTOCOL_V1_CRC_SIZE];
    size_t length;
    struct pbuf *packet;

    if ((control_pcb == NULL) || (peer_known == 0U))
    {
        return;
    }

    (void)memset(&response, 0, sizeof(response));
    response.message_type = ROBOT_V1_MESSAGE_ACK;
    response.sequence = v1_tx_sequence++;
    response.command_id = command_id;
    response.payload_length = 8U;
    WriteLE16(&response.payload[0], acknowledged_sequence);
    WriteLE16(&response.payload[2], result_code);
    WriteLE32(&response.payload[4], firmware_tick_ms);
    length = Protocol_EncodeV1(&response, encoded, sizeof(encoded));
    if (length == 0U)
    {
        return;
    }

    packet = pbuf_alloc(PBUF_TRANSPORT, (u16_t)length, PBUF_RAM);
    if (packet == NULL)
    {
        return;
    }

    if (pbuf_take(packet, encoded, (u16_t)length) == ERR_OK)
    {
        (void)udp_sendto(control_pcb, packet, &peer_address, UDP_STATUS_PORT);
    }
    pbuf_free(packet);
}

void UDP_Manager_SendV1Fault(uint16_t fault_code,
                             uint16_t source_id,
                             uint16_t related_sequence,
                             uint32_t firmware_tick_ms)
{
    Robot_ProtocolV1Packet response;
    uint8_t encoded[ROBOT_PROTOCOL_V1_HEADER_SIZE + 10U + ROBOT_PROTOCOL_V1_CRC_SIZE];
    size_t length;
    struct pbuf *packet;

    if ((control_pcb == NULL) || (peer_known == 0U))
    {
        return;
    }

    (void)memset(&response, 0, sizeof(response));
    response.message_type = ROBOT_V1_MESSAGE_FAULT;
    response.sequence = v1_tx_sequence++;
    response.command_id = fault_code;
    response.payload_length = 10U;
    WriteLE16(&response.payload[0], fault_code);
    WriteLE16(&response.payload[2], source_id);
    WriteLE16(&response.payload[4], related_sequence);
    WriteLE32(&response.payload[6], firmware_tick_ms);
    length = Protocol_EncodeV1(&response, encoded, sizeof(encoded));
    if (length == 0U)
    {
        return;
    }

    packet = pbuf_alloc(PBUF_TRANSPORT, (u16_t)length, PBUF_RAM);
    if (packet == NULL)
    {
        return;
    }

    if (pbuf_take(packet, encoded, (u16_t)length) == ERR_OK)
    {
        (void)udp_sendto(control_pcb, packet, &peer_address, UDP_STATUS_PORT);
    }
    pbuf_free(packet);
}

void UDP_Manager_SendEncoderTelemetry(uint32_t sequence,
                                      uint32_t tick,
                                      const int32_t counts[4])
{
    uint8_t payload[ENCODER_PACKET_SIZE] = {0};
    struct pbuf *packet;
    uint32_t i;

    if ((control_pcb == NULL) || (peer_known == 0U) || (counts == NULL))
    {
        return;
    }

    payload[0] = 'R';
    payload[1] = 'B';
    payload[2] = 1U;
    payload[3] = ENCODER_PACKET_SIZE;
    WriteLE32(&payload[4], sequence);
    WriteLE32(&payload[8], tick);
    for (i = 0U; i < 4U; ++i)
    {
        WriteLE32(&payload[12U + (i * 4U)], (uint32_t)counts[i]);
    }

    packet = pbuf_alloc(PBUF_TRANSPORT, sizeof(payload), PBUF_RAM);
    if (packet == NULL)
    {
        return;
    }

    if (pbuf_take(packet, payload, sizeof(payload)) == ERR_OK)
    {
        (void)udp_sendto(control_pcb,
                         packet,
                         &peer_address,
                         UDP_ENCODER_PORT);
    }
    pbuf_free(packet);
}

void UDP_Manager_SendV1Telemetry(const uint8_t *payload, uint16_t length)
{
    Robot_ProtocolV1Packet response;
    uint8_t encoded[ROBOT_PROTOCOL_V1_MAX_PACKET];
    size_t encoded_length;
    struct pbuf *packet;

    if ((control_pcb == NULL) || (peer_known == 0U) || (payload == NULL) ||
        (length != ROBOT_V1_TELEMETRY_PAYLOAD_SIZE))
    {
        return;
    }
    (void)memset(&response, 0, sizeof(response));
    response.message_type = ROBOT_V1_MESSAGE_TELEMETRY;
    response.sequence = v1_tx_sequence++;
    response.payload_length = length;
    (void)memcpy(response.payload, payload, length);
    encoded_length = Protocol_EncodeV1(&response, encoded, sizeof(encoded));
    if (encoded_length == 0U)
    {
        return;
    }
    packet = pbuf_alloc(PBUF_TRANSPORT, (u16_t)encoded_length, PBUF_RAM);
    if (packet == NULL)
    {
        return;
    }
    if (pbuf_take(packet, encoded, (u16_t)encoded_length) == ERR_OK)
    {
        (void)udp_sendto(control_pcb, packet, &peer_address, UDP_ENCODER_PORT);
    }
    pbuf_free(packet);
}
