#include "udp.h"
#include "robot_app.h"
#include "lwip/pbuf.h"
#include "lwip/udp.h"
#include <string.h>

#define UDP_CONTROL_PORT       5005U
#define UDP_SERVO_PORT         5006U
#define UDP_ENCODER_PORT       5001U
#define UDP_STATUS_PORT        5002U
#define CONTROL_BUFFER_SIZE      64U
#define ENCODER_PACKET_SIZE      28U

static struct udp_pcb *control_pcb;
static struct udp_pcb *servo_pcb;
static ip_addr_t peer_address;
static uint8_t peer_known;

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

    length = packet->tot_len;
    if ((length > 0U) && (length <= sizeof(data)))
    {
        if (pbuf_copy_partial(packet, data, length, 0U) == length)
        {
            UDP_Manager_RememberPeer(address);
            if (RobotApp_QueueControl(data, length) == 0U)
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
