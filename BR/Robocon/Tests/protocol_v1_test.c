#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

/* Weak declaration lets this test compile against the legacy implementation;
 * the RED run must fail because the versioned decoder is not present yet. */
extern uint8_t Protocol_ValidateV1(const uint8_t *data, size_t length)
    __attribute__((weak));

typedef struct
{
    uint8_t message_type;
    uint16_t sequence;
    uint16_t command_id;
    uint16_t payload_length;
    uint8_t payload[114];
} Test_ProtocolV1Packet;

typedef struct
{
    int32_t vx_mm_s;
    int32_t vy_mm_s;
    int32_t wz_mrad_s;
} Test_MotionV1Command;

extern uint8_t Protocol_DecodeV1(const uint8_t *data,
                                 size_t length,
                                 Test_ProtocolV1Packet *packet)
    __attribute__((weak));

extern size_t Protocol_EncodeV1(const Test_ProtocolV1Packet *packet,
                                uint8_t *output,
                                size_t capacity)
    __attribute__((weak));

extern uint8_t Protocol_ValidateCommandV1(const Test_ProtocolV1Packet *packet)
    __attribute__((weak));
extern uint8_t Protocol_ParseMotionV1(const Test_ProtocolV1Packet *packet,
                                      Test_MotionV1Command *motion)
    __attribute__((weak));
extern uint8_t Protocol_CheckSequenceV1(uint8_t initialized,
                                        uint16_t previous_sequence,
                                        uint16_t candidate_sequence)
    __attribute__((weak));

typedef struct
{
    uint32_t uptime_ms;
    uint32_t accepted_command_seq;
    uint16_t robot_state;
    uint16_t safety_flags;
    uint16_t validity_flags;
    int32_t body_velocity[3];
    int32_t encoder_counts[4];
    uint16_t range_mm;
    uint16_t imu_yaw_centideg;
    uint16_t cylinder_limit_mask;
    uint8_t stepper_limit_mask;
} Test_TelemetryV1Snapshot;
extern size_t Protocol_EncodeTelemetryV1(const Test_TelemetryV1Snapshot *snapshot,
                                         uint8_t *output,
                                         size_t capacity)
    __attribute__((weak));

int main(void)
{
    const uint8_t stop_packet[] = {
        0x42U, 0x52U, 0x01U, 0x01U, 0x34U, 0x12U,
        0x01U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0xE7U, 0x31U
    };
    uint8_t bad_crc[sizeof(stop_packet)];
    Test_ProtocolV1Packet decoded;

    if (Protocol_ValidateV1 == NULL)
    {
        (void)fprintf(stderr, "FAIL: Protocol_ValidateV1 is not implemented\n");
        return 1;
    }

    assert(Protocol_ValidateV1(stop_packet, sizeof(stop_packet)) == 1U);
    assert(Protocol_ValidateV1(stop_packet, sizeof(stop_packet) - 1U) == 0U);
    if (Protocol_CheckSequenceV1 == NULL)
    {
        (void)fprintf(stderr, "FAIL: Protocol_CheckSequenceV1 is not implemented\n");
        return 1;
    }
    assert(Protocol_CheckSequenceV1(0U, 0U, 65535U) == 1U);
    assert(Protocol_CheckSequenceV1(1U, 65535U, 0U) == 1U); /* wrap */
    assert(Protocol_CheckSequenceV1(1U, 42U, 42U) == 2U);   /* duplicate */
    assert(Protocol_CheckSequenceV1(1U, 42U, 41U) == 0U);   /* stale */
    assert(Protocol_CheckSequenceV1(1U, 42U, 43U) == 1U);   /* next */

    for (size_t i = 0U; i < sizeof(stop_packet); ++i)
    {
        bad_crc[i] = stop_packet[i];
    }
    bad_crc[12] ^= 0x01U;
    assert(Protocol_ValidateV1(bad_crc, sizeof(bad_crc)) == 0U);

    if (Protocol_DecodeV1 == NULL)
    {
        (void)fprintf(stderr, "FAIL: Protocol_DecodeV1 is not implemented\n");
        return 1;
    }

    assert(Protocol_DecodeV1(stop_packet, sizeof(stop_packet), &decoded) == 1U);
    assert(decoded.message_type == 1U);
    assert(decoded.sequence == 0x1234U);
    assert(decoded.command_id == 1U);
    assert(decoded.payload_length == 0U);

    assert(Protocol_DecodeV1(stop_packet, sizeof(stop_packet), NULL) == 0U);

    assert(Protocol_EncodeTelemetryV1 != NULL);
    {
        Test_TelemetryV1Snapshot telemetry = {0};
        uint8_t payload[49];
        telemetry.uptime_ms = 0x01020304U;
        telemetry.accepted_command_seq = 9U;
        telemetry.robot_state = 1U;
        telemetry.safety_flags = 1U;
        telemetry.validity_flags = 0x42U; /* sequence + encoders */
        telemetry.encoder_counts[0] = -2;
        telemetry.encoder_counts[1] = 3;
        telemetry.encoder_counts[2] = 4;
        telemetry.encoder_counts[3] = 5;
        telemetry.range_mm = 123U; /* invalid fields must serialize as zero */
        assert(Protocol_EncodeTelemetryV1(&telemetry, payload, sizeof(payload)) == sizeof(payload));
        assert(payload[0] == 4U && payload[1] == 3U && payload[2] == 2U && payload[3] == 1U);
        assert(payload[4] == 9U && payload[8] == 1U && payload[12] == 0x42U);
        assert(payload[14] == 0U && payload[25] == 0U);
        assert(payload[26] == 0xFEU && payload[27] == 0xFFU && payload[28] == 0xFFU && payload[29] == 0xFFU);
        assert(payload[42] == 0U && payload[43] == 0U && payload[48] == 0U);
        assert(Protocol_EncodeTelemetryV1(&telemetry, payload, 48U) == 0U);
    }

    if (Protocol_EncodeV1 == NULL)
    {
        (void)fprintf(stderr, "FAIL: Protocol_EncodeV1 is not implemented\n");
        return 1;
    }
    {
        uint8_t encoded[sizeof(stop_packet)];
        assert(Protocol_EncodeV1(&decoded, encoded, sizeof(encoded)) == sizeof(stop_packet));
        for (size_t i = 0U; i < sizeof(stop_packet); ++i)
        {
            assert(encoded[i] == stop_packet[i]);
        }
        assert(Protocol_EncodeV1(&decoded, encoded, sizeof(encoded) - 1U) == 0U);
    }
    {
        const uint8_t ack_golden[] = {
            0x42U, 0x52U, 0x01U, 0x03U, 0x01U, 0x00U, 0x02U, 0x00U,
            0x08U, 0x00U, 0x00U, 0x00U, 0x34U, 0x12U, 0x00U, 0x00U,
            0x04U, 0x03U, 0x02U, 0x01U, 0x17U, 0x02U
        };
        uint8_t encoded[sizeof(ack_golden)];
        decoded.message_type = 3U;
        decoded.sequence = 1U;
        decoded.command_id = 2U;
        decoded.payload_length = 8U;
        decoded.payload[0] = 0x34U;
        decoded.payload[1] = 0x12U;
        decoded.payload[2] = 0U;
        decoded.payload[3] = 0U;
        decoded.payload[4] = 0x04U;
        decoded.payload[5] = 0x03U;
        decoded.payload[6] = 0x02U;
        decoded.payload[7] = 0x01U;
        assert(Protocol_EncodeV1(&decoded, encoded, sizeof(encoded)) == sizeof(encoded));
        for (size_t i = 0U; i < sizeof(encoded); ++i)
        {
            assert(encoded[i] == ack_golden[i]);
        }
        decoded.payload_length = 7U;
        assert(Protocol_EncodeV1(&decoded, encoded, sizeof(encoded)) == 0U);
    }

    if ((Protocol_ValidateCommandV1 == NULL) || (Protocol_ParseMotionV1 == NULL))
    {
        (void)fprintf(stderr, "FAIL: v1 command validation/motion decode is not implemented\n");
        return 1;
    }
    {
        Test_MotionV1Command motion;
        decoded.message_type = 1U;
        decoded.command_id = 2U;
        decoded.payload_length = 12U;
        for (size_t i = 0U; i < decoded.payload_length; ++i)
        {
            decoded.payload[i] = 0U;
        }
        assert(Protocol_ValidateCommandV1(&decoded) == 1U);
        assert(Protocol_ParseMotionV1(&decoded, &motion) == 1U);
        assert(motion.vx_mm_s == 0);
        assert(motion.vy_mm_s == 0);
        assert(motion.wz_mrad_s == 0);

        decoded.payload[4] = 1U; /* lateral command is disabled pending wheel proof */
        assert(Protocol_ValidateCommandV1(&decoded) == 0U);
        assert(Protocol_ParseMotionV1(&decoded, &motion) == 0U);
        {
            uint8_t encoded[128U];
            assert(Protocol_EncodeV1(&decoded, encoded, sizeof(encoded)) == 0U);
        }
    }

    (void)puts("PASS: protocol v1 framing validation");
    return 0;
}
