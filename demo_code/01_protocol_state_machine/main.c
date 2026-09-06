/*
 * P4-A Session 1 reference: the packet framing and the receive state
 * machine, tested by hand with a simple Python script that sends a few
 * raw packets and lets you watch this firmware print what it parsed.
 *
 * This stage deliberately still uses BOARD_InitDebugConsole()/PRINTF and
 * blocking GETCHAR() reads, which is fine here because nothing yet needs
 * to parse this board's replies programmatically; a human is just reading
 * the terminal. Session 2 drops both in favor of the raw LPSCI driver,
 * because the real Python host tool needs a clean binary stream on this
 * board's TX line with no debug text mixed in. See the manual, Section 6,
 * for the full reasoning.
 *
 * Packet format: START(0x7E) CMD LEN PAYLOAD[LEN] CRC8
 * CRC8 covers CMD, LEN, and PAYLOAD only, not START.
 *
 * Reference only. Design the framing and try the state machine yourself
 * first; open this only if stuck.
 */
#include "board.h"
#include "pin_mux.h"
#include "clock_config.h"
#include "fsl_debug_console.h"

#define PKT_START 0x7EU
#define MAX_PAYLOAD 32U

typedef enum
{
    kProto_Idle,
    kProto_Receiving,
    kProto_Validating,
    kProto_Dispatching
} proto_state_t;

typedef enum
{
    kField_Cmd,
    kField_Len,
    kField_Payload,
    kField_Crc
} proto_field_t;

static proto_state_t s_state = kProto_Idle;
static proto_field_t s_field;
static uint8_t s_cmd;
static uint8_t s_len;
static uint8_t s_payload[MAX_PAYLOAD];
static uint8_t s_payloadCount;
static uint8_t s_crcReceived;

/* Same CRC-8 (poly 0x07, init 0x00, no reflection) used in Session 2.
   Cross-checked against a native C build and a matching Python
   implementation on shared test vectors, including the standard
   CRC-8/SMBUS check value for "123456789" (0xF4); see the manual,
   Section 8. */
static uint8_t Crc8(const uint8_t *data, uint32_t len)
{
    uint8_t crc = 0x00U;
    uint32_t i, b;
    for (i = 0U; i < len; i++)
    {
        crc ^= data[i];
        for (b = 0U; b < 8U; b++)
        {
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x07U) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

static void PrintParsedPacket(void)
{
    uint8_t computedCrc[MAX_PAYLOAD + 2U];
    uint8_t crcCheck;
    uint32_t i;

    computedCrc[0] = s_cmd;
    computedCrc[1] = s_len;
    for (i = 0U; i < s_len; i++)
    {
        computedCrc[2U + i] = s_payload[i];
    }
    crcCheck = Crc8(computedCrc, 2U + s_len);

    PRINTF("parsed packet: cmd=0x%02X len=%u payload=[", s_cmd, s_len);
    for (i = 0U; i < s_len; i++)
    {
        PRINTF("%02X ", s_payload[i]);
    }
    PRINTF("] crc_received=0x%02X crc_computed=0x%02X -> %s\r\n", s_crcReceived, crcCheck,
           (s_crcReceived == crcCheck) ? "OK" : "MISMATCH");
}

static void ProtoFeedByte(uint8_t b)
{
    if (s_state == kProto_Idle)
    {
        if (b == PKT_START)
        {
            s_state = kProto_Receiving;
            s_field = kField_Cmd;
        }
        return; /* any other byte while idle is just noise between packets */
    }

    if (s_state == kProto_Receiving)
    {
        switch (s_field)
        {
            case kField_Cmd:
                s_cmd = b;
                s_field = kField_Len;
                break;
            case kField_Len:
                s_len = (b > MAX_PAYLOAD) ? MAX_PAYLOAD : b; /* clamp, don't overrun s_payload */
                s_payloadCount = 0U;
                s_field = (s_len > 0U) ? kField_Payload : kField_Crc;
                break;
            case kField_Payload:
                s_payload[s_payloadCount++] = b;
                if (s_payloadCount >= s_len)
                {
                    s_field = kField_Crc;
                }
                break;
            case kField_Crc:
                s_crcReceived = b;
                s_state = kProto_Validating;
                break;
        }
    }

    if (s_state == kProto_Validating)
    {
        /* Session 1 stops here: print what was parsed. Session 2 adds a
           real DISPATCHING state that calls a command handler and replies
           with ACK or NAK instead of just printing. */
        s_state = kProto_Dispatching;
        PrintParsedPacket();
        s_state = kProto_Idle;
    }
}

int main(void)
{
    BOARD_InitPins();
    BOARD_BootClockRUN();
    BOARD_InitDebugConsole();

    PRINTF("\r\n=== P4-A Session 1 reference: protocol state machine ===\r\n");
    PRINTF("Send raw packets (START 0x7E, CMD, LEN, PAYLOAD, CRC8) from a Python\r\n");
    PRINTF("script and watch them get parsed here.\r\n\r\n");

    for (;;)
    {
        uint8_t b = (uint8_t)GETCHAR();
        ProtoFeedByte(b);
    }
}
