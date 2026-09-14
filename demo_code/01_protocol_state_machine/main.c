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

/*
 * WHAT: Receives a byte-oriented binary packet protocol over UART, one byte
 * at a time, and prints what it parsed once a full packet arrives with its
 * checksum verified.
 *
 * HOW: A small state machine (ProtoFeedByte) is fed one byte at a time,
 * moving through Idle -> Receiving -> Validating as bytes for START, CMD,
 * LEN, PAYLOAD, and CRC arrive in order. Once a full packet is assembled,
 * its CRC-8 checksum is recomputed and compared against the one that was
 * received.
 *
 * WHY: Unlike PRINTF's plain text, a real communication protocol needs an
 * unambiguous way to know where one message ends and the next begins, and
 * a way to detect corruption. A fixed START byte marks the beginning of
 * every packet, a LEN field says exactly how many payload bytes to expect,
 * and a CRC-8 checksum catches bit errors introduced by noise on the wire.
 * Feeding the parser one byte at a time (rather than trying to read a
 * whole packet at once) is deliberate: UART delivers bytes one at a time
 * in real hardware, so the parser has to be able to make progress with
 * however many bytes have arrived so far, which is exactly what a state
 * machine is good at.
 */
#include "board.h"
#include "pin_mux.h"
#include "clock_config.h"
#include "fsl_debug_console.h"

#define PKT_START 0x7EU
#define MAX_PAYLOAD 32U

/*
 * WHAT: The parser's overall stage.
 * WHY: Idle means "waiting for a new packet to begin"; Receiving means
 * "currently collecting a packet's bytes"; Validating and Dispatching exist
 * as separate, explicit stages (rather than just validating inline) so
 * Session 2 has an obvious place to add real command dispatch and an
 * ACK/NAK reply without restructuring this state machine.
 */
typedef enum
{
    kProto_Idle,
    kProto_Receiving,
    kProto_Validating,
    kProto_Dispatching
} proto_state_t;

/*
 * WHAT: Which specific field of the packet is currently being collected,
 * used only while s_state == kProto_Receiving.
 * WHY: A packet has multiple fields of different, and in the payload's
 * case variable, length; this second enum tracks progress within the
 * Receiving state, since "receiving" alone doesn't say which field's byte
 * just arrived.
 */
typedef enum
{
    kField_Cmd,
    kField_Len,
    kField_Payload,
    kField_Crc
} proto_field_t;

/*
 * WHAT: All of the state machine's working data, held as file-scope
 * statics rather than local variables.
 * WHY: A byte-at-a-time state machine like this one is called repeatedly
 * (once per incoming byte, from main()'s loop) and must remember where it
 * left off between calls; static/file-scope storage is what makes that
 * possible, since local variables would reset on every call.
 */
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
/*
 * WHAT: Computes an 8-bit checksum over `len` bytes starting at `data`.
 * HOW: A standard bit-at-a-time CRC-8 implementation: XOR each input byte
 * into the running checksum, then shift left 8 times, XORing in the
 * polynomial (0x07) whenever the bit shifted out was a 1.
 * WHY: A checksum lets the receiver detect a corrupted packet (one or more
 * bits flipped by electrical noise); CRC-8 was chosen over a simpler sum
 * because it catches far more real-world error patterns (like swapped
 * adjacent bytes) that a plain additive checksum would miss. This exact
 * algorithm was deliberately cross-checked three independent ways (this C
 * code, a separate native build, and Python) against the CRC-8/SMBUS
 * standard's own published test vector, so all three implementations are
 * guaranteed to agree, not just "probably compatible".
 */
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

/*
 * WHAT: Prints the just-received packet's contents and whether its CRC
 * checks out.
 * HOW: Rebuilds the exact same byte sequence (CMD, LEN, PAYLOAD) the
 * sender's CRC would have covered, recomputes Crc8 over it, and compares
 * the result against s_crcReceived (the CRC byte that actually arrived on
 * the wire).
 * WHY: Recomputing the CRC independently, rather than trusting the sender,
 * is the entire point of including a CRC in the protocol: a mismatch here
 * means the packet was corrupted in transit (or the sender itself has a
 * bug), and this dashboard-style print makes that visible to a human
 * watching the terminal during Session 1's manual testing.
 */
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

/*
 * WHAT: The heart of the parser: advances the state machine by exactly one
 * incoming byte.
 * HOW: While Idle, any byte that isn't the START marker is silently
 * ignored (treated as noise between packets); seeing START moves to
 * Receiving. While Receiving, s_field says which field this byte belongs
 * to, and each case advances s_field once its field is complete (LEN
 * decides whether there's a payload to collect at all, skipping straight
 * to CRC if LEN is 0). Once the CRC byte arrives, the state moves to
 * Validating, which immediately prints the result and resets back to Idle
 * for the next packet.
 * WHY: Clamping s_len to MAX_PAYLOAD (`s_len = (b > MAX_PAYLOAD) ?
 * MAX_PAYLOAD : b`) is a deliberate safety check: without it, a corrupted
 * or malicious LEN byte claiming more bytes than s_payload can hold would
 * let payload bytes overwrite memory past the end of the array, corrupting
 * other variables. This one line is what prevents that. The Idle state's
 * "any other byte is just noise" behavior is what makes the parser
 * self-recovering: if a packet gets corrupted or the parser starts
 * mid-stream, garbage bytes are simply skipped until a real START byte
 * appears, rather than the parser getting permanently stuck.
 */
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

    /*
     * WHAT: Reads one byte at a time, forever, feeding each one to the
     * state machine.
     * HOW: GETCHAR() blocks until a byte arrives on UART; each byte
     * immediately goes to ProtoFeedByte, which does all the real work.
     * WHY: This is the simplest possible way to drive a byte-at-a-time
     * parser: one blocking read, one dispatch call, repeat forever. Session
     * 2 replaces GETCHAR()/PRINTF with the raw LPSCI driver specifically
     * because a real host tool needs the UART's bytes to be exclusively
     * protocol data, with no debug console text mixed in; that constraint
     * doesn't apply yet in this manually-tested Session 1 version.
     */
    for (;;)
    {
        uint8_t b = (uint8_t)GETCHAR();
        ProtoFeedByte(b);
    }
}
