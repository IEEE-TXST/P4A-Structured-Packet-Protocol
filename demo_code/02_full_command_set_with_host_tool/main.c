/*
 * P4-A Session 2 reference: the full packet protocol, all four commands,
 * ACK/NAK, and a clean binary stream on UART0 for python/host_tool.py to
 * talk to. No PRINTF, no BOARD_InitDebugConsole(): this build drives
 * UART0 directly with the raw LPSCI driver (Section 6 of the manual
 * explains why), so nothing but protocol bytes ever goes out on this
 * board's TX line.
 *
 * Packet format: START(0x7E) CMD LEN PAYLOAD[LEN] CRC8
 * CRC8 (poly 0x07, init 0x00, no reflection) covers CMD, LEN, PAYLOAD.
 * Responses: RSP_ACK (0x80) or RSP_NAK (0x81, payload = 1 error byte).
 *
 * Reference only. Get Session 1's state machine working and understood
 * first; open this only if stuck on CRC, dispatch, ACK/NAK, or the raw
 * LPSCI driver specifically.
 */

/*
 * WHAT: A complete request/response protocol over UART0: a Python host
 * (python/host_tool.py) sends a command packet, this firmware executes it
 * (reading the accelerometer or ADC, setting the RGB LED, or reporting a
 * version string) and replies with either an ACK carrying a result, or a
 * NAK carrying an error code.
 *
 * HOW: Builds directly on Session 1's byte-at-a-time state machine, adding
 * a real DISPATCHING stage that looks up a command handler and calls it,
 * plus a UART receive interrupt feeding a ring buffer instead of blocking
 * GETCHAR() reads. Each of the four commands is backed by peripheral code
 * adapted from P1 (accelerometer over I2C, ADC read, RGB LED via GPIO +
 * PWM).
 *
 * WHY: This is what Session 1's protocol design was actually for: a real
 * host computer controlling and querying the board over a well-defined
 * binary protocol, the same basic idea behind how a PC talks to a GPS
 * module, a modem, or countless other embedded devices. Switching from
 * PRINTF/GETCHAR to the raw LPSCI driver and an interrupt-fed ring buffer
 * matters because the debug console's PRINTF would inject human-readable
 * text into the same byte stream the Python tool is trying to parse as
 * binary protocol data; this build's UART carries protocol bytes only.
 */
#include "board.h"
#include "pin_mux.h"
#include "clock_config.h"
#include "fsl_lpsci.h"
#include "fsl_gpio.h"
#include "fsl_adc16.h"
#include "fsl_i2c.h"
#include "fsl_tpm.h"

#define PKT_START 0x7EU
#define MAX_PAYLOAD 32U

/*
 * WHAT: The four supported command codes, and how many there are.
 * WHY: Named constants instead of bare numbers make ProtoValidateAndDispatch
 * and g_commandHandlers below readable, and CMD_COUNT lets the dispatch
 * table's size and the valid-command bounds check both derive from one
 * definition instead of independently hardcoded numbers that could drift
 * out of sync.
 */
#define CMD_READ_ACCEL 0x01U
#define CMD_READ_ADC 0x02U
#define CMD_SET_LED 0x03U
#define CMD_GET_VERSION 0x04U
#define CMD_COUNT 4U

#define RSP_ACK 0x80U
#define RSP_NAK 0x81U

#define ERR_BAD_CRC 0x01U
#define ERR_UNKNOWN_CMD 0x02U
#define ERR_BAD_PAYLOAD 0x03U

/* ---------------- UART0 (raw LPSCI), RX ring buffer ---------------- */

/*
 * WHAT: A circular buffer that holds incoming UART bytes until main()'s
 * loop gets around to processing them.
 * HOW: s_rxHead is where the next received byte will be written (advanced
 * by the interrupt handler); s_rxTail is where the next byte will be read
 * from (advanced by main()'s loop). The buffer is "empty" when head equals
 * tail, and wraps around using modulo RX_RING_SIZE.
 * WHY: A ring buffer decouples receiving bytes (which must happen the
 * instant hardware has one ready, hence from an interrupt) from processing
 * them (which main() does at its own pace); without one, a byte arriving
 * while main() is busy elsewhere would simply be lost.
 */
#define RX_RING_SIZE 32U
static volatile uint8_t s_rxRing[RX_RING_SIZE];
static volatile uint16_t s_rxHead = 0U;
static volatile uint16_t s_rxTail = 0U;

/*
 * WHAT: Fires whenever UART0 has a new received byte (or has detected an
 * overrun).
 * HOW: Reads the byte out of the UART's data register, computes where it
 * would go next in the ring buffer, and only actually stores it if that
 * wouldn't make the buffer collide with the tail (i.e. the buffer isn't
 * already full).
 * WHY: "drop the byte rather than block the ISR" (see the inline comment
 * below) is a deliberate design choice: an interrupt handler must never
 * wait or block, since it would freeze the whole system while blocked; if
 * the ring buffer is full because main() has fallen behind, the only safe
 * options are to drop the new byte or overwrite an old unread one, and
 * dropping the newest byte here is the one chosen.
 */
void UART0_IRQHandler(void)
{
    uint32_t flags = LPSCI_GetStatusFlags(UART0);
    if (0U != ((kLPSCI_RxDataRegFullFlag | kLPSCI_RxOverrunFlag) & flags))
    {
        uint8_t b = LPSCI_ReadByte(UART0);
        uint16_t next = (uint16_t)((s_rxHead + 1U) % RX_RING_SIZE);
        if (next != s_rxTail) /* ring full: drop the byte rather than block the ISR */
        {
            s_rxRing[s_rxHead] = b;
            s_rxHead = next;
        }
    }
}

/*
 * WHAT: Configures UART0 using the raw LPSCI driver, receive-interrupt
 * driven, instead of the SDK's usual debug-console wrapper.
 * HOW: Same GetDefaultConfig-then-Init pattern as every peripheral in this
 * series, but calling LPSCI_Init directly rather than
 * BOARD_InitDebugConsole(), and explicitly enabling the receive-data-full
 * interrupt so UART0_IRQHandler above actually gets called per byte.
 * WHY: This chip's UART0 is an LPSCI (Low Power Serial Communication
 * Interface) peripheral, a different hardware block and driver than the
 * fsl_uart.c UART1 used in P0/P1's PRINTF console; this project discovered
 * that distinction the hard way (documented in the P4-A manual) when the
 * standard debug-console setup didn't apply directly to this pin.
 */
static void InitUart0Lpsci(void)
{
    lpsci_config_t config;

    CLOCK_SetLpsci0Clock(0x1U);
    LPSCI_GetDefaultConfig(&config);
    config.baudRate_Bps = 115200U;
    config.enableTx = true;
    config.enableRx = true;
    LPSCI_Init(UART0, &config, CLOCK_GetFreq(kCLOCK_CoreSysClk));
    LPSCI_EnableInterrupts(UART0, kLPSCI_RxDataRegFullInterruptEnable);
    EnableIRQ(UART0_IRQn);
}

/* ---------------- CRC-8 (poly 0x07, init 0x00), verified against a
   native C build and a matching Python implementation, both agreeing on
   the standard CRC-8/SMBUS check value for "123456789" (0xF4). See the
   manual, Section 8. ---------------- */

/* Identical to Session 1's Crc8; see that file for the full explanation. */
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
 * WHAT: Builds and transmits a complete packet: START, CMD, LEN, PAYLOAD,
 * CRC8.
 * HOW: Assembles the CRC-covered portion (CMD, LEN, PAYLOAD) into a
 * scratch buffer to compute the checksum, then writes each part of the
 * packet to UART0 in order using blocking writes.
 * WHY: This is the firmware's half of the same framing Session 1's parser
 * expects to receive, used here in the opposite direction: every command
 * handler below calls this to send its ACK/NAK response, so the exact
 * same packet format is used for both firmware-to-host and (implicitly,
 * via the state machine) host-to-firmware traffic.
 */
static void SendPacket(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    uint8_t startByte = PKT_START;
    uint8_t header[2];
    uint8_t crcBuf[MAX_PAYLOAD + 2U];
    uint8_t crc;
    uint32_t i;

    header[0] = cmd;
    header[1] = len;
    crcBuf[0] = cmd;
    crcBuf[1] = len;
    for (i = 0U; i < len; i++)
    {
        crcBuf[2U + i] = payload[i];
    }
    crc = Crc8(crcBuf, 2U + len);

    LPSCI_WriteBlocking(UART0, &startByte, 1U);
    LPSCI_WriteBlocking(UART0, header, 2U);
    if (len > 0U)
    {
        LPSCI_WriteBlocking(UART0, payload, len);
    }
    LPSCI_WriteBlocking(UART0, &crc, 1U);
}

/* ---------------- Command handlers, reusing P1's verified peripheral
   setup for the accelerometer, ADC, and RGB LED. ---------------- */

#define BOARD_TPM_CHANNEL 4U

static uint8_t g_accelAddr = 0U;
static i2c_master_transfer_t g_accelXfer;

/*
 * WHAT / HOW / WHY: Identical in shape and purpose to P1's dashboard
 * AccelWriteReg/AccelReadRegs/InitAccelerometer/ReadAccelMg: build an I2C
 * transfer to read or write one accelerometer register, probe for the
 * chip's address, configure it (standby -> range -> active), then read and
 * convert X/Y/Z into milli-g. Reused here, adapted to this file's own
 * static variables, rather than re-explaining the I2C/register mechanics
 * already covered in detail in P1's own reference files.
 */
static bool AccelWriteReg(uint8_t reg, uint8_t value)
{
    uint8_t buf[1];
    buf[0] = value;
    g_accelXfer.slaveAddress = g_accelAddr;
    g_accelXfer.direction = kI2C_Write;
    g_accelXfer.subaddress = reg;
    g_accelXfer.subaddressSize = 1U;
    g_accelXfer.data = buf;
    g_accelXfer.dataSize = 1U;
    g_accelXfer.flags = kI2C_TransferDefaultFlag;
    return I2C_MasterTransferBlocking(I2C0, &g_accelXfer) == kStatus_Success;
}

static bool AccelReadRegs(uint8_t reg, uint8_t *dst, uint32_t count)
{
    g_accelXfer.slaveAddress = g_accelAddr;
    g_accelXfer.direction = kI2C_Read;
    g_accelXfer.subaddress = reg;
    g_accelXfer.subaddressSize = 1U;
    g_accelXfer.data = dst;
    g_accelXfer.dataSize = count;
    g_accelXfer.flags = kI2C_TransferDefaultFlag;
    return I2C_MasterTransferBlocking(I2C0, &g_accelXfer) == kStatus_Success;
}

static void InitAccelerometer(void)
{
    static const uint8_t kAccelAddresses[] = {0x1CU, 0x1DU, 0x1EU, 0x1FU};
    i2c_master_config_t masterConfig;
    uint32_t i;

    I2C_MasterGetDefaultConfig(&masterConfig);
    masterConfig.baudRate_Bps = 100000U;
    I2C_MasterInit(I2C0, &masterConfig, CLOCK_GetFreq(I2C0_CLK_SRC));

    for (i = 0U; i < sizeof(kAccelAddresses); i++)
    {
        uint8_t whoAmI = 0U;
        g_accelAddr = kAccelAddresses[i];
        if (AccelReadRegs(0x0DU, &whoAmI, 1U) && (whoAmI == 0xC7U))
        {
            break;
        }
        g_accelAddr = 0U;
    }
    if (g_accelAddr != 0U)
    {
        AccelWriteReg(0x2AU, 0x00U); /* standby */
        AccelWriteReg(0x0EU, 0x01U); /* +/-4g, 0.488 mg/LSB */
        AccelWriteReg(0x2AU, 0x0DU); /* 200 Hz active */
    }
}

static void ReadAccelMg(int16_t *xMg, int16_t *yMg, int16_t *zMg)
{
    uint8_t raw[6];
    int16_t xRaw, yRaw, zRaw;

    if ((g_accelAddr == 0U) || !AccelReadRegs(0x01U, raw, 6U))
    {
        *xMg = 0;
        *yMg = 0;
        *zMg = 0;
        return;
    }
    xRaw = (int16_t)((uint16_t)(raw[0] << 8) | raw[1]) / 4;
    yRaw = (int16_t)((uint16_t)(raw[2] << 8) | raw[3]) / 4;
    zRaw = (int16_t)((uint16_t)(raw[4] << 8) | raw[5]) / 4;
    *xMg = (int16_t)((int32_t)xRaw * 488 / 1000);
    *yMg = (int16_t)((int32_t)yRaw * 488 / 1000);
    *zMg = (int16_t)((int32_t)zRaw * 488 / 1000);
}

/* Same ADC0_SE23 software-triggered polling read as P1/P3's ADC demos. */
static void InitAdc(void)
{
    adc16_config_t adcConfig;
    ADC16_GetDefaultConfig(&adcConfig);
    adcConfig.referenceVoltageSource = kADC16_ReferenceVoltageSourceValt;
    ADC16_Init(ADC0, &adcConfig);
    ADC16_SetHardwareAverage(ADC0, kADC16_HardwareAverageDisabled);
}

static uint16_t ReadAdcCounts(void)
{
    adc16_channel_config_t channelConfig;
    channelConfig.channelNumber = 23U; /* PTE30, ADC0_SE23, same channel P1/P3 used */
    channelConfig.enableInterruptOnConversionCompleted = false;
    ADC16_SetChannelConfig(ADC0, 0U, &channelConfig);
    while (0U == (kADC16_ChannelConversionDoneFlag & ADC16_GetChannelStatusFlags(ADC0, 0U)))
    {
    }
    return ADC16_GetChannelConversionValue(ADC0, 0U);
}

/*
 * WHAT: Sets up the red and blue LEDs as plain GPIO outputs, and the green
 * LED as TPM0-channel-4 PWM, all initially off.
 * WHY: Reuses P1's exact TPM setup for green (real PWM brightness); red and
 * blue stay simple GPIO on/off rather than PWM, for the reason explained in
 * the block comment above SetRgbColor below.
 */
static void InitRgbLed(void)
{
    gpio_pin_config_t ledConfig;
    tpm_config_t tpmInfo;
    tpm_chnl_pwm_signal_param_t tpmParam;

    ledConfig.pinDirection = kGPIO_DigitalOutput;
    ledConfig.outputLogic = 1U; /* off, active-low */
    GPIO_PinInit(BOARD_LED_RED_GPIO, BOARD_LED_RED_GPIO_PIN, &ledConfig);
    GPIO_PinInit(BOARD_LED_BLUE_GPIO, BOARD_LED_BLUE_GPIO_PIN, &ledConfig);

    tpmParam.chnlNumber = (tpm_chnl_t)BOARD_TPM_CHANNEL;
    tpmParam.level = kTPM_LowTrue;
    tpmParam.dutyCyclePercent = 0U;
    CLOCK_SetTpmClock(1U);
    TPM_GetDefaultConfig(&tpmInfo);
    TPM_Init(TPM0, &tpmInfo);
    TPM_SetupPwm(TPM0, &tpmParam, 1U, kTPM_CenterAlignedPwm, 24000U, CLOCK_GetFreq(kCLOCK_PllFllSelClk));
    TPM_StartTimer(TPM0, kTPM_SystemClock);
}

/*
 * Red and blue are simple on/off GPIO here, thresholded at the midpoint
 * of each byte; only green gets real PWM brightness, reusing P1's exact
 * TPM0_CH4 setup. The pin table shows PTE29 and PTD5 also have TPM0
 * channels (CH2 and CH5) that could give true 3-channel color mixing,
 * but their exact PORT mux ALT values could not be verified against any
 * working example in the installed SDK, so this project doesn't guess
 * them. See the manual, Section 12, for the full explanation and what a
 * leader would need to check before attempting true 3-channel PWM here.
 */
/*
 * WHAT: Applies a requested RGB color (each channel 0-255) to the LEDs as
 * best this hardware setup allows.
 * HOW: Red and blue are simply turned fully on or fully off, based on
 * whether their byte is at least 128 (roughly "more on than off"); green
 * alone gets its PWM duty cycle updated proportionally (scaled from 0-255
 * down to a 0-100 percent range), using the same disable-update-enable
 * sequence as P1's PWM demo to avoid a mid-cycle glitch.
 * WHY: This function's accuracy is intentionally limited, and documented as
 * such rather than silently pretended away: true 3-channel PWM color
 * mixing is possible on this board's hardware, but this project couldn't
 * verify the exact pin-mux settings needed for the other two channels
 * against any working SDK example, so it settled for a correct, working,
 * if visually coarser, on/off-plus-one-PWM-channel design instead of
 * guessing unverified register values.
 */
static void SetRgbColor(uint8_t r, uint8_t g, uint8_t b)
{
    GPIO_WritePinOutput(BOARD_LED_RED_GPIO, BOARD_LED_RED_GPIO_PIN, (r >= 128U) ? 0U : 1U);
    GPIO_WritePinOutput(BOARD_LED_BLUE_GPIO, BOARD_LED_BLUE_GPIO_PIN, (b >= 128U) ? 0U : 1U);

    TPM_UpdateChnlEdgeLevelSelect(TPM0, (tpm_chnl_t)BOARD_TPM_CHANNEL, 0U);
    TPM_UpdatePwmDutycycle(TPM0, (tpm_chnl_t)BOARD_TPM_CHANNEL, kTPM_CenterAlignedPwm, (uint8_t)(((uint32_t)g * 100U) / 255U));
    TPM_UpdateChnlEdgeLevelSelect(TPM0, (tpm_chnl_t)BOARD_TPM_CHANNEL, kTPM_LowTrue);
}

/*
 * WHAT: The four command implementations, each matching the
 * command_handler_t signature so they can sit in one dispatch table below.
 * HOW: Each reads whatever payload it needs (if any), does its peripheral
 * work, and calls SendPacket to reply; CmdReadAccel and CmdReadAdc pack
 * their multi-byte results big-endian (most significant byte first) by
 * hand, a common convention for binary protocols so both ends agree on
 * byte order without needing to negotiate it.
 * WHY: (void)payload / (void)len in the two commands that ignore their
 * input silences "unused parameter" compiler warnings while keeping the
 * function signature identical across all four handlers, which is what
 * lets them share one function-pointer table type.
 */
static void CmdReadAccel(const uint8_t *payload, uint8_t len)
{
    int16_t x, y, z;
    uint8_t resp[6];
    (void)payload;
    (void)len;

    ReadAccelMg(&x, &y, &z);
    resp[0] = (uint8_t)((uint16_t)x >> 8);
    resp[1] = (uint8_t)x;
    resp[2] = (uint8_t)((uint16_t)y >> 8);
    resp[3] = (uint8_t)y;
    resp[4] = (uint8_t)((uint16_t)z >> 8);
    resp[5] = (uint8_t)z;
    SendPacket(RSP_ACK, resp, 6U);
}

static void CmdReadAdc(const uint8_t *payload, uint8_t len)
{
    uint16_t counts;
    uint8_t resp[2];
    (void)payload;
    (void)len;

    counts = ReadAdcCounts();
    resp[0] = (uint8_t)(counts >> 8);
    resp[1] = (uint8_t)counts;
    SendPacket(RSP_ACK, resp, 2U);
}

/*
 * WHAT: Sets the RGB LED from a 3-byte payload (R, G, B), or NAKs if the
 * payload is too short.
 * WHY: This is the one command with real input validation to demonstrate:
 * a caller that sends fewer than 3 payload bytes gets ERR_BAD_PAYLOAD back
 * instead of the firmware reading past the end of a too-short payload or
 * silently using garbage values, an example of validating a command's
 * payload shape, not just its CRC, before acting on it.
 */
static void CmdSetLed(const uint8_t *payload, uint8_t len)
{
    if (len < 3U)
    {
        uint8_t err = ERR_BAD_PAYLOAD;
        SendPacket(RSP_NAK, &err, 1U);
        return;
    }
    SetRgbColor(payload[0], payload[1], payload[2]);
    SendPacket(RSP_ACK, payload, 0U);
}

/*
 * WHAT: Replies with a fixed ASCII version string, ignoring any payload.
 * WHY: A GET_VERSION command is a common, simple way for a host tool to
 * confirm it's actually talking to the expected firmware (and which
 * version of it) before trusting any other response; useful during
 * development and for python/host_tool.py's own sanity checks.
 */
static void CmdGetVersion(const uint8_t *payload, uint8_t len)
{
    static const uint8_t version[] = {'P', '4', 'A', '-', '1', '.', '0'};
    (void)payload;
    (void)len;
    SendPacket(RSP_ACK, version, (uint8_t)sizeof(version));
}

/*
 * WHAT: Maps each command code to its handler function.
 * HOW: A plain array of function pointers, indexed by (command code - 1)
 * since command codes start at 1, not 0.
 * WHY: A dispatch table like this avoids a long if/else-if or switch chain
 * in ProtoValidateAndDispatch below; adding a fifth command later means
 * adding one CMD_ define, one handler function, and one table entry,
 * without touching the dispatch logic itself.
 */
typedef void (*command_handler_t)(const uint8_t *payload, uint8_t len);
static const command_handler_t g_commandHandlers[CMD_COUNT] = {
    CmdReadAccel,  /* index 0 -> CMD_READ_ACCEL   (0x01) */
    CmdReadAdc,    /* index 1 -> CMD_READ_ADC     (0x02) */
    CmdSetLed,     /* index 2 -> CMD_SET_LED      (0x03) */
    CmdGetVersion, /* index 3 -> CMD_GET_VERSION  (0x04) */
};

/* ---------------- Protocol state machine (same 4 states as Session 1;
   DISPATCHING now calls a real handler instead of just printing). ---------------- */

/* Identical states/fields to Session 1; see that file for the full
   explanation of why the enums are split this way. */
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

/*
 * WHAT: Session 2's real DISPATCHING logic: verifies the CRC, verifies the
 * command code is known, then calls the matching handler, or sends the
 * appropriate NAK if either check fails.
 * HOW: Same CRC recomputation as Session 1's PrintParsedPacket, but instead
 * of just printing OK/MISMATCH, a mismatch now sends an actual NAK packet
 * with ERR_BAD_CRC. An out-of-range command code sends ERR_UNKNOWN_CMD. A
 * command that passes both checks is dispatched through g_commandHandlers.
 * WHY: This function is the direct answer to Session 1's placeholder
 * comment ("Session 2 adds a real DISPATCHING state..."): checking CRC
 * before even looking at the command code is deliberate ordering, there's
 * no point trusting a command byte that might itself be corrupted if the
 * checksum already says the packet is bad.
 */
static void ProtoValidateAndDispatch(void)
{
    uint8_t crcBuf[MAX_PAYLOAD + 2U];
    uint8_t crcComputed;
    uint32_t i;

    crcBuf[0] = s_cmd;
    crcBuf[1] = s_len;
    for (i = 0U; i < s_len; i++)
    {
        crcBuf[2U + i] = s_payload[i];
    }
    crcComputed = Crc8(crcBuf, 2U + s_len);

    if (crcComputed != s_crcReceived)
    {
        uint8_t err = ERR_BAD_CRC;
        SendPacket(RSP_NAK, &err, 1U);
        return;
    }
    if ((s_cmd < CMD_READ_ACCEL) || (s_cmd > CMD_COUNT))
    {
        uint8_t err = ERR_UNKNOWN_CMD;
        SendPacket(RSP_NAK, &err, 1U);
        return;
    }
    g_commandHandlers[s_cmd - 1U](s_payload, s_len);
}

/* Identical byte-by-byte parsing to Session 1's ProtoFeedByte, except the
   Validating stage now calls ProtoValidateAndDispatch (above) instead of
   PrintParsedPacket. See Session 1's file for the full field-by-field
   explanation. */
static void ProtoFeedByte(uint8_t b)
{
    if (s_state == kProto_Idle)
    {
        if (b == PKT_START)
        {
            s_state = kProto_Receiving;
            s_field = kField_Cmd;
        }
        return;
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
                s_len = (b > MAX_PAYLOAD) ? MAX_PAYLOAD : b;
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
        s_state = kProto_Dispatching;
        ProtoValidateAndDispatch();
        s_state = kProto_Idle;
    }
}

int main(void)
{
    BOARD_InitPins();
    BOARD_BootClockRUN();

    /*
     * WHAT: Brings up UART0 and every peripheral a command handler might
     * need, with no debug console at all.
     * WHY: Notice there's no BOARD_InitDebugConsole() call here, unlike
     * every earlier project: this build's only UART traffic is the binary
     * protocol itself, so there's deliberately no PRINTF-capable console
     * to accidentally mix human-readable text into it.
     */
    InitUart0Lpsci();
    InitRgbLed();
    InitAdc();
    InitAccelerometer();

    /*
     * WHAT: Drains the ring buffer and feeds every byte in it to the
     * protocol parser, forever.
     * HOW: The inner while loop keeps consuming bytes as long as
     * s_rxTail != s_rxHead (there's unread data); when the ring buffer is
     * empty, the inner loop simply exits and the outer for(;;) immediately
     * re-checks, so this is a tight polling loop on the ring buffer's
     * indices, not a blocking wait.
     * WHY: Unlike Session 1's blocking GETCHAR(), this design never stalls
     * waiting for a byte: UART0_IRQHandler is what actually captures bytes
     * the instant they arrive, and main() just processes whatever has
     * already been captured, as fast as it can. This is the same
     * interrupt-fills-a-buffer, main-drains-it pattern used throughout
     * this series, applied here to a byte stream instead of a single flag.
     */
    for (;;)
    {
        while (s_rxTail != s_rxHead)
        {
            uint8_t b = s_rxRing[s_rxTail];
            s_rxTail = (uint16_t)((s_rxTail + 1U) % RX_RING_SIZE);
            ProtoFeedByte(b);
        }
    }
}
