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

#define RX_RING_SIZE 32U
static volatile uint8_t s_rxRing[RX_RING_SIZE];
static volatile uint16_t s_rxHead = 0U;
static volatile uint16_t s_rxTail = 0U;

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
static void SetRgbColor(uint8_t r, uint8_t g, uint8_t b)
{
    GPIO_WritePinOutput(BOARD_LED_RED_GPIO, BOARD_LED_RED_GPIO_PIN, (r >= 128U) ? 0U : 1U);
    GPIO_WritePinOutput(BOARD_LED_BLUE_GPIO, BOARD_LED_BLUE_GPIO_PIN, (b >= 128U) ? 0U : 1U);

    TPM_UpdateChnlEdgeLevelSelect(TPM0, (tpm_chnl_t)BOARD_TPM_CHANNEL, 0U);
    TPM_UpdatePwmDutycycle(TPM0, (tpm_chnl_t)BOARD_TPM_CHANNEL, kTPM_CenterAlignedPwm, (uint8_t)(((uint32_t)g * 100U) / 255U));
    TPM_UpdateChnlEdgeLevelSelect(TPM0, (tpm_chnl_t)BOARD_TPM_CHANNEL, kTPM_LowTrue);
}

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

static void CmdGetVersion(const uint8_t *payload, uint8_t len)
{
    static const uint8_t version[] = {'P', '4', 'A', '-', '1', '.', '0'};
    (void)payload;
    (void)len;
    SendPacket(RSP_ACK, version, (uint8_t)sizeof(version));
}

typedef void (*command_handler_t)(const uint8_t *payload, uint8_t len);
static const command_handler_t g_commandHandlers[CMD_COUNT] = {
    CmdReadAccel,  /* index 0 -> CMD_READ_ACCEL   (0x01) */
    CmdReadAdc,    /* index 1 -> CMD_READ_ADC     (0x02) */
    CmdSetLed,     /* index 2 -> CMD_SET_LED      (0x03) */
    CmdGetVersion, /* index 3 -> CMD_GET_VERSION  (0x04) */
};

/* ---------------- Protocol state machine (same 4 states as Session 1;
   DISPATCHING now calls a real handler instead of just printing). ---------------- */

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

    InitUart0Lpsci();
    InitRgbLed();
    InitAdc();
    InitAccelerometer();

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
