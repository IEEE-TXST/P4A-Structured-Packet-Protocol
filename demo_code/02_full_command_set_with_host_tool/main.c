/* ==========================================================================
 *  P4A DEMO 2: THE FULL PROTOCOL WITH A HOST TOOL, A STEP-BY-STEP LADDER
 * ==========================================================================
 *
 *  Goal: a Python program on your computer sends COMMANDS to the board
 *  (read the accelerometer, read the ADC, set the LED colour, report the
 *  firmware version). The board carries each command out and sends back a
 *  reply: ACK ("done, here is the result") or NAK ("I could not do that,
 *  here is why").
 *
 *  This is how a PC really talks to GPS modules, modems and countless other
 *  devices: a well defined binary protocol over a serial line.
 *
 *  THE PACKET FORMAT (same as Demo 1)
 *
 *      START(0x7E)  CMD  LEN  PAYLOAD[LEN]  CRC8
 *
 *    The CRC covers CMD, LEN and PAYLOAD (not START).
 *    Replies use the same format. A reply's CMD is 0x80 for ACK, or 0x81
 *    for NAK (and then the payload is one error code).
 *
 *  THE BIG CHANGE FROM DEMO 1: NO PRINTF AT ALL
 *    In Demo 1, a human read the board's text. Now a PROGRAM reads the
 *    board's replies, and it expects clean binary packets. If PRINTF
 *    sneaked even one line of text onto the same serial line, the Python
 *    program would try to read it as a packet and get confused. So this
 *    file drives the UART directly with a lower level driver (LPSCI) and
 *    never uses PRINTF or BOARD_InitDebugConsole(). Do not add a PRINTF
 *    to this file.
 *
 *  This file starts almost empty on purpose. The code for each step is
 *  already here, but turned OFF (commented out). You switch it on one step
 *  at a time, run it on the board, and see what changed.
 *
 *  BEFORE YOU START: SET UP YOUR PROJECT (3 quick steps)
 *
 *    1. Create a new project with the SDK wizard. The P0 manual, Section 9,
 *       Step 1, shows exactly how.
 *    2. Paste this whole file over the contents of your project's main
 *       source file.
 *    3. Replace your project's pin_mux.c with the pin_mux.c that sits next
 *       to this file. It tells the chip which pins are the LED, the button
 *       and so on. Forget it and the program still builds and runs, but
 *       the LED or button does nothing, with no error message at all.
 *
 *  HOW TO USE THIS FILE
 *
 *    1. Read the STEP box. It explains the idea in plain words.
 *    2. Select ALL the grey "//" code lines under it (the whole block).
 *    3. Press  Cmd + /  (Mac)  or  Ctrl + /  (Windows)  to turn them ON.
 *    4. Build and flash.
 *    5. Do the "TRY IT" exercise, then move on to the next STEP.
 *
 *  Do the steps IN ORDER. Each step is one self-contained block, so after
 *  you turn on a step the program always builds and runs with no errors.
 *  Each box has a "NEEDS" line telling you which earlier steps must be on.
 *
 *  THE ONE RULE
 *
 *    Text inside  / * ... * /  boxes is explanation. Leave it alone.
 *    Lines starting with  //  are code that is switched off. Those are the
 *    only lines you ever turn on.
 *
 *  HOW THIS FILE IS LAID OUT
 *
 *    PART A (STEPS 1 to 8, above main): builds the toolbox. You will not
 *    see anything happen on the board in Part A. Each step just needs to
 *    build with no errors.
 *
 *    PART B (STEPS 9 to 10, inside main): starts everything, and then you
 *    can run the Python host tool to talk to your board.
 *
 *  SEEING RESULTS
 *    There is no terminal text in this demo. You see results by running
 *    python/host_tool.py on your computer (see the section at the bottom).
 *    Close any terminal window first. Only one program can use the serial
 *    port at a time.
 * ========================================================================== */


/* --------------------------------------------------------------------------
 *  INCLUDES (already on, nothing to do)
 *
 *  Notice fsl_debug_console.h is NOT here. fsl_lpsci.h is the lower level
 *  UART driver this demo uses instead. The rest are the drivers for the
 *  things the commands control: GPIO and TPM for the LED, ADC, and I2C for
 *  the accelerometer.
 * -------------------------------------------------------------------------- */

#include "board.h"
#include "pin_mux.h"
#include "clock_config.h"
#include "fsl_lpsci.h"
#include "fsl_gpio.h"
#include "fsl_adc16.h"
#include "fsl_i2c.h"
#include "fsl_tpm.h"





/* ==========================================================================
 *  PART A, STEP 1: THE NAMES OF THINGS
 *
 *  CONCEPT
 *    Named constants instead of mystery numbers.
 *
 *    PKT_START, MAX_PAYLOAD      the packet marker and biggest payload
 *
 *    CMD_READ_ACCEL 0x01         the four commands the board understands
 *    CMD_READ_ADC   0x02
 *    CMD_SET_LED    0x03
 *    CMD_GET_VERSION 0x04
 *    CMD_COUNT 4                 how many there are. Used to size the
 *                                command table AND to check a command
 *                                code is valid, so those two can never
 *                                disagree.
 *
 *    RSP_ACK 0x80, RSP_NAK 0x81  the two kinds of reply
 *
 *    ERR_BAD_CRC, ERR_UNKNOWN_CMD, ERR_BAD_PAYLOAD
 *                                the reasons for a NAK
 *
 *    The RECEIVE RING BUFFER. A ring buffer is a small circular queue of
 *    bytes:
 *
 *        s_rxHead   where the next arriving byte is WRITTEN
 *        s_rxTail   where the next byte is READ
 *
 *    The two chase each other round and round the array. When head equals
 *    tail, the ring is empty. Why have it? Bytes arrive from the wire at
 *    their own pace, and the chip must grab each one the instant it
 *    arrives, from an interrupt. But main() processes them whenever it
 *    can. The ring lets the two work at different speeds without losing
 *    bytes. "volatile" because an interrupt changes it behind main()'s
 *    back.
 *
 *  NEEDS: nothing. Safe to flash right away.
 *
 *  TRY IT
 *    Turn the block on and build. Count the commands. If you wanted a
 *    fifth, which lines would you add?
 *
 *  NEXT: go to STEP 2.
 * ========================================================================== */

//#define PKT_START 0x7EU
//#define MAX_PAYLOAD 32U
//
//#define CMD_READ_ACCEL 0x01U
//#define CMD_READ_ADC 0x02U
//#define CMD_SET_LED 0x03U
//#define CMD_GET_VERSION 0x04U
//#define CMD_COUNT 4U
//
//#define RSP_ACK 0x80U
//#define RSP_NAK 0x81U
//
//#define ERR_BAD_CRC 0x01U
//#define ERR_UNKNOWN_CMD 0x02U
//#define ERR_BAD_PAYLOAD 0x03U
//
//#define RX_RING_SIZE 32U
//volatile uint8_t s_rxRing[RX_RING_SIZE];
//volatile uint16_t s_rxHead = 0U;
//volatile uint16_t s_rxTail = 0U;





/* ==========================================================================
 *  PART A, STEP 2: RECEIVING BYTES WITH AN INTERRUPT
 *
 *  CONCEPT
 *    Two functions.
 *
 *    UART0_IRQHandler
 *        The chip runs this the instant a byte arrives (or the receiver
 *        overran). It reads the byte, works out the next slot in the ring,
 *        and stores the byte, but ONLY if that slot is not the tail. If it
 *        would collide with the tail, the ring is full, and we throw the
 *        new byte away rather than wait. An interrupt handler must never
 *        wait: waiting would freeze the whole chip. Dropping the newest
 *        byte is the chosen compromise.
 *
 *    InitUart0Lpsci
 *        Sets up UART0 with the lower-level driver instead of the usual
 *        debug console wrapper. Same "fill defaults, then apply" shape as
 *        every peripheral: 115200 baud (bits per second), transmit and
 *        receive on. Then it switches on the "receive data register full"
 *        interrupt (so the handler above actually runs) and the master
 *        switch for that interrupt in the chip (EnableIRQ).
 *
 *        Fun fact: this chip's UART0 is a different kind of block (LPSCI)
 *        from the other UARTs, with a different driver. The project team
 *        found that out the hard way.
 *
 *  NEEDS: STEP 1 already on. Safe to flash right away.
 *
 *  TRY IT
 *    Turn the block on and build. Find where the head moves forward.
 *    Find the one condition that decides whether a byte is dropped.
 *
 *  NEXT: go to STEP 3.
 * ========================================================================== */

//void UART0_IRQHandler(void)
//{
//    uint32_t flags = LPSCI_GetStatusFlags(UART0);
//
//    if (0U != ((kLPSCI_RxDataRegFullFlag | kLPSCI_RxOverrunFlag) & flags))
//    {
//        uint8_t b = LPSCI_ReadByte(UART0);
//        uint16_t next = (uint16_t)((s_rxHead + 1U) % RX_RING_SIZE);
//
//        if (next != s_rxTail)
//        {
//            s_rxRing[s_rxHead] = b;
//            s_rxHead = next;
//        }
//    }
//}
//
//void InitUart0Lpsci(void)
//{
//    lpsci_config_t config;
//
//    CLOCK_SetLpsci0Clock(0x1U);
//
//    LPSCI_GetDefaultConfig(&config);
//    config.baudRate_Bps = 115200U;
//    config.enableTx = true;
//    config.enableRx = true;
//
//    LPSCI_Init(UART0, &config, CLOCK_GetFreq(kCLOCK_CoreSysClk));
//    LPSCI_EnableInterrupts(UART0, kLPSCI_RxDataRegFullInterruptEnable);
//    EnableIRQ(UART0_IRQn);
//}





/* ==========================================================================
 *  PART A, STEP 3: THE CHECKSUM AND SENDING A REPLY
 *
 *  CONCEPT
 *    Crc8
 *        The same checksum as Demo 1: for each byte, XOR it in, then do 8
 *        rounds of shift-and-maybe-XOR with 0x07. The Python tool has the
 *        identical algorithm. Both must match bit for bit, or every packet
 *        looks damaged. Checked against the standard test value: the
 *        CRC of "123456789" must be 0xF4.
 *
 *    SendPacket(cmd, payload, len)
 *        The reverse of receiving. It builds a complete packet and sends
 *        it, one piece at a time: START, then CMD and LEN, then the payload
 *        (if any), then the CRC. Every command's reply goes through this
 *        one function, so the packet format is defined in a single place.
 *
 *        LPSCI_WriteBlocking sends bytes and waits until they are gone.
 *
 *  NEEDS: STEPS 1 and 2 already on. Safe to flash right away.
 *
 *  TRY IT
 *    Turn the block on and build. In SendPacket, find what is covered by
 *    the CRC. Does it include the START byte?
 *
 *  NEXT: go to STEP 4.
 * ========================================================================== */

//uint8_t Crc8(const uint8_t *data, uint32_t len)
//{
//    uint8_t crc = 0x00U;
//    uint32_t i, b;
//
//    for (i = 0U; i < len; i++)
//    {
//        crc ^= data[i];
//
//        for (b = 0U; b < 8U; b++)
//        {
//            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x07U) : (uint8_t)(crc << 1);
//        }
//    }
//
//    return crc;
//}
//
//void SendPacket(uint8_t cmd, const uint8_t *payload, uint8_t len)
//{
//    uint8_t startByte = PKT_START;
//    uint8_t header[2];
//    uint8_t crcBuf[MAX_PAYLOAD + 2U];
//    uint8_t crc;
//    uint32_t i;
//
//    header[0] = cmd;
//    header[1] = len;
//
//    crcBuf[0] = cmd;
//    crcBuf[1] = len;
//
//    for (i = 0U; i < len; i++)
//    {
//        crcBuf[2U + i] = payload[i];
//    }
//
//    crc = Crc8(crcBuf, 2U + len);
//
//    LPSCI_WriteBlocking(UART0, &startByte, 1U);
//    LPSCI_WriteBlocking(UART0, header, 2U);
//
//    if (len > 0U)
//    {
//        LPSCI_WriteBlocking(UART0, payload, len);
//    }
//
//    LPSCI_WriteBlocking(UART0, &crc, 1U);
//}





/* ==========================================================================
 *  PART A, STEP 4: THE ACCELEROMETER (REUSED FROM P1 DEMO 4)
 *
 *  CONCEPT
 *    Nothing new here. This is P1 Demo 4 and P1 Demo 7 in a small package.
 *    Read those boxes if any of this is unfamiliar. In short:
 *
 *      AccelWriteReg / AccelReadRegs   talk to the chip's numbered
 *                                      "mailboxes" over I2C
 *      InitAccelerometer               find the chip on one of four
 *                                      possible addresses, put it in
 *                                      standby, set +/- 4 g, switch it on
 *      ReadAccelMg                     read X, Y, Z and convert to
 *                                      milli-g
 *
 *    If the chip is not found, g_accelAddr stays 0 and ReadAccelMg returns
 *    zeros, so a missing chip does not crash the protocol.
 *
 *  NEEDS: STEPS 1 to 3 already on. Safe to flash right away.
 *
 *  TRY IT
 *    Turn the block on and build.
 *
 *  NEXT: go to STEP 5.
 * ========================================================================== */

//uint8_t g_accelAddr = 0U;
//i2c_master_transfer_t g_accelXfer;
//
//bool AccelWriteReg(uint8_t reg, uint8_t value)
//{
//    uint8_t buf[1];
//
//    buf[0] = value;
//
//    g_accelXfer.slaveAddress = g_accelAddr;
//    g_accelXfer.direction = kI2C_Write;
//    g_accelXfer.subaddress = reg;
//    g_accelXfer.subaddressSize = 1U;
//    g_accelXfer.data = buf;
//    g_accelXfer.dataSize = 1U;
//    g_accelXfer.flags = kI2C_TransferDefaultFlag;
//
//    return I2C_MasterTransferBlocking(I2C0, &g_accelXfer) == kStatus_Success;
//}
//
//bool AccelReadRegs(uint8_t reg, uint8_t *dst, uint32_t count)
//{
//    g_accelXfer.slaveAddress = g_accelAddr;
//    g_accelXfer.direction = kI2C_Read;
//    g_accelXfer.subaddress = reg;
//    g_accelXfer.subaddressSize = 1U;
//    g_accelXfer.data = dst;
//    g_accelXfer.dataSize = count;
//    g_accelXfer.flags = kI2C_TransferDefaultFlag;
//
//    return I2C_MasterTransferBlocking(I2C0, &g_accelXfer) == kStatus_Success;
//}
//
//void InitAccelerometer(void)
//{
//    static const uint8_t kAccelAddresses[] = {0x1CU, 0x1DU, 0x1EU, 0x1FU};
//    i2c_master_config_t masterConfig;
//    uint32_t i;
//
//    I2C_MasterGetDefaultConfig(&masterConfig);
//    masterConfig.baudRate_Bps = 100000U;
//    I2C_MasterInit(I2C0, &masterConfig, CLOCK_GetFreq(I2C0_CLK_SRC));
//
//    for (i = 0U; i < sizeof(kAccelAddresses); i++)
//    {
//        uint8_t whoAmI = 0U;
//
//        g_accelAddr = kAccelAddresses[i];
//
//        if (AccelReadRegs(0x0DU, &whoAmI, 1U) && (whoAmI == 0xC7U))
//        {
//            break;
//        }
//
//        g_accelAddr = 0U;
//    }
//
//    if (g_accelAddr != 0U)
//    {
//        AccelWriteReg(0x2AU, 0x00U);
//        AccelWriteReg(0x0EU, 0x01U);
//        AccelWriteReg(0x2AU, 0x0DU);
//    }
//}
//
//void ReadAccelMg(int16_t *xMg, int16_t *yMg, int16_t *zMg)
//{
//    uint8_t raw[6];
//    int16_t xRaw, yRaw, zRaw;
//
//    if ((g_accelAddr == 0U) || !AccelReadRegs(0x01U, raw, 6U))
//    {
//        *xMg = 0;
//        *yMg = 0;
//        *zMg = 0;
//        return;
//    }
//
//    xRaw = (int16_t)((uint16_t)(raw[0] << 8) | raw[1]) / 4;
//    yRaw = (int16_t)((uint16_t)(raw[2] << 8) | raw[3]) / 4;
//    zRaw = (int16_t)((uint16_t)(raw[4] << 8) | raw[5]) / 4;
//
//    *xMg = (int16_t)((int32_t)xRaw * 488 / 1000);
//    *yMg = (int16_t)((int32_t)yRaw * 488 / 1000);
//    *zMg = (int16_t)((int32_t)zRaw * 488 / 1000);
//}





/* ==========================================================================
 *  PART A, STEP 5: THE ADC (REUSED FROM P1 DEMO 3)
 *
 *  CONCEPT
 *    Nothing new. P1 Demo 3 in a small package. InitAdc sets the ADC up.
 *    ReadAdcCounts triggers one conversion on channel 23 (pin PTE30), waits
 *    for it to finish, and returns the raw reading (0 to 4095).
 *
 *  NEEDS: STEPS 1 to 4 already on. Safe to flash right away.
 *
 *  TRY IT
 *    Turn the block on and build.
 *
 *  NEXT: go to STEP 6.
 * ========================================================================== */

//void InitAdc(void)
//{
//    adc16_config_t adcConfig;
//
//    ADC16_GetDefaultConfig(&adcConfig);
//    adcConfig.referenceVoltageSource = kADC16_ReferenceVoltageSourceValt;
//    ADC16_Init(ADC0, &adcConfig);
//    ADC16_SetHardwareAverage(ADC0, kADC16_HardwareAverageDisabled);
//}
//
//uint16_t ReadAdcCounts(void)
//{
//    adc16_channel_config_t channelConfig;
//
//    channelConfig.channelNumber = 23U;
//    channelConfig.enableInterruptOnConversionCompleted = false;
//
//    ADC16_SetChannelConfig(ADC0, 0U, &channelConfig);
//
//    while (0U == (kADC16_ChannelConversionDoneFlag & ADC16_GetChannelStatusFlags(ADC0, 0U)))
//    {
//    }
//
//    return ADC16_GetChannelConversionValue(ADC0, 0U);
//}





/* ==========================================================================
 *  PART A, STEP 6: THE RGB LED (REUSED FROM P1 DEMO 2)
 *
 *  CONCEPT
 *    InitRgbLed sets red and blue up as plain on/off pins, and green as the
 *    PWM output from P1 Demo 2 (timer TPM0, channel 4), starting at 0%.
 *
 *    SetRgbColor(r, g, b) takes three values from 0 to 255:
 *      red and blue: ON if the value is 128 or more, otherwise OFF
 *      green:        real brightness, scaled from 0 to 255 into 0 to 100%
 *                    PWM duty, using the disable, update, re-enable
 *                    sequence from P1 Demo 2
 *
 *    A known limit, openly stated: red and blue could ALSO use PWM and
 *    give true colour mixing. But the exact pin settings for their timer
 *    channels could not be confirmed against any working SDK example, so
 *    this project does not guess unverified values. It settles for
 *    correct but coarser colours.
 *
 *  NEEDS: STEPS 1 to 5 already on. Safe to flash right away.
 *
 *  TRY IT
 *    Turn the block on and build.
 *
 *  NEXT: go to STEP 7.
 * ========================================================================== */

//#define BOARD_TPM_CHANNEL 4U
//
//void InitRgbLed(void)
//{
//    gpio_pin_config_t ledConfig;
//    tpm_config_t tpmInfo;
//    tpm_chnl_pwm_signal_param_t tpmParam;
//
//    ledConfig.pinDirection = kGPIO_DigitalOutput;
//    ledConfig.outputLogic = 1U;
//
//    GPIO_PinInit(BOARD_LED_RED_GPIO, BOARD_LED_RED_GPIO_PIN, &ledConfig);
//    GPIO_PinInit(BOARD_LED_BLUE_GPIO, BOARD_LED_BLUE_GPIO_PIN, &ledConfig);
//
//    tpmParam.chnlNumber = (tpm_chnl_t)BOARD_TPM_CHANNEL;
//    tpmParam.level = kTPM_LowTrue;
//    tpmParam.dutyCyclePercent = 0U;
//
//    CLOCK_SetTpmClock(1U);
//    TPM_GetDefaultConfig(&tpmInfo);
//    TPM_Init(TPM0, &tpmInfo);
//    TPM_SetupPwm(TPM0, &tpmParam, 1U, kTPM_CenterAlignedPwm, 24000U, CLOCK_GetFreq(kCLOCK_PllFllSelClk));
//    TPM_StartTimer(TPM0, kTPM_SystemClock);
//}
//
//void SetRgbColor(uint8_t r, uint8_t g, uint8_t b)
//{
//    GPIO_WritePinOutput(BOARD_LED_RED_GPIO, BOARD_LED_RED_GPIO_PIN, (r >= 128U) ? 0U : 1U);
//    GPIO_WritePinOutput(BOARD_LED_BLUE_GPIO, BOARD_LED_BLUE_GPIO_PIN, (b >= 128U) ? 0U : 1U);
//
//    TPM_UpdateChnlEdgeLevelSelect(TPM0, (tpm_chnl_t)BOARD_TPM_CHANNEL, 0U);
//    TPM_UpdatePwmDutycycle(TPM0, (tpm_chnl_t)BOARD_TPM_CHANNEL, kTPM_CenterAlignedPwm, (uint8_t)(((uint32_t)g * 100U) / 255U));
//    TPM_UpdateChnlEdgeLevelSelect(TPM0, (tpm_chnl_t)BOARD_TPM_CHANNEL, kTPM_LowTrue);
//}





/* ==========================================================================
 *  PART A, STEP 7: THE FOUR COMMAND HANDLERS AND THE TABLE
 *
 *  CONCEPT
 *    One small function per command. Each has the same shape:
 *
 *        void CmdSomething(const uint8_t *payload, uint8_t len)
 *
 *    It does its work and replies with SendPacket.
 *
 *    CmdReadAccel   reads X, Y, Z and replies ACK with 6 bytes. Each
 *                   number is 16 bits, split into two bytes, HIGH BYTE
 *                   FIRST. That is called "big-endian", and is a
 *                   common convention in binary protocols. The Python tool
 *                   must put the bytes back together in the same order.
 *
 *    CmdReadAdc     reads the ADC and replies ACK with 2 bytes (big-endian).
 *
 *    CmdSetLed      expects a 3 byte payload (red, green, blue). If fewer
 *                   than 3 bytes arrive, it replies NAK with
 *                   ERR_BAD_PAYLOAD. This is the only command that
 *                   validates its own input. Checking that a command's
 *                   SHAPE is right, and not just that its checksum is
 *                   right, is good practice. Otherwise it would read
 *                   bytes that were never sent.
 *
 *    CmdGetVersion  replies ACK with the text "P4A-1.0". A cheap way for the
 *                   host to confirm it is talking to the right firmware.
 *
 *    The "(void)payload;" lines tell the compiler "I know I am not using
 *    this on purpose", which silences a warning. All four need the SAME
 *    shape so they fit in one table.
 *
 *    THE COMMAND TABLE g_commandHandlers is an array of function names,
 *    in command-code order. To run command number n, look up entry n-1 and
 *    call it. No long chain of "if command is 1... else if command is 2...".
 *    Adding a fifth command later means three small edits: a #define, a
 *    handler function, and one table entry.
 *
 *  NEEDS: STEPS 1 to 6 already on. Safe to flash right away.
 *
 *  TRY IT
 *    Turn the block on and build. Find where "big-endian" splitting
 *    happens for the accelerometer. Which operation extracts the high
 *    byte? (>> 8)
 *
 *  NEXT: go to STEP 8.
 * ========================================================================== */

//void CmdReadAccel(const uint8_t *payload, uint8_t len)
//{
//    int16_t x, y, z;
//    uint8_t resp[6];
//
//    (void)payload;
//    (void)len;
//
//    ReadAccelMg(&x, &y, &z);
//
//    resp[0] = (uint8_t)((uint16_t)x >> 8);
//    resp[1] = (uint8_t)x;
//    resp[2] = (uint8_t)((uint16_t)y >> 8);
//    resp[3] = (uint8_t)y;
//    resp[4] = (uint8_t)((uint16_t)z >> 8);
//    resp[5] = (uint8_t)z;
//
//    SendPacket(RSP_ACK, resp, 6U);
//}
//
//void CmdReadAdc(const uint8_t *payload, uint8_t len)
//{
//    uint16_t counts;
//    uint8_t resp[2];
//
//    (void)payload;
//    (void)len;
//
//    counts = ReadAdcCounts();
//
//    resp[0] = (uint8_t)(counts >> 8);
//    resp[1] = (uint8_t)counts;
//
//    SendPacket(RSP_ACK, resp, 2U);
//}
//
//void CmdSetLed(const uint8_t *payload, uint8_t len)
//{
//    if (len < 3U)
//    {
//        uint8_t err = ERR_BAD_PAYLOAD;
//
//        SendPacket(RSP_NAK, &err, 1U);
//        return;
//    }
//
//    SetRgbColor(payload[0], payload[1], payload[2]);
//
//    SendPacket(RSP_ACK, payload, 0U);
//}
//
//void CmdGetVersion(const uint8_t *payload, uint8_t len)
//{
//    static const uint8_t version[] = {'P', '4', 'A', '-', '1', '.', '0'};
//
//    (void)payload;
//    (void)len;
//
//    SendPacket(RSP_ACK, version, (uint8_t)sizeof(version));
//}
//
//typedef void (*command_handler_t)(const uint8_t *payload, uint8_t len);
//
//const command_handler_t g_commandHandlers[CMD_COUNT] = {
//    CmdReadAccel,
//    CmdReadAdc,
//    CmdSetLed,
//    CmdGetVersion,
//};





/* ==========================================================================
 *  PART A, STEP 8: THE PROTOCOL STATE MACHINE
 *
 *  CONCEPT
 *    The same four-state machine you built in Demo 1. Read its boxes if
 *    this is unfamiliar. One difference: the DISPATCHING stage now does
 *    real work.
 *
 *    ProtoValidateAndDispatch runs when a full packet has arrived:
 *
 *      1. Recompute the CRC. If it does not match what arrived, reply NAK
 *         with ERR_BAD_CRC and stop.
 *      2. Check the command code is between 1 and CMD_COUNT. If not, reply
 *         NAK with ERR_UNKNOWN_CMD and stop.
 *      3. Otherwise call the matching handler from the table.
 *
 *    The CRC is checked BEFORE the command code on purpose. If the checksum
 *    says the packet is damaged, the command byte might be damaged too, so
 *    do not trust it.
 *
 *    ProtoFeedByte is identical to Demo 1's, except that at the end of a
 *    packet it calls ProtoValidateAndDispatch instead of just printing.
 *
 *  NEEDS: STEPS 1 to 7 already on. Safe to flash right away.
 *
 *  TRY IT
 *    Turn the block on and build. That completes the toolbox. Part B starts
 *    it.
 *
 *  NEXT: go to STEP 9 inside main().
 * ========================================================================== */

//typedef enum
//{
//    kProto_Idle,
//    kProto_Receiving,
//    kProto_Validating,
//    kProto_Dispatching
//} proto_state_t;
//
//typedef enum
//{
//    kField_Cmd,
//    kField_Len,
//    kField_Payload,
//    kField_Crc
//} proto_field_t;
//
//proto_state_t s_state = kProto_Idle;
//proto_field_t s_field;
//uint8_t s_cmd;
//uint8_t s_len;
//uint8_t s_payload[MAX_PAYLOAD];
//uint8_t s_payloadCount;
//uint8_t s_crcReceived;
//
//void ProtoValidateAndDispatch(void)
//{
//    uint8_t crcBuf[MAX_PAYLOAD + 2U];
//    uint8_t crcComputed;
//    uint32_t i;
//
//    crcBuf[0] = s_cmd;
//    crcBuf[1] = s_len;
//
//    for (i = 0U; i < s_len; i++)
//    {
//        crcBuf[2U + i] = s_payload[i];
//    }
//
//    crcComputed = Crc8(crcBuf, 2U + s_len);
//
//    if (crcComputed != s_crcReceived)
//    {
//        uint8_t err = ERR_BAD_CRC;
//
//        SendPacket(RSP_NAK, &err, 1U);
//        return;
//    }
//
//    if ((s_cmd < CMD_READ_ACCEL) || (s_cmd > CMD_COUNT))
//    {
//        uint8_t err = ERR_UNKNOWN_CMD;
//
//        SendPacket(RSP_NAK, &err, 1U);
//        return;
//    }
//
//    g_commandHandlers[s_cmd - 1U](s_payload, s_len);
//}
//
//void ProtoFeedByte(uint8_t b)
//{
//    if (s_state == kProto_Idle)
//    {
//        if (b == PKT_START)
//        {
//            s_state = kProto_Receiving;
//            s_field = kField_Cmd;
//        }
//
//        return;
//    }
//
//    if (s_state == kProto_Receiving)
//    {
//        switch (s_field)
//        {
//            case kField_Cmd:
//                s_cmd = b;
//                s_field = kField_Len;
//                break;
//
//            case kField_Len:
//                s_len = (b > MAX_PAYLOAD) ? MAX_PAYLOAD : b;
//                s_payloadCount = 0U;
//                s_field = (s_len > 0U) ? kField_Payload : kField_Crc;
//                break;
//
//            case kField_Payload:
//                s_payload[s_payloadCount++] = b;
//
//                if (s_payloadCount >= s_len)
//                {
//                    s_field = kField_Crc;
//                }
//                break;
//
//            case kField_Crc:
//                s_crcReceived = b;
//                s_state = kProto_Validating;
//                break;
//        }
//    }
//
//    if (s_state == kProto_Validating)
//    {
//        s_state = kProto_Dispatching;
//
//        ProtoValidateAndDispatch();
//
//        s_state = kProto_Idle;
//    }
//}





int main(void)
{

    /* ======================================================================
     *  PART B, STEP 9: START THE BOARD AND ALL ITS PARTS
     *
     *  CONCEPT
     *    Two board setup calls: pins and clock. NO BOARD_InitDebugConsole().
     *    Then the four Init functions from Part A: the UART (with its
     *    receive interrupt), the LED, the ADC and the accelerometer.
     *
     *    After this block, the board is ready to receive packets. But
     *    nothing reads them out of the ring buffer yet, that is STEP 10.
     *
     *  NEEDS: STEPS 1 to 8 all on. Safe to flash right away.
     *
     *  TRY IT
     *    Turn the block on and flash. Nothing visible happens. No text,
     *    no LED. That is correct.
     *
     *  NEXT: go to STEP 10.
     * ==================================================================== */

    //BOARD_InitPins();
    //BOARD_BootClockRUN();
    //
    //InitUart0Lpsci();
    //InitRgbLed();
    //InitAdc();
    //InitAccelerometer();





    /* ======================================================================
     *  PART B, STEP 10: EMPTY THE RING BUFFER AND RUN THE PARSER
     *
     *  CONCEPT
     *    The outer loop never ends. The inner "while" pulls bytes out of the
     *    ring while the tail has not caught up to the head, feeding each to
     *    the state machine and moving the tail forward (wrapping with %).
     *    When the ring is empty, the inner loop ends and the outer one
     *    immediately checks again. It never stands still waiting. In Demo
     *    1, GETCHAR() would freeze the program until a byte came.
     *
     *    The interrupt fills the ring the instant bytes arrive. main()
     *    empties it at its own pace. The same "interrupt fills,
     *    main() drains" pattern from earlier projects, now applied to a
     *    stream of bytes.
     *
     *  NEEDS: STEPS 1 to 9 all on. Safe to flash right away.
     *
     *  TRY IT
     *    Turn the block on and flash. The board is now listening. Do the
     *    host tool test below.
     *
     *  NEXT: go to the section below.
     * ==================================================================== */

    //for (;;)
    //{
    //    while (s_rxTail != s_rxHead)
    //    {
    //        uint8_t b = s_rxRing[s_rxTail];
    //
    //        s_rxTail = (uint16_t)((s_rxTail + 1U) % RX_RING_SIZE);
    //
    //        ProtoFeedByte(b);
    //    }
    //}

}





/* ==========================================================================
 *  TALK TO YOUR BOARD WITH THE HOST TOOL
 *
 *  1. Close any terminal window (only one program can use the port).
 *  2. Install the serial library once:   pip3 install pyserial
 *  3. In the python/ folder next to this file, run:
 *
 *         python3 host_tool.py /dev/tty.usbmodemXXXX
 *
 *     (Replace with your board's port name. A project leader can tell you
 *     what it is.)
 *
 *  The tool sends all four commands in order and prints each reply:
 *     1. the version
 *     2. the ADC reading
 *     3. the accelerometer reading
 *     4. an LED command with red 255, green 128, blue 16
 *
 *  What you should see: four ACK replies with readable results, and the
 *  LED changes colour. If a command does not get an answer, the tool
 *  retries up to 3 times before giving up. That retry is what makes the
 *  protocol reliable: neither side assumes anything arrived. The receiver
 *  always says so, and the sender always acts on that.
 *
 *
 *  EXERCISES
 *
 *  1. Change the version. In CmdGetVersion (STEP 7), change the text to
 *     your own, such as "TEAM-7". Keep the length the same or update the
 *     size. Run the host tool. Does it show the new version?
 *
 *  2. Change the LED colour. Open host_tool.py, find the SET_LED call, and
 *     change the three numbers. Remember how this board maps them: red and
 *     blue are only ON when the number is 128 or more. Green is true
 *     brightness. What happens with (0, 50, 0)? With (200, 0, 200)?
 *
 *  3. Break the checksum. In host_tool.py, deliberately corrupt the CRC of
 *     one packet. What reply comes back, and with which error code? How
 *     many times does the tool retry?
 *
 *  4. Send an unknown command. In host_tool.py, send command 0x09. The
 *     board should NAK with the "unknown command" error. Trace which line
 *     in ProtoValidateAndDispatch sent it.
 *
 *  5. Send a SET_LED with a short payload. Send only 2 bytes instead of 3.
 *     What happens, and which function caught it?
 *
 *  6. Add a fifth command: ECHO. It should reply ACK with the same
 *     payload it received. You need three small edits:
 *       a. STEP 1: add  #define CMD_ECHO 0x05U  and change CMD_COUNT to 5U
 *       b. STEP 7: add a handler that calls SendPacket(RSP_ACK, payload,
 *          len), and add its name as the 5th entry in the table
 *       c. host_tool.py: add a call that sends command 5 with some text
 *     The dispatch code in STEP 8 needs NO change. That is the benefit of
 *     the table.
 *
 *  7. Challenge: add a counter command that replies with how many packets
 *     the board has handled so far.
 *
 *  WHERE TO GO NEXT
 *    P4B: make the board show up as a real USB device (a gamepad), by
 *    building on a working USB example instead of starting from nothing.
 * ========================================================================== */
