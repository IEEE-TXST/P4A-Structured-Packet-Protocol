/*
 * P4-A Session 2 pin mux: UART0 (raw LPSCI this time, no debug console),
 * the accelerometer's I2C0 pins, the ADC0_SE23 analog pin, and the RGB
 * LED (green on TPM0_CH4 PWM, red/blue plain GPIO), all reused verbatim
 * from P1. Every mux value here was already verified there.
 */
#include "fsl_common.h"
#include "fsl_port.h"
#include "pin_mux.h"

#define PIN1_IDX 1u
#define PIN2_IDX 2u
#define PIN5_IDX 5u
#define PIN24_IDX 24u
#define PIN25_IDX 25u
#define PIN29_IDX 29u
#define PIN30_IDX 30u
#define PIN31_IDX 31u

#define SOPT5_UART0TXSRC_UART_TX 0x00u
#define SOPT5_UART0RXSRC_UART_RX 0x00u

void BOARD_InitPins(void)
{
    CLOCK_EnableClock(kCLOCK_PortA);
    CLOCK_EnableClock(kCLOCK_PortD);
    CLOCK_EnableClock(kCLOCK_PortE);

    /* UART0, driven directly by the raw LPSCI driver in Session 2 (no
       BOARD_InitDebugConsole()/PRINTF in this build). */
    PORT_SetPinMux(PORTA, PIN1_IDX, kPORT_MuxAlt2); /* PTA1 = UART0_RX */
    PORT_SetPinMux(PORTA, PIN2_IDX, kPORT_MuxAlt2); /* PTA2 = UART0_TX */
    SIM->SOPT5 = ((SIM->SOPT5 & (~(SIM_SOPT5_UART0TXSRC_MASK | SIM_SOPT5_UART0RXSRC_MASK))) |
                  SIM_SOPT5_UART0TXSRC(SOPT5_UART0TXSRC_UART_TX) | SIM_SOPT5_UART0RXSRC(SOPT5_UART0RXSRC_UART_RX));

    /* RGB LED: green on TPM0_CH4 PWM, red/blue plain GPIO. Same as P1. */
    PORT_SetPinMux(PORTE, PIN29_IDX, kPORT_MuxAsGpio); /* PTE29 = red LED */
    PORT_SetPinMux(PORTE, PIN31_IDX, kPORT_MuxAlt3);   /* PTE31 = TPM0_CH4 (green LED PWM) */
    PORT_SetPinMux(PORTD, PIN5_IDX, kPORT_MuxAsGpio);  /* PTD5 = blue LED */

    /* ADC0_SE23, same channel P1 and P3 used. */
    PORT_SetPinMux(PORTE, PIN30_IDX, kPORT_PinDisabledOrAnalog); /* PTE30 = ADC0_SE23 */

    /* I2C0 to the on-board FXOS8700CQ accelerometer. */
    PORT_SetPinMux(PORTE, PIN24_IDX, kPORT_MuxAlt5); /* PTE24 = I2C0_SCL */
    PORT_SetPinMux(PORTE, PIN25_IDX, kPORT_MuxAlt5); /* PTE25 = I2C0_SDA */
}
