# P4-A: Setup and Walkthrough

*Part of the P4-A manual split. See `P4A_1_Start_Here.md` for the full file list and how to use this manual.*

**How this project works now: the code files guide you.** Each demo in `demo_code/` (01, then 02) is a step-by-step file with the explanation written inside it; the sections below are background and a fallback if you get stuck. You still design the packet format on the whiteboard first (Session 1), then use the demo to check and build on your understanding.

**Setup, once:** create one new project via MCUXpresso's SDK wizard (P0 manual, Section 9, Step 1): device `MKL26Z128VLH4`, board files = **Default board files**, project type = **C Project**, SDK Debug Console = **UART**. For each demo, (1) paste its `main.c` over your project's main source file, (2) for demo 02 only, replace your project's `pin_mux.c` with the one from that demo's folder (demo 01 only uses the serial pins, so keep the wizard's own; if you skip this for demo 02 the program builds and runs but the LED and sensors do nothing), and (3) follow the steps inside the file. **Demo 02 uses no `PRINTF`**; see its header for why.

---

## 5. The Four Commands

| CMD | Name | Request payload | ACK response payload |
|---|---|---|---|
| `0x01` | READ_ACCEL | none | 6 bytes: X, Y, Z as signed 16-bit big-endian milli-g (same conversion as P1) |
| `0x02` | READ_ADC | none | 2 bytes: raw ADC counts, unsigned 16-bit big-endian |
| `0x03` | SET_LED | 3 bytes: R, G, B (0 to 255 each) | none (empty payload; the ACK itself is the confirmation) |
| `0x04` | GET_VERSION | none | ASCII firmware version string, no null terminator (length comes from LEN) |

NAK payload is always 1 byte: `0x01` (bad CRC), `0x02` (unknown command), or `0x03` (bad payload, currently only used when `SET_LED` doesn't receive exactly 3 payload bytes).

## 6. Why UART0 Needs a Different Driver Here Than P1 Used

P1's UART interrupt example (`driver_examples/uart/interrupt`) used UART1 and the plain `fsl_uart.c` driver. This project needs UART0 specifically, because that's the only UART physically routed through OpenSDA to a USB virtual COM port (Section 3.3 of the P0 manual); a Python script on a laptop can't reach UART1 without extra external hardware.

But UART0 on this chip isn't a "true" UART peripheral, it's an LPSCI (Low Power Serial Communication Interface) block, which the SDK exposes through a different driver, `fsl_lpsci.c`/`.h`, with `LPSCI_`-prefixed functions instead of `UART_`-prefixed ones. `board.h`'s own `BOARD_DEBUG_UART_TYPE` macro (`DEBUG_CONSOLE_DEVICE_TYPE_LPSCI`) confirms this, and `driver_examples/lpsci/interrupt_rb_transfer` is a verified, working example driving UART0 directly with this exact driver.

**This is also why Session 2 drops `BOARD_InitDebugConsole()`/`PRINTF` entirely.** `PRINTF` and `BOARD_InitDebugConsole()` already own UART0 as "the debug console," configured through `fsl_debug_console.c`'s own internal state. Session 1 uses that ownership deliberately, since a human is just watching text scroll by.

But the moment a real host tool needs to parse this board's replies programmatically, any stray debug text on the same TX line would corrupt every response it's trying to read. So `demo_code/02_full_command_set_with_host_tool/main.c` initializes UART0 itself, directly, with `LPSCI_Init()`, and never touches the debug console API at all. Nothing goes out on that wire except protocol bytes.

## 7. Session 1 (WS8, Nov 5): Protocol Design and the State Machine

Whiteboard first: as a group, design your own packet format (a start byte, at minimum a command and a length so the receiver knows where the message ends, and some form of integrity check) before looking at Section 4's reference design. There's no single correct format; what matters is that your firmware and your own Python test script agree on it exactly.

Then implement the receive state machine in C, following the same 4-state model P4-A's spec calls for: **IDLE** (waiting for the start byte), **RECEIVING** (collecting the command, length, and payload bytes, tracked by an internal sub-state so you always know which field is next), **VALIDATING** (checking the CRC once a full packet has arrived), and **DISPATCHING** (acting on a valid packet). `demo_code/01_protocol_state_machine/main.c`'s `ProtoFeedByte()` implements exactly this, called once per byte.

**Test it** by writing a short Python script (not the full host tool yet, just enough to send a few hand-built packets) and reading GETCHAR-driven, PRINTF'd output on the board showing the parsed command ID and payload. This stage still uses `BOARD_InitDebugConsole()` and blocking `GETCHAR()` reads, which is fine here (Section 6 explains why that changes in Session 2).

**Session 1 deliverable check:** the state machine parses packets correctly, command ID and payload are extracted correctly, and the debug UART shows the parsed fields for a handful of test packets you send by hand.

## 8. CRC-8, Computed and Cross-Checked, Not Assumed

`Crc8()` (identical in `demo_code/01_protocol_state_machine/main.c`, `demo_code/02_full_command_set_with_host_tool/main.c`, and `python/host_tool.py`) implements the standard bit-by-bit CRC-8 (polynomial `0x07`, corresponding to `x^8 + x^2 + x + 1`, initial value `0x00`, most-significant-bit first, no input or output reflection):

```c
static uint8_t Crc8(const uint8_t *data, uint32_t len)
{
    uint8_t crc = 0x00U;
    for (uint32_t i = 0; i < len; i++)
    {
        crc ^= data[i];
        for (uint32_t b = 0; b < 8; b++)
        {
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x07U) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}
```

**This was verified three separate ways before being trusted:** compiled and run natively (not cross-compiled) on a handful of test vectors, reimplemented independently in Python and checked against the same vectors, and both checked against the published CRC-8/SMBUS reference test value, computing the CRC of the ASCII string `"123456789"` should give exactly `0xF4`, and it does, in every implementation. This matters more than it might seem: a CRC mismatch between firmware and host tool doesn't look like an obvious bug, it looks like every single packet silently failing validation, which is a much harder starting point to debug from than a build error.

## 9. Command Dispatch

```c
typedef void (*command_handler_t)(const uint8_t *payload, uint8_t len);

static const command_handler_t g_commandHandlers[CMD_COUNT] = {
    CmdReadAccel,  /* index 0 -> CMD_READ_ACCEL   (0x01) */
    CmdReadAdc,    /* index 1 -> CMD_READ_ADC     (0x02) */
    CmdSetLed,     /* index 2 -> CMD_SET_LED      (0x03) */
    CmdGetVersion, /* index 3 -> CMD_GET_VERSION  (0x04) */
};
```

Dispatching a validated command is then `g_commandHandlers[s_cmd - 1U](s_payload, s_len)`, one array lookup and one indirect call, with no growing chain of `if`/`else if` comparisons no matter how many commands the table eventually holds. Adding a fifth command later means writing one more handler function and adding one more array entry, nothing else in the dispatch logic changes. Each handler is responsible for sending its own response (`SendPacket(RSP_ACK, ...)` with whatever payload that command's reply format requires), since the payload shape is different for every command.

## 10. ACK, NAK, and Retransmission

`ProtoValidateAndDispatch()` in `demo_code/02_full_command_set_with_host_tool/main.c` is the firmware side: CRC failure sends `RSP_NAK` with `ERR_BAD_CRC`; an out-of-range command ID sends `RSP_NAK` with `ERR_UNKNOWN_CMD`; otherwise the dispatch table handles it and that handler sends `RSP_ACK` with whatever response payload applies.

`send_command()` in `python/host_tool.py` is the host side: it sends a packet, waits for a response, and if that response is a NAK, is malformed, or never arrives within the timeout, it retries, up to `MAX_RETRIES` (3) times, before giving up and reporting failure to the caller. This is the actual mechanism that makes the protocol reliable over a link that can drop or corrupt bytes: neither side has to assume the other received anything correctly; the receiving side always says so explicitly, and the sending side always acts on that.

## 11. Running the Host Tool

```bash
pip3 install pyserial   # once
python3 demo_code/02_full_command_set_with_host_tool/python/host_tool.py /dev/tty.usbmodemXXXX
```

It sends all four commands in sequence (version, ADC, accelerometer, then a `SET_LED` example with R=255, G=128, B=16) and prints each response. **The packet-building and CRC logic here was unit-tested standalone**, confirming `build_packet()` produces byte-for-byte the same output the firmware's `Crc8()` would validate correctly, without needing a real board connected. Running it against actual hardware, including the retry-on-NAK path (which needs a real, occasionally imperfect link to exercise naturally), still needs a leader's bench test before WS8.

## 12. Full RGB Color Mixing: A Documented Open Question

`CMD_SET_LED` in this reference only gives you true PWM brightness control on the green channel (reusing P1's exact TPM0_CH4 setup); red and blue are simple on/off, thresholded at the midpoint of each byte. This isn't a shortcut taken for simplicity alone.

The pin signal tables in the installed SDK confirm all three LED colors are actually wired to TPM0 channels: red on PTE29 is TPM0_CH2, blue on PTD5 is TPM0_CH5, in addition to green on PTE31 being TPM0_CH4 (already verified and used throughout this series). So true 3-channel PWM color mixing is genuinely possible on this hardware.

What couldn't be verified, in the installed `SDK_2_2_0_FRDM-KL26Z` tree, is the exact `PORT_MuxAlt` value needed to route PTE29 and PTD5 to their TPM functions; no example anywhere in this SDK configures either pin that way (every example that touches these two pins uses them as plain GPIO).

Guessing the ALT number and being wrong wouldn't necessarily crash anything, it would just silently fail to produce a PWM signal, which is a much harder kind of bug for a group to diagnose than a clean compile error, so this manual doesn't guess.

**If your group wants true 3-channel color mixing as an enhancement:** the two verified ways to find the correct ALT value are MCUXpresso IDE's Config Tools pin GUI (which has this data even though it's not present as readable text in this SDK download) or the KL26 Sub-Family Reference Manual's signal multiplexing table. Confirm the value works on a real board before trusting it; treat it the same way this manual has treated every other unverified hardware detail across the series.

---

**Next:** `P4A_4_Reference.md` for code structure, sample output, debugging, and the glossary.

---
*IEEE Texas State University Student Branch. Connect. Build. Inspire.*
