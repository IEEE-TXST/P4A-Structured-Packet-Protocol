# TXST IEEE Student Branch: FRDM-KL26Z Project Series
## Capstone Manual, P4-A: Structured Packet Protocol and Diagnostic Shell

**Document status:** DRAFT v0.1, for project-leader review and bench testing before member use
**Track:** Embedded Systems | **Difficulty:** Medium | **Sessions:** 1 (WS8, Nov 5, 2026), plus independent build before the Nov 19 demo
**Groups:** 2 groups of 3, working independently
**Companion documents:** P0's manual (`P0_Board_Orientation_and_Toolchain_Setup/`, start at `P0_1_Start_Here.md`) through `P3_Project_Manual.md` (read all four first), *TXST IEEE FRDM-KL26Z Project Specification*
**Hardware:** FRDM-KL26Z only
**Demo code:** see `demo_code/` in this project's folder

---

## How to Use This Manual

Same rule as every prior manual: a reference, not required reading. Design the packet format and try the parser yourself first; open this only when stuck.

Project leaders: bench-test both `demo_code/01_protocol_state_machine/` and `demo_code/02_full_command_set_with_host_tool/` (with `python/host_tool.py`) end to end on a real board before WS8. This project's two halves, firmware and host tool, have to agree byte-for-byte on framing and CRC; a mismatch here doesn't look like a crash, it looks like "nothing happens" or "everything NAKs," which is a frustrating thing for a group to debug without ever having seen the correct behavior once.

**A note on accuracy:** the CRC-8 algorithm in this manual was verified three independent ways, a native C build, the firmware's own C implementation, and the Python host tool's implementation, all checked against each other on shared test vectors, including the standard CRC-8/SMBUS reference check value. Section 20 has the full trail. This project also surfaces one genuine, unresolved hardware question (full 3-channel RGB PWM); Section 12 states plainly what's verified and what isn't, rather than guessing.

---

## 0. Why This Session Exists

Every project before this one used a protocol someone else designed: I2C's register-address convention, UART's start/stop bits, DMA's transfer descriptors. P4-A is where you design one yourself. The packet format, the state machine, the error handling, all of it is a decision your group makes and then has to live with on both ends, firmware and host tool. This is also the most directly job-relevant project in the series: the description isn't an exaggeration, this exact pattern, framed binary messages with a checksum and a request/acknowledge cycle, is how automotive diagnostic tools, medical device validation rigs, battery management systems, and countless other real products talk to the hardware they're built around. Get comfortable with this pattern and you'll recognize it everywhere for the rest of your career.

## 1. New Concepts You Need Before Starting

Builds on P1 (UART, I2C, ADC), P2 (state machine thinking, though this one is much simpler than a task scheduler), and P3 (all complete, per the prerequisite). Everything below is new to P4-A.

**Packet framing.** UART gives you a stream of individual bytes with no concept of "where one message ends and the next begins." Framing is the convention that imposes message boundaries on that stream: a fixed start marker your receiver can always recognize, followed by fields whose lengths are either fixed or explicitly stated (like this project's length byte), so the receiver always knows exactly how many more bytes complete the current message.

**CRC (Cyclic Redundancy Check).** A CRC is a small, fixed-size value computed from a block of data such that even a single flipped bit anywhere in that data changes the result, with very high probability. The sender computes it once and appends it; the receiver recomputes it from the bytes it actually received and compares. A mismatch means the data was corrupted in transit, electrical noise, a dropped bit, whatever, and should not be trusted. CRC-8 specifically produces a single byte, small enough to append to every packet cheaply, appropriate for short messages like this project's.

**Protocol state machine.** The same core idea P2 used for task scheduling (a fixed set of named states, transitions driven by events) applied to parsing a byte stream one byte at a time: which field is "next" depends entirely on what state you're currently in, not on remembering the whole message history.

**Command dispatch table.** An array of function pointers, indexed by command number, so handling a new command means adding one array entry instead of adding another branch to a growing `if (cmd == X) ... else if (cmd == Y) ...` chain. This is a standard, clean pattern for "one of several possible actions, selected by a small integer," used constantly in real firmware and in the SysCall tables of every operating system kernel you've ever used.

**ACK/NAK flow control.** After processing a request, the receiver replies with either an acknowledgment (ACK, "understood and handled") or a negative acknowledgment (NAK, "something was wrong," usually with a reason code). The sender's responsibility, on a NAK or a missing response, is to retransmit, up to some retry limit. This is how a protocol stays reliable over a physically imperfect link without requiring the link itself to be perfect.

## 2. Purpose

By the end of this project, every group has: a binary packet format they designed themselves, matching firmware and Python implementations that agree on it exactly; a byte-at-a-time receive state machine; four working commands (read accelerometer, read ADC, set LED color, get firmware version) reached through a dispatch table; working CRC-8 validation; and ACK/NAK flow control with retransmission on failure, demonstrated live at the Nov 19 showcase.

## 3. Prerequisites

P1 (UART, I2C, ADC), P2 (state machine thinking), and P3 all complete. This project reuses P1's exact, already-verified accelerometer and ADC code and P1's RGB LED setup without re-deriving any of it; if those feel shaky, revisit `P1_Project_Manual.md` first.

## 4. Protocol Reference

This is a reference design; your group should design your own packet format on the WS8 whiteboard first, then compare against this if you want a sanity check.

| Field | Size | Notes |
|---|---|---|
| START | 1 byte | Fixed value `0x7E`. Not covered by the CRC; its only job is letting the receiver recognize where a packet begins. |
| CMD | 1 byte | Command ID (request) or `0x80`/`0x81` (ACK/NAK, in a response). |
| LEN | 1 byte | Payload length in bytes, 0 to 255 (this project's `MAX_PAYLOAD` clamps it to 32). |
| PAYLOAD | LEN bytes | Command-specific; see Section 5. |
| CRC8 | 1 byte | Computed over CMD, LEN, and PAYLOAD only, poly `0x07`, init `0x00`, no reflection. |

| Fact | Value | Verified against |
|---|---|---|
| CRC-8 algorithm | Poly `0x07`, init `0x00`, MSB-first, no reflection, no final XOR | Cross-checked: native C build, firmware, and Python host tool all agree; matches the standard CRC-8/SMBUS check value (`0xF4`) for the ASCII string `"123456789"` |
| UART0's SDK driver on this chip | `fsl_lpsci.c`/`.h` (`LPSCI_*` functions), **not** `fsl_uart.c` | Confirmed: `board.h`'s `BOARD_DEBUG_UART_TYPE` is `DEBUG_CONSOLE_DEVICE_TYPE_LPSCI` for UART0; `driver_examples/lpsci/interrupt_rb_transfer` uses `LPSCI_*` directly on `UART0` |
| Accelerometer register sequence and pins | Reused verbatim from P1 | `P1_Project_Manual.md`, Section 12 |
| ADC channel and pin | ADC0_SE23, PTE30, reused verbatim from P1/P3 | `P1_Project_Manual.md`, Section 9 |
| Green LED PWM | TPM0 channel 4, PTE31, reused verbatim from P1 | `P1_Project_Manual.md`, Section 8 |
| Red/blue LED TPM channels | Pin signal tables show PTE29 = TPM0_CH2, PTD5 = TPM0_CH5 (true 3-channel PWM is hardware-possible) | `driver_examples` pin signal comments; **exact PORT mux ALT value for either could not be verified against a working example**, see Section 12 |

## 5. The Four Commands

| CMD | Name | Request payload | ACK response payload |
|---|---|---|---|
| `0x01` | READ_ACCEL | none | 6 bytes: X, Y, Z as signed 16-bit big-endian milli-g (same conversion as P1) |
| `0x02` | READ_ADC | none | 2 bytes: raw ADC counts, unsigned 16-bit big-endian |
| `0x03` | SET_LED | 3 bytes: R, G, B (0 to 255 each) | none (empty payload; the ACK itself is the confirmation) |
| `0x04` | GET_VERSION | none | ASCII firmware version string, no null terminator (length comes from LEN) |

NAK payload is always 1 byte: `0x01` (bad CRC), `0x02` (unknown command), or `0x03` (bad payload, currently only used when `SET_LED` doesn't receive exactly 3 payload bytes).

## 6. Why UART0 Needs a Different Driver Here Than P1 Used

P1's UART interrupt example (`driver_examples/uart/interrupt`) used UART1 and the plain `fsl_uart.c` driver. This project needs UART0 specifically, because that's the only UART physically routed through OpenSDA to a USB virtual COM port (Section 3.3 of the P0 manual); a Python script on a laptop can't reach UART1 without extra external hardware. But UART0 on this chip isn't a "true" UART peripheral, it's an LPSCI (Low Power Serial Communication Interface) block, which the SDK exposes through a different driver, `fsl_lpsci.c`/`.h`, with `LPSCI_`-prefixed functions instead of `UART_`-prefixed ones. `board.h`'s own `BOARD_DEBUG_UART_TYPE` macro (`DEBUG_CONSOLE_DEVICE_TYPE_LPSCI`) confirms this, and `driver_examples/lpsci/interrupt_rb_transfer` is a verified, working example driving UART0 directly with this exact driver.

**This is also why Session 2 drops `BOARD_InitDebugConsole()`/`PRINTF` entirely.** `PRINTF` and `BOARD_InitDebugConsole()` already own UART0 as "the debug console," configured through `fsl_debug_console.c`'s own internal state. Session 1 uses that ownership deliberately, since a human is just watching text scroll by. But the moment a real host tool needs to parse this board's replies programmatically, any stray debug text on the same TX line would corrupt every response it's trying to read. So `demo_code/02_full_command_set_with_host_tool/main.c` initializes UART0 itself, directly, with `LPSCI_Init()`, and never touches the debug console API at all. Nothing goes out on that wire except protocol bytes.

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

The pin signal tables in the installed SDK confirm all three LED colors are actually wired to TPM0 channels: red on PTE29 is TPM0_CH2, blue on PTD5 is TPM0_CH5, in addition to green on PTE31 being TPM0_CH4 (already verified and used throughout this series). So true 3-channel PWM color mixing is genuinely possible on this hardware. What couldn't be verified, in the installed `SDK_2_2_0_FRDM-KL26Z` tree, is the exact `PORT_MuxAlt` value needed to route PTE29 and PTD5 to their TPM functions; no example anywhere in this SDK configures either pin that way (every example that touches these two pins uses them as plain GPIO). Guessing the ALT number and being wrong wouldn't necessarily crash anything, it would just silently fail to produce a PWM signal, which is a much harder kind of bug for a group to diagnose than a clean compile error, so this manual doesn't guess.

**If your group wants true 3-channel color mixing as an enhancement:** the two verified ways to find the correct ALT value are MCUXpresso IDE's Config Tools pin GUI (which has this data even though it's not present as readable text in this SDK download) or the KL26 Sub-Family Reference Manual's signal multiplexing table. Confirm the value works on a real board before trusting it; treat it the same way this manual has treated every other unverified hardware detail across the series.

## 13. Code Structure Explanation

| File | What It Does |
|---|---|
| `01_protocol_state_machine/main.c` | Packet framing constants, `Crc8()`, the 4-state `ProtoFeedByte()` parser, and `PrintParsedPacket()` (Section 7). No real command handlers; DISPATCHING just prints what it parsed. |
| `02_full_command_set_with_host_tool/main.c` | The same state machine, now dispatching to real handlers (Section 9); `InitUart0Lpsci()` and `UART0_IRQHandler()` (Section 6); `SendPacket()`; the four `Cmd*()` handlers, reusing P1's accelerometer, ADC, and LED code (Section 5). |
| `python/host_tool.py` | `crc8()`, `build_packet()`, `read_packet()`, `send_command()` (with retry-on-NAK), and one `demo_*()` function per command (Sections 10 to 11). |

## 14. Sample Output

Session 1, watching parsed fields:

```
=== P4-A Session 1 reference: protocol state machine ===
Send raw packets (START 0x7E, CMD, LEN, PAYLOAD, CRC8) from a Python
script and watch them get parsed here.

parsed packet: cmd=0x03 len=3 payload=[FF 80 10 ] crc_received=0x71 crc_computed=0x71 -> OK
```

Session 2, the host tool's console output:

```
CMD_GET_VERSION:
  firmware version: P4A-1.0
CMD_READ_ADC:
  2048 counts (1.65 V)
CMD_READ_ACCEL:
  X=-32 mg  Y=48 mg  Z=998 mg
CMD_SET_LED: R=255 G=128 B=16
  ACK, LED updated
```

## 15. Session Plan (maps to Guideline Section 4.6)

| Meeting | Phase | What Members Do | Deliverable | Slide Focus |
|---|---|---|---|---|
| 1 of 2 | Protocol design and state machine | Design the packet format on the whiteboard (Section 4). Implement the receive state machine in C (Section 7). Test by sending raw bytes from a Python script and printing parsed fields over the debug UART. | State machine parsing packets correctly. Command ID and payload extracted. Debug UART showing parsed fields. | Photo of the whiteboard packet format; terminal screenshot of parsed fields; what broke and how it was fixed. |
| Independent (before Nov 19) | Full command set and Python host tool | Implement CRC-8 computation and verification (Section 8). Add the command dispatch table with all 4 commands (Sections 5, 9). Write the Python host tool with send and receive (Section 11). Test all commands end to end, including the retry-on-NAK path. | Python host tool sending all 4 commands and displaying responses. ACK/NAK working. CRC errors detected and retransmitted. | Live demo is the whole slide; be ready to explain the framing choices your group made, not just this manual's reference design. |

## 16. Milestones and Success Criteria

| Milestone | Success Criteria | Evidence |
|---|---|---|
| Protocol designed | Group can state their packet format from memory, including what the CRC does and doesn't cover | Verbal check by leader |
| State machine (Session 1 exit criteria) | Hand-sent test packets parse correctly, fields printed accurately | Terminal screenshot |
| CRC-8 working | A deliberately corrupted test packet is correctly rejected (NAK) | Live demo |
| All 4 commands dispatching | Each command's handler produces the correct response payload | Code review plus live demo |
| Full pipeline (final exit criteria) | Host tool sends all 4 commands over UART; board parses, validates, dispatches, and replies with ACK and the correct payload; a deliberately bad CRC produces a NAK and the host tool retransmits successfully | Live demo |

## 17. Project-Specific Debugging Reference

| # | Common Problem | Suggested Debugging Steps | Difficulty |
|---|---|---|---|
| 1 | Every single command fails with a CRC NAK | The firmware and host tool's CRC calculations disagree, almost always which bytes are included (CMD+LEN+PAYLOAD, not START) or a polynomial/init-value mismatch. Re-check both implementations against Section 8's reference values, especially the `"123456789"` = `0xF4` check. | Medium |
| 2 | Nothing happens at all, no response, no NAK | UART0 initialization conflict: confirm `BOARD_InitDebugConsole()` and `LPSCI_Init()` aren't both being called on UART0 in the same build (Section 6); only one should own the peripheral. | Medium |
| 3 | Response payload for READ_ACCEL or READ_ADC looks like garbage | Check the endianness: this project's reference uses big-endian (`>hhh` / `>H` in Python's `struct`), matching `resp[0] = (uint8_t)(value >> 8)` in the firmware; a little-endian assumption on either side will read the wrong value. | Medium |
| 4 | `SET_LED` always NAKs with "bad payload" | The request packet's LEN byte doesn't actually match 3 real payload bytes; confirm the host tool is packing exactly `struct.pack("BBB", r, g, b)` and not, for instance, accidentally including a null terminator or wrong-width pack format. | Easy |
| 5 | Host tool hangs waiting for a response | Check `READ_TIMEOUT_S` is actually being respected by `ser.read()` (pyserial's `timeout` parameter needs to be set when the `Serial` object is constructed, not passed per-call), and confirm the board is actually running the Session 2 firmware, not still the Session 1 build (which never sends unsolicited responses in this format). | Easy |
| 6 | Board resets or hangs shortly after receiving a SET_LED command | Likely a `payload` bounds issue: confirm `MAX_PAYLOAD` in the firmware is large enough for every command's payload, and that the LEN field is checked against it before writing into `s_payload[]`, not after. | Hard |
| 7 | Retransmission never seems to trigger, even with a corrupted packet | Confirm the host tool's `send_command()` is actually checking the response's `cmd` byte against `RSP_NAK`, not just checking whether any response arrived at all; a malformed non-NAK response should also count as a failure worth retrying. | Medium |

## 18. Glossary

- **Packet framing:** the convention (a start marker, explicit or implicit length information) that lets a receiver find message boundaries in a continuous byte stream.
- **CRC (Cyclic Redundancy Check):** a small, fixed-size value computed from a data block, used to detect (not correct) transmission errors by recomputing and comparing.
- **CRC-8/SMBUS:** the specific CRC-8 parameterization (polynomial `0x07`, init `0x00`, no reflection) this project uses, named for one of its common real-world uses.
- **State machine (protocol context):** a parser whose behavior at each byte depends only on its current state, not on the full history of bytes seen so far.
- **Dispatch table:** an array of function pointers, indexed by some small integer (here, command ID), replacing a long conditional chain.
- **ACK / NAK:** explicit "succeeded" / "failed, here's why" responses, the basis of reliable communication over an imperfect link.
- **Retransmission:** the sender's response to a NAK or missing reply, resending the same request, usually up to some retry limit.
- **LPSCI:** Low Power Serial Communication Interface, this chip's implementation of UART0 specifically, requiring the `fsl_lpsci.c`/`.h` driver rather than the plain `fsl_uart.c` driver UART1/UART2 use.

## 19. References

- `driver_examples/lpsci/interrupt_rb_transfer` (in `SDK_2_2_0_FRDM-KL26Z`): the verified reference for driving UART0 directly with the LPSCI driver.
- `fsl_lpsci.h` (in the SDK): the full LPSCI driver API, ground truth for Section 6's function names.
- `P1_Project_Manual.md` (this repository): the accelerometer, ADC, and RGB LED setup this project reuses without re-deriving.
- Any standard reference on CRC algorithms (the Catalogue of parametrised CRC algorithms, commonly called "reveng's CRC catalogue," is a thorough one) for going deeper than Section 8's implementation.

## 20. Developer Notes

- **Both firmware stages were compiled successfully** against the real toolchain (10.7 KB and 17.8 KB of 128 KB flash), with no warnings from this project's own code. **The CRC-8 algorithm was verified three independent ways** (native C, the firmware's C, and the Python host tool's Python), all agreeing exactly, including against the published CRC-8/SMBUS reference test vector. **The host tool's packet-building logic was unit-tested standalone.** Neither firmware build has been flashed to physical hardware, and the retry-on-NAK path in particular needs a real, imperfect link to exercise naturally; a project leader must bench-test the full pipeline, firmware plus host tool plus a deliberately corrupted packet, before WS8.
- Section 12's open question (full 3-channel RGB PWM) is a good one to actually resolve before WS8 if a leader has time; MCUXpresso's Config Tools pin GUI has the answer even though it isn't present as readable text anywhere in the installed SDK. If resolved, update this manual and `main.c` together rather than leaving the question open here.
- This capstone's two independent groups will each design their own packet format; nothing about that needs to match this manual's reference design exactly. What does need to match, within each group, is that their own firmware and their own host tool agree on whatever format they chose.

---
*IEEE Texas State University Student Branch. Connect. Build. Inspire.*
