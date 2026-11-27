# P4-A: Concepts and Hardware

*Part of the P4-A manual split. See `P4A_1_Start_Here.md` for the full file list and how to use this manual.*

---

## 1. New Concepts You Need Before Starting

Builds on P1 (UART, I2C, ADC), P2 (state machine thinking, though this one is much simpler than a task scheduler), and P3 (all complete, per the prerequisite). Everything below is new to P4-A.

#### Packet framing

UART gives you a stream of individual bytes with no concept of "where one message ends and the next begins." Framing is the convention that imposes message boundaries on that stream: a fixed start marker your receiver can always recognize, followed by fields whose lengths are either fixed or explicitly stated (like this project's length byte), so the receiver always knows exactly how many more bytes complete the current message.

#### CRC (Cyclic Redundancy Check)

A CRC is a small, fixed-size value computed from a block of data such that even a single flipped bit anywhere in that data changes the result, with very high probability. The sender computes it once and appends it; the receiver recomputes it from the bytes it actually received and compares.

A mismatch means the data was corrupted in transit, electrical noise, a dropped bit, whatever, and should not be trusted. CRC-8 specifically produces a single byte, small enough to append to every packet cheaply, appropriate for short messages like this project's.

#### Protocol state machine

The same core idea P2 used for task scheduling (a fixed set of named states, transitions driven by events) applied to parsing a byte stream one byte at a time: which field is "next" depends entirely on what state you're currently in, not on remembering the whole message history.

#### Command dispatch table

An array of function pointers, indexed by command number, so handling a new command means adding one array entry instead of adding another branch to a growing `if (cmd == X) ... else if (cmd == Y) ...` chain. This is a standard, clean pattern for "one of several possible actions, selected by a small integer," used constantly in real firmware and in the SysCall tables of every operating system kernel you've ever used.

#### ACK/NAK flow control

After processing a request, the receiver replies with either an acknowledgment (ACK, "understood and handled") or a negative acknowledgment (NAK, "something was wrong," usually with a reason code). The sender's responsibility, on a NAK or a missing response, is to retransmit, up to some retry limit.

This is how a protocol stays reliable over a physically imperfect link without requiring the link itself to be perfect.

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
| Accelerometer register sequence and pins | Reused verbatim from P1 | P1's manual, Section 12 |
| ADC channel and pin | ADC0_SE23, PTE30, reused verbatim from P1/P3 | P1's manual, Section 9 |
| Green LED PWM | TPM0 channel 4, PTE31, reused verbatim from P1 | P1's manual, Section 8 |
| Red/blue LED TPM channels | Pin signal tables show PTE29 = TPM0_CH2, PTD5 = TPM0_CH5 (true 3-channel PWM is hardware-possible) | `driver_examples` pin signal comments; **exact PORT mux ALT value for either could not be verified against a working example**, see Section 12 |

---

**Next:** `P4A_3_Setup_and_Walkthrough.md` for the hands-on session steps.

---
*IEEE Texas State University Student Branch. Connect. Build. Inspire.*
