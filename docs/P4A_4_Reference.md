# P4-A: Reference

*Part of the P4-A manual split. See `P4A_1_Start_Here.md` for the full file list and how to use this manual.*

---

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
- P1's manual (`P1_Sensor_Dashboard/`, this repository): the accelerometer, ADC, and RGB LED setup this project reuses without re-deriving.
- Any standard reference on CRC algorithms (the Catalogue of parametrised CRC algorithms, commonly called "reveng's CRC catalogue," is a thorough one) for going deeper than Section 8's implementation.

## 20. Developer Notes

- **Both firmware stages were compiled successfully** against the real toolchain (10.7 KB and 17.8 KB of 128 KB flash), with no warnings from this project's own code. **The CRC-8 algorithm was verified three independent ways** (native C, the firmware's C, and the Python host tool's Python), all agreeing exactly, including against the published CRC-8/SMBUS reference test vector. **The host tool's packet-building logic was unit-tested standalone.** Neither firmware build has been flashed to physical hardware, and the retry-on-NAK path in particular needs a real, imperfect link to exercise naturally; a project leader must bench-test the full pipeline, firmware plus host tool plus a deliberately corrupted packet, before WS8.
- Section 12's open question (full 3-channel RGB PWM) is a good one to actually resolve before WS8 if a leader has time; MCUXpresso's Config Tools pin GUI has the answer even though it isn't present as readable text anywhere in the installed SDK. If resolved, update this manual and `main.c` together rather than leaving the question open here.
- This capstone's two independent groups will each design their own packet format; nothing about that needs to match this manual's reference design exactly. What does need to match, within each group, is that their own firmware and their own host tool agree on whatever format they chose.

---
*IEEE Texas State University Student Branch. Connect. Build. Inspire.*
