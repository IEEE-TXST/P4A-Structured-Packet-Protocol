# P4-A: Structured Packet Protocol and Diagnostic Shell

*Design a binary communication protocol, implement a UART command shell, and build a Python host tool.*

IEEE TXST Student Branch, Fall 2026 FRDM-KL26Z project series. Capstone option, 2 independent groups.

**Platform:** NXP FRDM-KL26Z (ARM Cortex-M0+, 48 MHz, 128 KB Flash). Prerequisite: P1, P2, P3 complete.

## Watch and build

Watch in order. See [the walkthrough notes](walkthroughs/README.md) before you start.

| Order | Video | Length | Code used |
| ---: | --- | ---: | --- |
| 1 | [Ideas: letters with envelopes](walkthroughs/P4A-01_Packet_Protocol_Concepts.mp4) | 1:58 |  |
| 2 | [Demo 1: packet reader](walkthroughs/P4A-D1_Packet_Reader_Line_by_Line.mp4) | 4:36 | [01_protocol_state_machine](demo_code/01_protocol_state_machine) |
| 3 | [Demo 2: commands](walkthroughs/P4A-D2_Commands_Line_by_Line.mp4) | 5:39 | [02_full_command_set_with_host_tool](demo_code/02_full_command_set_with_host_tool) |

## What this project is

Members design a simple binary packet format (start byte, command ID, payload length, payload, CRC-8) and implement both sides of it: a UART receiver on the KL26Z that parses incoming packets and dispatches commands, and a Python host tool that sends commands and displays responses. Commands: read accelerometer XYZ, read ADC, set LED color by RGB value, get firmware version string. Error handling via ACK/NAK with retransmit. The byte-at-a-time state machine that parses incoming packets is the conceptual core of the project, the same pattern behind real protocols from automotive diagnostics to medical device firmware validation tools.

## Exit criteria

Python host tool sends all 4 commands over UART. The KL26Z parses packets, validates CRC, dispatches commands, and replies with ACK and a response payload. NAK is sent on bad CRC, with retransmit working.

## Repo layout

- [`P4A_Project_Manual.pdf`](P4A_Project_Manual.pdf): the whole Project Manual in one file, for reading or printing.
- [`docs/`](docs/): the same manual as four Markdown files, `P4A_1_Start_Here.md` through `P4A_4_Reference.md`.
- `demo_code/01_protocol_state_machine/`: the packet framing and receive state machine, tested by hand with a Python script.
- `demo_code/02_full_command_set_with_host_tool/`: all four commands, ACK/NAK, and a clean binary UART0 stream (raw LPSCI driver, no debug console mixed in).
  - `python/host_tool.py`: sends all four commands, verifies CRC on responses, retries automatically.
- `demo_code/_reference_drivers/`: vendored NXP SDK driver source, reference only.

## Getting started

**Manual:** [open the PDF](P4A_Project_Manual.pdf), or [read it here on GitHub](docs/P4A_1_Start_Here.md).

Read [`P4A_1_Start_Here.md`](docs/P4A_1_Start_Here.md) first, then [`P4A_3_Setup_and_Walkthrough.md`](docs/P4A_3_Setup_and_Walkthrough.md). Design the framing on the whiteboard first, then work through the step-by-step files in `demo_code/` (see `demo_code/README.md`).

## Resume line

> Designed and implemented a binary UART packet protocol with CRC-8 error detection and ACK/NAK flow control on ARM Cortex-M0+; built matching Python host tool for real-time sensor command and diagnostics.
