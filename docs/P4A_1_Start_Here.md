# TXST IEEE Student Branch: FRDM-KL26Z Project Series
## Capstone Manual, P4-A: Structured Packet Protocol and Diagnostic Shell

**Document status:** DRAFT v0.1, for project-leader review and bench testing before member use
**Track:** Embedded Systems | **Difficulty:** Medium | **Sessions:** 1 (WS8, Nov 5, 2026), plus independent build before the Nov 19 demo
**Groups:** 2 groups of 3, working independently
**Companion documents:** P0's manual (`P0_Board_Orientation_and_Toolchain_Setup/docs/`, start at `P0_1_Start_Here.md`) through P3's manual (`P3_DMA_ADC_FIR_Filter/`) (read all four first), *TXST IEEE FRDM-KL26Z Project Specification*
**Hardware:** FRDM-KL26Z only
**Demo code:** see `demo_code/` in this project's folder

---

## This Manual Is Split Into 4 Files

Long single files invite procrastination. Read only what you need, when you need it:

1. **`P4A_1_Start_Here.md`** (this file) — how to use this manual, why P4-A exists, purpose, prerequisites.
2. **`P4A_2_Concepts_and_Hardware.md`** — background theory (framing, CRC, state machines, dispatch tables, ACK/NAK) and the protocol/hardware reference. Read once if any term below is new to you.
3. **`P4A_3_Setup_and_Walkthrough.md`** — the actual hands-on steps. **This is the file you follow during the session.**
4. **`P4A_4_Reference.md`** — code structure explanation, sample output, session plan, milestones, debugging table, glossary, references, developer notes. Look things up here when stuck.

Section numbers (0-20) are kept consistent across all 4 files, so "see Section 9" always means the same section no matter which file you're in.

---

## How to Use This Manual

**Your main guide is the code files in `demo_code/` (01, then 02).** Each is a step-by-step file with the explanation written inside it; setup is in `P4A_3_Setup_and_Walkthrough.md`. Design the packet format on the whiteboard first (Session 1), then check it against the demo. This manual is a reference, not required reading: open it when something doesn't make sense.

Project leaders: bench-test both `demo_code/01_protocol_state_machine/` and `demo_code/02_full_command_set_with_host_tool/` (with `python/host_tool.py`) end to end on a real board before WS8. This project's two halves, firmware and host tool, have to agree byte-for-byte on framing and CRC; a mismatch here doesn't look like a crash, it looks like "nothing happens" or "everything NAKs," which is a frustrating thing for a group to debug without ever having seen the correct behavior once.

#### A note on accuracy

The CRC-8 algorithm in this manual was verified three independent ways, a native C build, the firmware's own C implementation, and the Python host tool's implementation, all checked against each other on shared test vectors, including the standard CRC-8/SMBUS reference check value. Section 20 has the full trail.

This project also surfaces one genuine, unresolved hardware question (full 3-channel RGB PWM); Section 12 states plainly what's verified and what isn't, rather than guessing.

---

## 0. Why This Session Exists

Every project before this one used a protocol someone else designed: I2C's register-address convention, UART's start/stop bits, DMA's transfer descriptors. P4-A is where you design one yourself. The packet format, the state machine, the error handling, all of it is a decision your group makes and then has to live with on both ends, firmware and host tool.

This is also the most directly job-relevant project in the series: the description isn't an exaggeration, this exact pattern, framed binary messages with a checksum and a request/acknowledge cycle, is how automotive diagnostic tools, medical device validation rigs, battery management systems, and countless other real products talk to the hardware they're built around. Get comfortable with this pattern and you'll recognize it everywhere for the rest of your career.

## 2. Purpose

By the end of this project, every group has:

- A binary packet format they designed themselves, matching firmware and Python implementations that agree on it exactly.
- A byte-at-a-time receive state machine.
- Four working commands (read accelerometer, read ADC, set LED color, get firmware version) reached through a dispatch table.
- Working CRC-8 validation.
- ACK/NAK flow control with retransmission on failure, demonstrated live at the Nov 19 showcase.

## 3. Prerequisites

P1 (UART, I2C, ADC), P2 (state machine thinking), and P3 all complete. This project reuses P1's exact, already-verified accelerometer and ADC code and P1's RGB LED setup without re-deriving any of it; if those feel shaky, revisit P1's manual first.

---

**Next:** `P4A_2_Concepts_and_Hardware.md` for the concepts and protocol reference, or skip straight to `P4A_3_Setup_and_Walkthrough.md` if you're already comfortable with framing, CRC, and state machines.

---
*IEEE Texas State University Student Branch. Connect. Build. Inspire.*
