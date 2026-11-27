# P4-A Demo Code

These are **step-by-step code files**, not answer keys. The code is already in each file, but
switched off (commented out). You switch it on one step at a time and do a small exercise. All
the explanation is written inside the file itself.

## How to use a demo

1. Create a new project with the SDK wizard. The P0 manual, Section 9, Step 1, shows exactly how.
2. Open the demo's `main.c`, copy everything, and paste it over your project's main source file.
3. Demo 02 only: replace your project's `pin_mux.c` with the `pin_mux.c` in that demo folder. It
   sets up the LED and sensor pins. (Demo 01 only uses the serial pins, so keep the wizard's own.)
4. Read the first step in the file, select its grey `//` lines, and press **Cmd + /** (Mac) or
   **Ctrl + /** (Windows) to turn them on. Build, flash, and test. Do the exercise and move on.

Lines inside `/* ... */` boxes are explanation. Leave them alone.

## What is here

- `01_protocol_state_machine/main.c`: 6 steps. The packet framing and the 4-state receive parser
  (IDLE, RECEIVING, VALIDATING, DISPATCHING), using `PRINTF` so you can watch parsed fields in a
  terminal. The bottom of the file has a short Python snippet to send test packets, and
  exercises (wrong checksum, junk bytes, packet in two halves, oversized length).
- `02_full_command_set_with_host_tool/main.c`: 10 steps. All four commands (read accelerometer,
  read ADC, set LED color, get firmware version), CRC-8 validation, and ACK/NAK replies. This
  stage uses **no `PRINTF` at all** and drives UART0 directly with the raw LPSCI driver, because
  the host tool needs a clean binary stream. **Do not add a `PRINTF` to it.**
  - `python/host_tool.py`: sends all four commands, verifies the CRC on responses, and retries
    automatically. Run it as `python3 host_tool.py <serial-port>` after `pip3 install pyserial`,
    with your terminal window closed (only one program can use the port).

## For project leaders

- The steps have not yet been built and flashed one by one on real hardware, and demo 02 has not
  been run end to end with the real host tool. Please bench-test both before the session.
- The CRC-8 was cross-verified three ways earlier (native C build, firmware, and the Python host
  tool, all agreeing on the standard CRC-8/SMBUS check value `0xF4` for `"123456789"`).
- One open engineering question, left honest rather than guessed: the pin tables show all three
  RGB LED colors are wired to TPM0 channels (red CH2 on PTE29, green CH4 on PTE31, blue CH5 on
  PTD5), so true 3-channel PWM color mixing is possible in principle. Only green's pin-mux value
  could be verified against a working SDK example, so `CMD_SET_LED` treats red and blue as simple
  on/off. See the manual, Section 12, for what to check to enable full RGB mixing.
