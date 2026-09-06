# P4-A Demo Code

Reference material only. Design the packet format and try the state machine yourself first;
open these only if you get stuck.

- `01_protocol_state_machine/`: the packet framing and the 4-state receive parser (IDLE,
  RECEIVING, VALIDATING, DISPATCHING), tested with `BOARD_InitDebugConsole()`/PRINTF so you can
  watch parsed fields in a terminal. No real command handlers yet, DISPATCHING just prints what
  it would have dispatched.

- `02_full_command_set_with_host_tool/`: all four commands (read accelerometer, read ADC, set
  LED color, get firmware version), CRC-8 validation, ACK/NAK with retransmit, and a matching
  Python host tool. This stage drops PRINTF entirely and drives UART0 directly with the raw
  LPSCI driver, because the host tool needs a clean binary stream with no debug text mixed in.
  See the manual, Section 6, for why UART0 specifically needs the LPSCI driver (not the plain
  UART driver P1 used on UART1) and why that matters for this project.

**Both firmware stages were compiled successfully** against `SDK_2_2_0_FRDM-KL26Z` (10.7 KB and
17.8 KB of the 128 KB flash budget respectively). **The CRC-8 algorithm was cross-verified three
ways**: a native C build, the firmware's own implementation, and `python/host_tool.py`'s
implementation all agree exactly on the same test vectors, including the standard CRC-8/SMBUS
check value for `"123456789"` (`0xF4`). The host tool's packet-building and CRC logic was also
unit-tested standalone. Neither firmware stage has been flashed to physical hardware; a project
leader must bench-test both, end to end with the real host tool, before WS8.

One open engineering question this project surfaces honestly rather than guesses at: the pin
signal tables show all three RGB LED colors are wired to TPM0 channels (red = CH2 on PTE29,
green = CH4 on PTE31, blue = CH5 on PTD5), meaning true 3-channel PWM color mixing is possible
in principle. Only green's exact pin-mux value could be verified against a working example in
this SDK; red and blue's could not, so `CMD_SET_LED` treats them as simple on/off instead of
true brightness. See the manual, Section 12, for what a leader would need to check (MCUXpresso's
Config Tools pin GUI, or the KL26 Reference Manual's signal multiplexing table) to enable full
RGB mixing as an enhancement.

To build the firmware, see the P0 manual, Section 8, for the general `cmake` / `make` /
`objcopy` flow; each `armgcc/` folder here already has its build scripts patched for this
repository's folder layout.
