#!/usr/bin/env python3
"""
P4-A host tool: sends all 4 commands to the board over the packet
protocol defined in main.c, and prints the responses.

Packet format: START(0x7E) CMD LEN PAYLOAD[LEN] CRC8
CRC8 (poly 0x07, init 0x00, no reflection) covers CMD, LEN, PAYLOAD only.
This is the exact same algorithm as Crc8() in main.c; the two were
cross-checked against each other on shared test vectors, including the
standard CRC-8/SMBUS check value for "123456789" (0xF4). See the manual,
Section 8.

Usage:
    python3 host_tool.py <serial-port>

Install dependencies first if needed:
    pip3 install pyserial
"""
# WHAT: The PC-side half of P4-A's binary protocol: builds and sends each
# of the four command packets, parses the board's ACK/NAK responses, and
# prints readable results.
#
# HOW: Mirrors the firmware's framing exactly (build_packet / read_packet),
# using the identical CRC-8 algorithm, and wraps every command in
# send_command's retry logic so a single dropped or corrupted packet
# doesn't immediately fail the whole exchange.
#
# WHY: This script exists to prove the protocol actually works end to end,
# not just in isolation on the firmware side: a real host computer, running
# ordinary Python with no special hardware access beyond a serial port, can
# reliably talk to the board using nothing but the documented packet format.
import sys
import struct
import time

import serial

PKT_START = 0x7E

CMD_READ_ACCEL = 0x01
CMD_READ_ADC = 0x02
CMD_SET_LED = 0x03
CMD_GET_VERSION = 0x04

RSP_ACK = 0x80
RSP_NAK = 0x81

# WHAT: Maps each firmware error code to a human-readable name.
# WHY: main.c's NAK responses carry only a numeric error byte (ERR_BAD_CRC,
# etc); this table is what turns that byte back into a readable message for
# whoever is running this script.
ERROR_NAMES = {
    0x01: "bad CRC",
    0x02: "unknown command",
    0x03: "bad payload",
}

MAX_RETRIES = 3
READ_TIMEOUT_S = 1.0


def crc8(data: bytes) -> int:
    """
    WHAT: Computes the same CRC-8 (poly 0x07, init 0x00) as main.c's Crc8().
    HOW: Byte-at-a-time XOR followed by 8 shift-and-conditionally-XOR steps,
    identical algorithm to the C version, just written in Python.
    WHY: Both implementations must agree bit-for-bit, or every packet in
    both directions would appear corrupted; that's why this function was
    deliberately cross-checked against the firmware's Crc8() on the same
    test vectors (see the manual, Section 8) rather than written
    independently and assumed to match.
    """
    crc = 0x00
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def build_packet(cmd: int, payload: bytes = b"") -> bytes:
    """
    WHAT: Assembles one complete outgoing packet: START, CMD, LEN, PAYLOAD,
    CRC8.
    HOW: struct.pack("BB", cmd, len(payload)) builds the 2-byte header as
    raw bytes; the CRC is computed over header+payload (matching main.c's
    CRC scope of CMD, LEN, PAYLOAD, not START); the final packet
    concatenates all the pieces in wire order.
    WHY: This has to produce byte-for-byte the same framing main.c's
    ProtoFeedByte expects to parse; building it from struct.pack rather than
    manual byte concatenation makes the header's exact 2-byte, unsigned
    format explicit and less error-prone.
    """
    header = struct.pack("BB", cmd, len(payload))
    crc = crc8(header + payload)
    return struct.pack("B", PKT_START) + header + payload + struct.pack("B", crc)


def read_packet(ser: serial.Serial):
    """Reads one packet, verifying framing and CRC. Returns (cmd, payload)
    on success, or None on timeout / a malformed or CRC-failed packet."""
    # WHAT: Reads and validates one incoming packet from the board.
    # HOW: First scans byte-by-byte for the START marker (skipping anything
    # else, mirroring the firmware's own Idle-state behavior), then reads
    # the fixed 2-byte header, then exactly `length` payload bytes, then the
    # CRC byte, recomputing and comparing the CRC before accepting the
    # packet.
    # WHY: Every read (`ser.read(...)`) can come back short if the board
    # stops sending mid-packet or the timeout expires; each length check
    # below (`len(header) != 2`, `len(payload) != length`, `len(crc_byte)
    # != 1`) is what turns that possibility into a clean `None` return
    # instead of a wrong or out-of-bounds parse. Returning None uniformly
    # for every kind of failure (timeout, short read, or a bad CRC) is what
    # lets send_command below treat all of them identically: "no good
    # response arrived, maybe retry."
    start_deadline = time.time() + READ_TIMEOUT_S

    # Scan for the start byte; anything else on the wire before it is noise.
    while True:
        if time.time() > start_deadline:
            return None
        b = ser.read(1)
        if not b:
            return None
        if b[0] == PKT_START:
            break

    header = ser.read(2)
    if len(header) != 2:
        return None
    cmd, length = header[0], header[1]

    payload = ser.read(length) if length > 0 else b""
    if len(payload) != length:
        return None

    crc_byte = ser.read(1)
    if len(crc_byte) != 1:
        return None

    expected_crc = crc8(header + payload)
    if crc_byte[0] != expected_crc:
        return None  # CRC failed on the RESPONSE itself; caller treats this like a lost packet

    return cmd, payload


def send_command(ser: serial.Serial, cmd: int, payload: bytes = b""):
    """Sends one command, retrying on NAK or a missing/invalid response,
    up to MAX_RETRIES times. Returns (rsp_cmd, rsp_payload) or None."""
    # WHAT: Sends a command and returns its ACK payload, automatically
    # retrying up to MAX_RETRIES times on any kind of failure.
    # HOW: Each attempt writes the same pre-built packet and calls
    # read_packet; a None result (timeout/malformed/bad CRC), an explicit
    # NAK, or an unexpected response code all fall through to "retry";
    # only an RSP_ACK response returns successfully.
    # WHY: Retrying the exact same pre-built `packet` (built once, outside
    # the loop) rather than rebuilding it each attempt is deliberate: the
    # command being sent doesn't change between retries, only whether a
    # good response comes back, so there's no reason to redo the CRC
    # computation each time. This retry loop is what makes the whole
    # protocol tolerant of the occasional dropped or corrupted packet
    # inherent to any real serial link, rather than failing outright on the
    # first glitch.
    packet = build_packet(cmd, payload)

    for attempt in range(1, MAX_RETRIES + 1):
        ser.write(packet)
        result = read_packet(ser)

        if result is None:
            print(f"  (attempt {attempt}: no valid response, retrying)")
            continue

        rsp_cmd, rsp_payload = result
        if rsp_cmd == RSP_NAK:
            error_code = rsp_payload[0] if rsp_payload else 0xFF
            error_name = ERROR_NAMES.get(error_code, f"unknown error 0x{error_code:02X}")
            print(f"  (attempt {attempt}: NAK, {error_name}, retrying)")
            continue

        if rsp_cmd == RSP_ACK:
            return rsp_cmd, rsp_payload

        print(f"  (attempt {attempt}: unexpected response cmd 0x{rsp_cmd:02X}, retrying)")

    return None


def demo_read_accel(ser):
    """WHAT/WHY: Requests accelerometer X/Y/Z and unpacks the 6-byte ACK
    payload as three big-endian signed 16-bit integers (">hhh"), matching
    exactly how main.c's CmdReadAccel packs each axis, most-significant
    byte first."""
    print("CMD_READ_ACCEL:")
    result = send_command(ser, CMD_READ_ACCEL)
    if result is None:
        print("  failed after retries")
        return
    _, payload = result
    x, y, z = struct.unpack(">hhh", payload)  # big-endian signed 16-bit, matches main.c
    print(f"  X={x} mg  Y={y} mg  Z={z} mg")


def demo_read_adc(ser):
    """WHAT/WHY: Requests the ADC reading and unpacks the 2-byte ACK
    payload as one big-endian unsigned 16-bit integer, then converts raw
    counts to volts using the same 3.3V/4095 scaling the firmware's own ADC
    demos use."""
    print("CMD_READ_ADC:")
    result = send_command(ser, CMD_READ_ADC)
    if result is None:
        print("  failed after retries")
        return
    _, payload = result
    (counts,) = struct.unpack(">H", payload)  # big-endian unsigned 16-bit
    volts = counts * 3.3 / 4095.0
    print(f"  {counts} counts ({volts:.2f} V)")


def demo_set_led(ser, r, g, b):
    """WHAT/WHY: Sends a 3-byte (R, G, B) payload to set the LED color;
    struct.pack("BBB", ...) packs each value as one unsigned byte, matching
    main.c's CmdSetLed, which reads payload[0..2] directly as R, G, B."""
    print(f"CMD_SET_LED: R={r} G={g} B={b}")
    result = send_command(ser, CMD_SET_LED, struct.pack("BBB", r, g, b))
    if result is None:
        print("  failed after retries")
        return
    print("  ACK, LED updated")


def demo_get_version(ser):
    """WHAT/WHY: Requests the firmware version string and decodes the raw
    ASCII payload bytes back into a Python string, confirming this script
    is actually talking to the expected firmware before other commands run."""
    print("CMD_GET_VERSION:")
    result = send_command(ser, CMD_GET_VERSION)
    if result is None:
        print("  failed after retries")
        return
    _, payload = result
    print(f"  firmware version: {payload.decode('ascii', errors='replace')}")


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    port = sys.argv[1]

    ser = serial.Serial(port, 115200, timeout=READ_TIMEOUT_S)
    # WHAT: A short pause before sending the first command.
    # WHY: The board's firmware takes a moment to finish booting and
    # initializing every peripheral (UART0, accelerometer, ADC, LED) after
    # power-up or reset; sending a command before that finishes would get
    # no response at all. 0.5 seconds is comfortably longer than that
    # startup sequence takes.
    time.sleep(0.5)  # let the board finish booting before the first command

    # WHAT: Runs all four commands in sequence, once each, as a smoke test.
    # WHY: GET_VERSION is deliberately sent first: confirming the firmware
    # identifies itself correctly is a quick sanity check before trusting
    # any of its sensor data or acting on its LED command.
    demo_get_version(ser)
    demo_read_adc(ser)
    demo_read_accel(ser)
    demo_set_led(ser, 255, 128, 16)

    ser.close()


if __name__ == "__main__":
    main()
