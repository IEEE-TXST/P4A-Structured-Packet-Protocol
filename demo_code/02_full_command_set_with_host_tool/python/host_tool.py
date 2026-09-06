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

ERROR_NAMES = {
    0x01: "bad CRC",
    0x02: "unknown command",
    0x03: "bad payload",
}

MAX_RETRIES = 3
READ_TIMEOUT_S = 1.0


def crc8(data: bytes) -> int:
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
    header = struct.pack("BB", cmd, len(payload))
    crc = crc8(header + payload)
    return struct.pack("B", PKT_START) + header + payload + struct.pack("B", crc)


def read_packet(ser: serial.Serial):
    """Reads one packet, verifying framing and CRC. Returns (cmd, payload)
    on success, or None on timeout / a malformed or CRC-failed packet."""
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
    print("CMD_READ_ACCEL:")
    result = send_command(ser, CMD_READ_ACCEL)
    if result is None:
        print("  failed after retries")
        return
    _, payload = result
    x, y, z = struct.unpack(">hhh", payload)  # big-endian signed 16-bit, matches main.c
    print(f"  X={x} mg  Y={y} mg  Z={z} mg")


def demo_read_adc(ser):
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
    print(f"CMD_SET_LED: R={r} G={g} B={b}")
    result = send_command(ser, CMD_SET_LED, struct.pack("BBB", r, g, b))
    if result is None:
        print("  failed after retries")
        return
    print("  ACK, LED updated")


def demo_get_version(ser):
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
    time.sleep(0.5)  # let the board finish booting before the first command

    demo_get_version(ser)
    demo_read_adc(ser)
    demo_read_accel(ser)
    demo_set_led(ser, 255, 128, 16)

    ser.close()


if __name__ == "__main__":
    main()
