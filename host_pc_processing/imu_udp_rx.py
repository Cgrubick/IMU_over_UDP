#!/usr/bin/env python3
"""Minimal UDP receiver for the FPGA IMU stream.

Run this with **Windows Python** (not WSL) so it binds on the adapter that
actually owns 10.0.0.7:

    python imu_udp_rx.py

The first 8 payload bytes are X, Y, Z, Temp as little-endian int16
(low byte first, matching the ADXL362 read order). Remaining bytes are
zero padding up to the 64-byte payload.
"""

import socket
import struct

BIND_IP = ""      # "" = all local interfaces; or "10.0.0.7" to be specific
PORT    = 512     # UDP destination port the FPGA targets


def main() -> None:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((BIND_IP, PORT))
    print(f"listening for IMU UDP on port {PORT} ... (Ctrl+C to quit)")

    try:
        while True:
            data, (src_ip, src_port) = sock.recvfrom(2048)

            hex_str = " ".join(f"{b:02X}" for b in data)
            ascii_str = "".join(chr(b) if 32 <= b < 127 else "." for b in data)
            print(f"from {src_ip}:{src_port}  {len(data)} bytes")
            print(f"  hex   : {hex_str}")
            print(f"  ascii : {ascii_str}")

            if len(data) >= 8:
                x, y, z, temp = struct.unpack_from("<hhhh", data, 0)
                print(f"  imu   : x={x} y={y} z={z} temp={temp}")
            print()
    except KeyboardInterrupt:
        print("\nbye")
    finally:
        sock.close()


if __name__ == "__main__":
    main()
