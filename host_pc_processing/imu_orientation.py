#DISCLAIMER: This python script is AI generated, the purpose of this project was focused on writing RTL and not python


#!/usr/bin/env python3
"""Live 3D orientation viewer for the FPGA IMU stream.

Draws a board-shaped box tilted to match the accelerometer's measured gravity
vector (tracks roll & pitch; yaw isn't observable from accel alone).

Run with **Windows Python** (where 10.0.0.7 lives):
    pip install numpy matplotlib
    python imu_orientation.py

If an axis tilts the wrong way, flip X_SIGN / Y_SIGN / Z_SIGN below.
"""

import socket
import math
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

PORT   = 512
ALPHA  = 0.015                  # smoothing (0..1); lower = steadier, laggier
                                   # ~0.05 @ 100 sample/s ≈ 200 ms time constant
X_SIGN, Y_SIGN, Z_SIGN = 1, 1, 1   # flip to -1 if an axis reads inverted

# board box half-dimensions (long X, medium Y, thin Z -- like a PCB)
A, B, C = 1.0, 0.7, 0.12
VERTS = np.array([
    [-A, -B, -C], [A, -B, -C], [A, B, -C], [-A, B, -C],   # 0..3 bottom
    [-A, -B,  C], [A, -B,  C], [A, B,  C], [-A, B,  C],    # 4..7 top
])
FACES = [
    ([0, 1, 2, 3], "#1f77b4"),   # bottom  (blue)
    ([4, 5, 6, 7], "#2ca02c"),   # top     (green) -> "component side up"
    ([0, 1, 5, 4], "#999999"),
    ([3, 2, 6, 7], "#999999"),
    ([0, 3, 7, 4], "#cc6666"),   # one edge tinted so you can spot rotation
    ([1, 2, 6, 5], "#999999"),
]


def decode_axis(raw16: int) -> int:
    """ADXL362 FIFO word -> signed value (mask tag/sign-ext, 12-bit signed)."""
    v = raw16 & 0x0FFF
    if v & 0x0800:
        v -= 0x1000
    return v


def rot_matrix(roll: float, pitch: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    return Ry @ Rx


def main() -> None:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("", PORT))
    sock.setblocking(False)   # we drain the queue ourselves to stay real-time
    print(f"listening for IMU UDP on port {PORT} ... (close window to quit)")

    plt.ion()
    fig = plt.figure("FPGA IMU 3D")
    ax = fig.add_subplot(111, projection="3d")

    fx, fy, fz = 0.0, 0.0, 1.0   # smoothed gravity vector
    have = False

    while plt.fignum_exists(fig.number):
        # drain EVERY queued packet so the socket buffer never backs up
        while True:
            try:
                data, _ = sock.recvfrom(2048)
            except BlockingIOError:
                break
            if len(data) >= 6:
                x = X_SIGN * decode_axis(data[0] | (data[1] << 8))
                y = Y_SIGN * decode_axis(data[2] | (data[3] << 8))
                z = Z_SIGN * decode_axis(data[4] | (data[5] << 8))
                if not have:
                    fx, fy, fz, have = float(x), float(y), float(z), True
                else:
                    fx += ALPHA * (x - fx)
                    fy += ALPHA * (y - fy)
                    fz += ALPHA * (z - fz)

        roll  = math.atan2(fy, fz)
        pitch = math.atan2(-fx, math.hypot(fy, fz) + 1e-9)
        v = VERTS @ rot_matrix(roll, pitch).T

        ax.clear()
        polys  = [[v[i] for i in idx] for idx, _ in FACES]
        colors = [c for _, c in FACES]
        ax.add_collection3d(Poly3DCollection(
            polys, facecolors=colors, edgecolors="k", alpha=0.9))
        ax.set_xlim(-1.5, 1.5); ax.set_ylim(-1.5, 1.5); ax.set_zlim(-1.5, 1.5)
        try:
            ax.set_box_aspect((1, 1, 1))
        except Exception:
            pass  # older matplotlib
        ax.set_xlabel("X"); ax.set_ylabel("Y"); ax.set_zlabel("Z")
        ax.set_title(f"roll={math.degrees(roll):+.0f}  pitch={math.degrees(pitch):+.0f}")
        plt.pause(0.02)

    sock.close()


if __name__ == "__main__":
    main()
