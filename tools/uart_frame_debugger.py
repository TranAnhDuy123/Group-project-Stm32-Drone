#!/usr/bin/env python3
"""UART frame debugger for STM32 <-> ESP32 protocol.

Protocol:
  AA 55 | msg_id | len | payload[len] | chk
Where chk = XOR(msg_id, len, payload bytes)

This script:
- Reads bytes from a serial port
- Resyncs on AA 55
- Verifies checksum
- Decodes known message IDs:
    0x01 IMU_RAW: ax,ay,az (mg), gx,gy,gz (0.1 dps) -> 6x int16 (BE)
    0x02 RPY: roll,pitch,yaw (deg*100) -> 3x int16 (BE)
    0x03 PID: kp,ki,kd (x1000) -> 3x int16 (BE)
    0x10 CMD: kp,ki,kd (x1000), roll,pitch,yawRate (x100) -> 6x int16 (BE)

Usage:
  python tools/uart_frame_debugger.py --port COM5 --baud 115200

Notes:
- There is no encryption; this is just framing + XOR checksum.
- If you see lots of checksum errors, you likely have byte drops or mixed ASCII on the same UART.
"""

from __future__ import annotations

import argparse
import struct
import sys
import time
from dataclasses import dataclass
from typing import Optional

HDR0 = 0xAA
HDR1 = 0x55

MSG_IMU_RAW = 0x01
MSG_RPY = 0x02
MSG_PID = 0x03
MSG_CMD = 0x10


def xor_checksum(msg_id: int, length: int, payload: bytes) -> int:
    x = 0
    x ^= msg_id & 0xFF
    x ^= length & 0xFF
    for b in payload:
        x ^= b
    return x & 0xFF


def be_i16(payload: bytes, off: int) -> int:
    return struct.unpack_from(">h", payload, off)[0]


@dataclass
class Stats:
    bytes_in: int = 0
    frames_ok: int = 0
    frames_bad_chk: int = 0
    frames_bad_len: int = 0
    resyncs: int = 0
    last_print_ts: float = 0.0


class Parser:
    def __init__(self, max_len: int = 128):
        self.max_len = max_len
        self.state = 0
        self.msg_id = 0
        self.length = 0
        self.payload = bytearray()
        self.chk = 0

    def reset(self) -> None:
        self.state = 0
        self.msg_id = 0
        self.length = 0
        self.payload.clear()
        self.chk = 0

    def feed(self, b: int, stats: Stats) -> Optional[tuple[int, bytes, int]]:
        """Feed one byte. Returns (msg_id, payload, chk) if a full frame is received."""
        if self.state == 0:  # wait HDR0
            if b == HDR0:
                self.state = 1
            return None

        if self.state == 1:  # wait HDR1
            if b == HDR1:
                self.state = 2
            else:
                stats.resyncs += 1
                self.state = 0
            return None

        if self.state == 2:  # msg_id
            self.msg_id = b
            self.chk = b
            self.state = 3
            return None

        if self.state == 3:  # len
            self.length = b
            self.chk ^= b
            if self.length > self.max_len:
                stats.frames_bad_len += 1
                self.reset()
                return None
            self.payload = bytearray()
            if self.length == 0:
                self.state = 5
            else:
                self.state = 4
            return None

        if self.state == 4:  # payload
            self.payload.append(b)
            self.chk ^= b
            if len(self.payload) >= self.length:
                self.state = 5
            return None

        if self.state == 5:  # checksum
            rx_chk = b
            msg_id = self.msg_id
            payload = bytes(self.payload)
            self.reset()
            return (msg_id, payload, rx_chk)

        self.reset()
        return None


def decode_and_print(msg_id: int, payload: bytes) -> str:
    if msg_id == MSG_IMU_RAW and len(payload) == 12:
        ax = be_i16(payload, 0)
        ay = be_i16(payload, 2)
        az = be_i16(payload, 4)
        gx = be_i16(payload, 6)
        gy = be_i16(payload, 8)
        gz = be_i16(payload, 10)
        return (
            f"IMU ax={ax/1000.0:+.3f}g ay={ay/1000.0:+.3f}g az={az/1000.0:+.3f}g "
            f"gx={gx/10.0:+.1f}dps gy={gy/10.0:+.1f}dps gz={gz/10.0:+.1f}dps"
        )

    if msg_id == MSG_RPY and len(payload) == 6:
        r = be_i16(payload, 0)
        p = be_i16(payload, 2)
        y = be_i16(payload, 4)
        return f"RPY roll={r/100.0:+.2f} pitch={p/100.0:+.2f} yaw={y/100.0:+.2f}"

    if msg_id == MSG_PID and len(payload) == 6:
        kp = be_i16(payload, 0)
        ki = be_i16(payload, 2)
        kd = be_i16(payload, 4)
        return f"PID kp={kp/1000.0:.3f} ki={ki/1000.0:.3f} kd={kd/1000.0:.3f}"

    if msg_id == MSG_CMD and len(payload) == 12:
        kp = be_i16(payload, 0)
        ki = be_i16(payload, 2)
        kd = be_i16(payload, 4)
        r = be_i16(payload, 6)
        p = be_i16(payload, 8)
        y = be_i16(payload, 10)
        return (
            f"CMD kp={kp/1000.0:.3f} ki={ki/1000.0:.3f} kd={kd/1000.0:.3f} "
            f"roll_sp={r/100.0:+.2f} pitch_sp={p/100.0:+.2f} yawRate_sp={y/100.0:+.2f}"
        )

    return f"MSG 0x{msg_id:02X} len={len(payload)} payload={payload.hex()}"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM6", help="Serial port, e.g. COM6")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--print-every", type=float, default=1.0,
                    help="If >0, print at most this many seconds between prints (rate limit).")
    ap.add_argument("--max-len", type=int, default=128)
    ap.add_argument("--timeout", type=float, default=0.001)
    args = ap.parse_args()

    try:
        import serial  # type: ignore
    except Exception:
        print("pyserial not installed. Install with: pip install pyserial", file=sys.stderr)
        return 2

    ser = serial.Serial(args.port, args.baud, timeout=args.timeout)
    print(f"Listening on {args.port} @ {args.baud} ... (Ctrl+C to stop)")

    parser = Parser(max_len=args.max_len)
    stats = Stats(last_print_ts=time.time())

    try:
        while True:
            data = ser.read(256)
            if not data:
                # periodic status
                now = time.time()
                if now - stats.last_print_ts > 2.0:
                    print(
                        f"[stats] bytes={stats.bytes_in} ok={stats.frames_ok} bad_chk={stats.frames_bad_chk} "
                        f"bad_len={stats.frames_bad_len} resyncs={stats.resyncs}"
                    )
                    stats.last_print_ts = now
                continue

            for bb in data:
                stats.bytes_in += 1
                frame = parser.feed(bb, stats)
                if frame is None:
                    continue

                msg_id, payload, rx_chk = frame
                calc = xor_checksum(msg_id, len(payload), payload)
                if rx_chk != calc:
                    stats.frames_bad_chk += 1
                    # print one-line error with raw bytes for debug
                    print(
                        f"BAD_CHK id=0x{msg_id:02X} len={len(payload)} rx=0x{rx_chk:02X} calc=0x{calc:02X} "
                        f"payload={payload.hex()}"
                    )
                    continue

                stats.frames_ok += 1
                now = time.time()
                if args.print_every > 0 and (now - stats.last_print_ts) < args.print_every:
                    continue

                print(decode_and_print(msg_id, payload))
                stats.last_print_ts = now

    except KeyboardInterrupt:
        pass
    finally:
        try:
            ser.close()
        except Exception:
            pass

    print(
        f"Done. bytes={stats.bytes_in} ok={stats.frames_ok} bad_chk={stats.frames_bad_chk} "
        f"bad_len={stats.frames_bad_len} resyncs={stats.resyncs}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
