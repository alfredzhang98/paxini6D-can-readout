"""Simulated "USB2CAN + PX6D": replies at the serial byte level so --demo and the tests exercise the full communication code."""
from __future__ import annotations

import math
import random
import struct
import time


def rx_packet(can_id: int, data: bytes, kind: int = 0x11) -> bytes:
    return bytes([0xAA, kind, len(data)]) + struct.pack("<I", can_id) + data.ljust(8, b"\0") + b"\x55"


class FakeAdapter:
    port = "simulated device"

    def __init__(self, device_id: int = 0x7F, stream_works: bool = True, fd_mode: bool = False) -> None:
        self.device_id = device_id
        # fd_mode: data frames are CANFD and invisible to the adapter; a 05 request then leaves the
        # sensor off the bus until power_cycle(), as measured on the real sensor.
        self.fd_mode = fd_mode
        self.hung = False
        self._fd_after_reboot = fd_mode
        self.stream_works = stream_works     # Measured on the user's L1.0.1: streaming command is acknowledged but no data is sent
        self._out = bytearray()
        self._rate = 0
        self._t0 = self._next = time.perf_counter()
        self.commands: list[tuple[int, int]] = []

    # -- interface with the same names as serial.Serial

    def write(self, packet: bytes) -> int:
        assert len(packet) == 30 and packet[:4] == b"\x55\xAA\x1E\x03"
        can_id = struct.unpack_from("<I", packet, 13)[0]
        if can_id == 0x200 + self.device_id:
            self._command(packet[21], packet[22])
        return len(packet)

    @property
    def in_waiting(self) -> int:
        self._generate()
        return len(self._out)

    def read(self, n: int) -> bytes:
        self._generate()
        if not self._out:
            time.sleep(0.002)
            self._generate()
        chunk = bytes(self._out[:n])
        del self._out[:n]
        return chunk

    def reset_input_buffer(self) -> None:
        self._out.clear()

    def flush(self) -> None:
        pass

    def close(self) -> None:
        self._rate = 0

    # -- sensor behaviour

    def power_cycle(self) -> None:
        self.fd_mode = self._fd_after_reboot
        self.hung = False
        self._rate = 0

    def _command(self, cmd: int, value: int) -> None:
        if self.hung:
            return
        self.commands.append((cmd, value))
        if cmd == 0x11:
            self._fd_after_reboot = value == 0x01   # byte 1: 0 = CAN 2.0, 1 = CANFD
        if self.fd_mode and cmd in (0x02, 0x03, 0x05):
            if cmd == 0x05:
                self.hung = True
                return
        elif cmd == 0x02 and self.stream_works:
            self._rate = value * 4
        elif cmd == 0x03 and self.stream_works:
            self._rate = 1000
        elif cmd == 0x05:
            self._emit(time.perf_counter())
            return
        elif cmd == 0x04:
            self._rate = 0
        self._next = time.perf_counter()
        body = b"v0.1.1" if cmd == 0x07 else bytes(6)
        self._out += rx_packet(0x180 + self.device_id, bytes([0, cmd]) + body)

    def _generate(self) -> None:
        now = time.perf_counter()
        while self._rate and self._next <= now:
            self._emit(self._next)
            self._next += 1 / self._rate

    def _emit(self, t: float) -> None:
        raw = struct.pack("<6f", *self.wrench(t - self._t0))
        for k, base in enumerate((0x280, 0x380, 0x480)):
            self._out += rx_packet(base + self.device_id, raw[8 * k:8 * k + 8])

    @staticmethod
    def wrench(t: float) -> tuple:
        mag = 18 + 10 * math.sin(0.5 * t)
        az, el = 0.9 * t, 0.9 * math.sin(0.37 * t)
        f = (mag * math.cos(el) * math.cos(az), mag * math.cos(el) * math.sin(az), mag * math.sin(el))
        r = (0.02, -0.015, 0.04)        # force applied off-origin, producing a moment r x F
        m = (r[1] * f[2] - r[2] * f[1], r[2] * f[0] - r[0] * f[2], r[0] * f[1] - r[1] * f[0])
        return tuple(v + random.gauss(0, 0.05) for v in f) + tuple(v + random.gauss(0, 0.003) for v in m)
