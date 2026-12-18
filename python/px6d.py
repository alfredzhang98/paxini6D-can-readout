#!/usr/bin/env python3
"""PaXini PX6D six-axis force/torque sensor over a Damiao USB2CAN adapter (CAN 2.0).

Protocol sources:
  * Sensor: PX6D user manual, section 5.4 CAN protocol (1 Mbps, default Device_id 0x7F)
  * Adapter: serial frames from Damiao's open-source driver DM_CAN.py (30 bytes sent / 16 bytes received)

Use in your own program:

    from px6d import PX6D
    with PX6D(rate=200) as sensor:
        for s in sensor.stream():
            print(s.t, s.wrench)      # Fx Fy Fz [N], Mx My Mz [N·m]

Command line (no GUI, handy for checking wiring):

    python px6d.py            print the six axis values
    python px6d.py --dump     print every CAN frame received
    python px6d.py --list     list serial ports
    python px6d.py --set-can  switch the sensor to CAN 2.0 / 1 Mbps (manual 5.5, needs a power cycle)

Data acquisition: first request automatic streaming; if no data arrives within 1 s, fall back to polling (command 05), measured at about 880 Hz.
"""
from __future__ import annotations

import argparse
import queue
import struct
import threading
import time
from collections import deque
from typing import Callable, Iterator, NamedTuple, Optional

import serial
from serial.tools import list_ports

AXES = ("Fx", "Fy", "Fz", "Mx", "My", "Mz")
FORCE_RANGE_N = 50.0     # PX6D-75 range
TORQUE_RANGE_NM = 2.0

DEFAULT_ID = 0x7F
DEFAULT_BAUD = 921600    # USB2CAN serial baud rate, not the CAN bit rate

CMD_SET_RATE = 0x02
CMD_STREAM_1K = 0x03
CMD_STOP = 0x04
CMD_SINGLE = 0x05
CMD_VERSION = 0x07
CMD_TARE = 0x10
# Manual 5.5 "Set CAN port parameters", provided by PaXini; the CANFD version is 11 01 00 01 03 01 00 00
SET_CAN_1M = bytes([0x11, 0x00, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00])


class CanFrame(NamedTuple):
    kind: int            # adapter status byte: 0x11 = bus data received
    can_id: int
    data: bytes


class Sample(NamedTuple):
    t: float             # time.perf_counter() when the host received it
    wrench: tuple        # (Fx, Fy, Fz, Mx, My, Mz)


# ---------------------------------------------------------------- USB2CAN serial frames

def encode_can_frame(can_id: int, data: bytes) -> bytes:
    """Standard data frame -> 30-byte USB2CAN serial packet."""
    if not 0 <= can_id <= 0x7FF or len(data) > 8:
        raise ValueError("Only standard frames with an 11-bit ID and at most 8 data bytes are supported")
    return (
        b"\x55\xAA\x1E\x03"                      # header, length 30, command 3: forward CAN frame
        + struct.pack("<II", 1, 10)              # send count, interval
        + b"\x00" + struct.pack("<I", can_id)    # standard frame, CAN ID
        + bytes([0, len(data), 0, 0])            # data frame, DLC, no ID/data auto-increment
        + data.ljust(8, b"\x00")
        + b"\x00"                                # checksum byte, not checked by the firmware
    )


class FrameParser:
    """Cut 16-byte receive packets out of the serial byte stream: AA cmd fmt id[4] data[8] 55."""

    SIZE = 16
    KINDS = frozenset((0x00, 0x01, 0x02, 0x03, 0x11, 0x12, 0x13, 0xEE))

    def __init__(self) -> None:
        self._buf = bytearray()
        self.skipped = 0         # bytes discarded while resynchronising

    def feed(self, chunk: bytes) -> list[CanFrame]:
        buf = self._buf
        buf += chunk
        frames, i = [], 0
        while len(buf) - i >= self.SIZE:
            if (buf[i] == 0xAA and buf[i + 15] == 0x55 and buf[i + 1] in self.KINDS):
                can_id = int.from_bytes(buf[i + 3:i + 7], "little")
                if can_id <= 0x1FFFFFFF:
                    frames.append(CanFrame(buf[i + 1], can_id, bytes(buf[i + 7:i + 15])))
                    i += self.SIZE
                    continue
            i += 1
            self.skipped += 1
        del buf[:i]
        return frames


# ---------------------------------------------------------------- PX6D protocol

class WrenchAssembler:
    """Assemble the 0x280/0x380/0x480 + id frames into one full six-axis sample; if a frame is missing, drop the whole group."""

    def __init__(self, device_id: int) -> None:
        self._ids = {base + device_id: n for n, base in enumerate((0x280, 0x380, 0x480))}
        self._parts: list[bytes] = []
        self.dropped = 0

    def feed(self, frame: CanFrame) -> Optional[tuple]:
        n = self._ids.get(frame.can_id)
        if n is None:
            return None
        if n != len(self._parts):
            self.dropped += 1
            self._parts = []
            if n != 0:
                return None
        self._parts.append(frame.data)
        if n != 2:
            return None
        raw = b"".join(self._parts)
        self._parts = []
        return struct.unpack("<6f", raw)


def parse_version(data: bytes) -> str:
    """New firmware replies 00 07 + 6 characters; the old manual says 00 + 7 characters."""
    text = data[2:] if data[1] == CMD_VERSION else data[1:]
    return text.rstrip(b"\x00").decode("ascii", "replace").strip()


def find_port() -> str:
    """Find the USB serial port; if there are several, do not guess, to avoid sending data to another device."""
    ports = [p for p in list_ports.comports() if p.vid is not None]
    if not ports:
        raise serial.SerialException("USB2CAN not found, please plug in the adapter")
    if len(ports) > 1:
        names = ", ".join(p.device for p in ports)
        raise serial.SerialException(f"Multiple USB serial ports found, specify one with --port: {names}")
    return ports[0].device


class PX6D:
    """A background thread handles connecting, reconnecting and receiving; the main thread gets samples with drain() or stream()."""

    def __init__(self, port: Optional[str] = None, rate: int = 200,
                 device_id: int = DEFAULT_ID, baud: int = DEFAULT_BAUD,
                 opener: Optional[Callable[[], object]] = None,
                 on_frame: Optional[Callable[[CanFrame], None]] = None,
                 auto_can: bool = True) -> None:
        if not 4 <= rate <= 1000:
            raise ValueError("rate must be between 4 and 1000 Hz")
        if not 0 <= device_id <= 0x7F:
            raise ValueError("device_id must be between 0x00 and 0x7F")
        self.port, self.baud, self.device_id = port, baud, device_id
        # The data field in the command is Freq/4, a single byte; 1000 Hz has its own command
        self.rate = rate if rate == 1000 else max(4, round(rate / 4) * 4)
        self._opener = opener or self._open_serial
        self._on_frame = on_frame
        # A sensor in CANFD mode answers commands but its 24-byte data frames are invisible to a
        # CAN 2.0 adapter. With auto_can, the switch command (manual 5.5) is sent before polling;
        # it is harmless when the sensor is already in CAN mode. The switch needs a power cycle.
        self.auto_can = auto_can
        self.can_switch_sent = False
        self._samples: deque[Sample] = deque(maxlen=20000)
        self._commands: queue.Queue = queue.Queue()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self.status = "Connecting..."
        self.streaming = False
        self.polling = False     # True: auto-streaming does not work, fall back to polling
        self.version = ""
        self.dropped = 0
        self.tare_count = 0      # number of tares confirmed by the sensor

    # -- public interface

    def start(self) -> "PX6D":
        self._thread = threading.Thread(target=self._run, name="px6d", daemon=True)
        self._thread.start()
        return self

    def close(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2)

    def __enter__(self) -> "PX6D":
        return self.start()

    def __exit__(self, *exc) -> None:
        self.close()

    def drain(self) -> list[Sample]:
        """Take all samples since the last call."""
        out = []
        while self._samples:
            out.append(self._samples.popleft())
        return out

    def stream(self) -> Iterator[Sample]:
        while not self._stop.is_set():
            yield from self.drain()
            time.sleep(0.002)

    def hardware_tare(self) -> None:
        """The sensor's own tare (zero) command 0x10; run it with no load applied."""
        if self.streaming:
            self._commands.put((CMD_TARE, 0x01))

    # -- background thread

    def _open_serial(self):
        return serial.Serial(self.port or find_port(), self.baud, timeout=0.002, write_timeout=1)

    def _send(self, link, cmd: int, value: int = 0) -> None:
        link.write(encode_can_frame(0x200 + self.device_id, bytes([cmd, value, 0, 0, 0, 0, 0, 0])))

    def _run(self) -> None:
        while not self._stop.is_set():
            link = None
            try:
                link = self._opener()
                self._session(link)
            except (serial.SerialException, OSError) as exc:
                self.status = str(exc)
            finally:
                self.streaming = False
                if link is not None:
                    try:
                        self._send(link, CMD_STOP)
                        link.flush()
                    except (serial.SerialException, OSError):
                        pass     # already unplugged
                    link.close()
            self._stop.wait(1.0)

    def _start_stream(self, link) -> None:
        if self.rate == 1000:
            self._send(link, CMD_STREAM_1K)
        else:
            self._send(link, CMD_SET_RATE, self.rate // 4)

    def _session(self, link) -> None:
        parser, assembler = FrameParser(), WrenchAssembler(self.device_id)
        name = getattr(link, "port", "")
        self.status = f"{name} opened, waiting for sensor data..."
        while not self._commands.empty():
            self._commands.get_nowait()

        self._send(link, CMD_STOP)
        time.sleep(0.05)
        link.reset_input_buffer()
        self.version = ""
        self._send(link, CMD_VERSION)
        time.sleep(0.05)         # let the version reply arrive first, then start the data stream
        self._start_stream(link)
        self.polling = False
        period = 1.0 / self.rate
        pending = None           # in polling mode, send time of the unanswered 05
        next_poll = last_data = time.perf_counter()
        adapter_error = ""

        while not self._stop.is_set():
            while not self._commands.empty():
                self._send(link, *self._commands.get_nowait())

            chunk = link.read(max(1, link.in_waiting))
            now = time.perf_counter()
            for frame in parser.feed(chunk):
                if self._on_frame:
                    self._on_frame(frame)
                if frame.kind != 0x11:
                    if frame.kind in (0x01, 0x02, 0xEE):
                        adapter_error = f"; adapter error 0x{frame.kind:02X}"
                    continue
                if frame.can_id == 0x180 + self.device_id:
                    self._handle_reply(frame.data)
                    continue
                wrench = assembler.feed(frame)
                if wrench is not None:
                    self._samples.append(Sample(now, wrench))
                    last_data, pending = now, None
                    self.can_switch_sent = False
                    self.streaming = True
                    self.status = f"{name} receiving" + (" (polling)" if self.polling else "")
            self.dropped = assembler.dropped

            if self.polling:
                if pending is not None and now - pending > 0.05:
                    pending = None                       # this frame was lost, move on to the next
                if pending is None and now >= next_poll:
                    self._send(link, CMD_SINGLE)
                    pending = now
                    next_poll = max(next_poll + period, now - period)
                if now - last_data > 2.0:
                    self.streaming = False
                    if self.can_switch_sent:
                        self.status = ("No force data: the sensor was most likely in CANFD mode and has now been "
                                       "switched to CAN 2.0 / 1 Mbps. Power-cycle the sensor (remove its 9-24 V supply "
                                       "for 3 s); it reconnects automatically")
                    else:
                        self.status = (f"Sensor online (firmware {self.version}) but no force data{adapter_error}. "
                                       "It may be in CANFD mode: run python px6d.py --set-can, then power-cycle the sensor")
                    return                               # reconnect and start over
            elif now - last_data > 1.0:
                self.streaming = False
                if self.version:
                    # Measured: in CAN mode this firmware acknowledges the streaming command but sends no data, so only polling works
                    self._send(link, CMD_STOP)
                    if self.auto_can:
                        link.write(encode_can_frame(0x200 + self.device_id, SET_CAN_1M))
                        self.can_switch_sent = True
                        time.sleep(0.05)
                    self.polling = True
                    next_poll = last_data = now
                else:
                    if self.can_switch_sent:
                        self.status = ("Waiting for the sensor: power-cycle it (remove its 9-24 V supply for 3 s) "
                                       "so the switch to CAN 2.0 takes effect")
                    else:
                        self.status = (f"{name} opened, but the sensor does not respond{adapter_error}. "
                                       "Check the 9-24 V supply, CANH/CANL, termination resistor and device ID, or power-cycle the sensor")
                    self._send(link, CMD_VERSION)
                    self._start_stream(link)
                    last_data = now

    def _handle_reply(self, data: bytes) -> None:
        if data[1] == CMD_TARE:
            if data[0] == 0:
                self.tare_count += 1
        elif data[1] == CMD_VERSION or data[1] >= 0x20:
            self.version = parse_version(data)


# ---------------------------------------------------------------- command line

def set_can_mode(port: Optional[str], baud: int, device_id: int) -> bool:
    """Send the switch command from manual 5.5 to set the sensor to CAN 2.0 / 1 Mbps. Takes effect after a power cycle."""
    with serial.Serial(port or find_port(), baud, timeout=0.01) as link:
        link.write(encode_can_frame(0x200 + device_id, SET_CAN_1M))
        parser, end = FrameParser(), time.time() + 0.5
        while time.time() < end:
            for f in parser.feed(link.read(256)):
                if f.can_id == 0x180 + device_id and f.data[1] == SET_CAN_1M[0]:
                    return f.data[0] == 0
    return False


def add_arguments(ap: argparse.ArgumentParser) -> None:
    ap.add_argument("--port", help="serial port, e.g. /dev/cu.usbmodemXXXX or COM3 (auto-detected by default)")
    ap.add_argument("--rate", type=int, default=200, help="streaming rate 4-1000 Hz (default 200)")
    ap.add_argument("--id", type=lambda s: int(s, 0), default=DEFAULT_ID, help="device ID (default 0x7F)")
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="USB serial baud rate (default 921600)")
    ap.add_argument("--no-auto-can", dest="auto_can", action="store_false",
                    help="do not send the CANFD-to-CAN switch command automatically")


def main() -> None:
    ap = argparse.ArgumentParser(description="PX6D command-line reader")
    add_arguments(ap)
    ap.add_argument("--dump", action="store_true", help="print every CAN frame")
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    ap.add_argument("--set-can", action="store_true", help="switch the sensor to CAN 2.0 / 1 Mbps and exit")
    args = ap.parse_args()

    if args.set_can:
        ok = set_can_mode(args.port, args.baud, args.id)
        print("Sensor acknowledged, power-cycle it before use" if ok else "No acknowledgement from the sensor, check the connection and retry")
        return

    if args.list:
        for p in list_ports.comports():
            print(f"{p.device}\t{p.description}\t{p.hwid}")
        return

    def dump(f: CanFrame) -> None:
        print(f"[0x{f.kind:02X}] 0x{f.can_id:03X}  {f.data.hex(' ')}")

    try:
        sensor = PX6D(args.port, args.rate, args.id, args.baud, on_frame=dump if args.dump else None,
                      auto_can=args.auto_can)
    except ValueError as exc:
        ap.error(str(exc))
    with sensor:
        last_status = ""
        try:
            while True:
                time.sleep(0.1)
                if sensor.status != last_status:
                    last_status = sensor.status
                    print(f"# {last_status}")
                samples = sensor.drain()
                if samples and not args.dump:
                    print("  ".join(f"{n}={v:+8.3f}" for n, v in zip(AXES, samples[-1].wrench)))
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
