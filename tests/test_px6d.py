"""Run with: python -m unittest discover -s tests  (no hardware needed)."""
import os
import struct
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "python"))

from px6d import PX6D, CanFrame, FrameParser, WrenchAssembler, encode_can_frame, parse_version
from px6d_sim import FakeAdapter, rx_packet

# Data example from manual 5.2.2, item 3
MANUAL_PAYLOAD = bytes.fromhex("00007041 00000041 00004040 0000A040 0000B041 0000803F")
MANUAL_WRENCH = (15.0, 8.0, 3.0, 5.0, 22.0, 1.0)


def wait_for(cond, timeout=4.0):
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


class Protocol(unittest.TestCase):
    def test_encode_matches_damiao_driver_template(self):
        # DM_CAN.py send_data_frame template, filled in with ID 0x27F and the manual's "1 kHz auto-streaming" command
        want = bytearray([0x55, 0xAA, 0x1E, 3, 1, 0, 0, 0, 0x0A, 0, 0, 0, 0, 0, 0, 0, 0, 0, 8, 0, 0] + [0] * 9)
        want[13], want[14], want[21] = 0x7F, 0x02, 0x03
        self.assertEqual(encode_can_frame(0x27F, bytes([3, 0, 0, 0, 0, 0, 0, 0])), bytes(want))

    def test_manual_example_split_at_every_byte(self):
        stream = b"".join(rx_packet(i, MANUAL_PAYLOAD[8 * k:8 * k + 8])
                          for k, i in enumerate((0x2FF, 0x3FF, 0x4FF)))
        parser, asm = FrameParser(), WrenchAssembler(0x7F)
        out = [w for b in stream for f in parser.feed(bytes([b])) if (w := asm.feed(f))]
        self.assertEqual(out, [MANUAL_WRENCH])

    def test_resync_after_garbage(self):
        parser = FrameParser()
        frames = parser.feed(b"\xAA\x11\x08\x00\x55" + rx_packet(0x2FF, b"12345678") * 2)
        self.assertEqual([f.can_id for f in frames], [0x2FF, 0x2FF])
        self.assertEqual(parser.skipped, 5)

    def test_missing_frame_never_mixes_samples(self):
        asm = WrenchAssembler(0x7F)
        parts = [CanFrame(0x11, i, struct.pack("<2f", k, k)) for k, i in enumerate((0x2FF, 0x3FF, 0x4FF))]
        out = [asm.feed(f) for f in (parts[0], parts[2], *parts)]
        self.assertEqual([w for w in out if w], [(0, 0, 1, 1, 2, 2)])
        self.assertEqual(asm.dropped, 1)

    def test_version_both_manuals(self):
        self.assertEqual(parse_version(bytes.fromhex("00077630 2E312E31")), "v0.1.1")
        self.assertEqual(parse_version(bytes.fromhex("00565F31 2E302E30")), "V_1.0.0"[:7])


class Session(unittest.TestCase):
    def test_stream_tare_and_stop(self):
        fake = FakeAdapter()
        sensor = PX6D(rate=1000, opener=lambda: fake).start()
        self.assertTrue(wait_for(lambda: sensor.streaming))
        sensor.drain()
        time.sleep(1.0)
        self.assertAlmostEqual(len(sensor.drain()), 1000, delta=100)
        self.assertEqual((sensor.version, sensor.dropped), ("v0.1.1", 0))
        sensor.hardware_tare()
        self.assertTrue(wait_for(lambda: sensor.tare_count == 1))
        sensor.close()
        self.assertEqual(fake.commands[-1], (0x04, 0))

    def test_falls_back_to_polling(self):
        fake = FakeAdapter(stream_works=False)  # matches the real L1.0.1 unit
        with PX6D(rate=200, opener=lambda: fake) as sensor:
            self.assertTrue(wait_for(lambda: sensor.streaming))
            self.assertTrue(sensor.polling)
            sensor.drain()
            time.sleep(1.0)
            self.assertAlmostEqual(len(sensor.drain()), 200, delta=25)
        self.assertIn((0x02, 50), fake.commands)

    def test_stream_preferred_when_it_works(self):
        fake = FakeAdapter()
        with PX6D(rate=100, opener=lambda: fake) as sensor:
            self.assertTrue(wait_for(lambda: sensor.streaming))
            self.assertFalse(sensor.polling)

    def test_reports_online_without_data(self):
        class Mute(FakeAdapter):              # commands are acknowledged, but no data frames
            def _generate(self):
                pass

            def _emit(self, t):
                pass
        with PX6D(opener=Mute) as sensor:
            self.assertTrue(wait_for(lambda: "no force data" in sensor.status.lower(), timeout=6))

    def test_auto_switch_from_canfd(self):
        fake = FakeAdapter(stream_works=False, fd_mode=True)
        with PX6D(rate=200, opener=lambda: fake) as sensor:
            self.assertTrue(wait_for(lambda: "Power-cycle the sensor" in sensor.status, timeout=6))
            self.assertIn((0x11, 0x00), fake.commands)
            self.assertFalse(sensor.streaming)
            fake.power_cycle()
            self.assertTrue(wait_for(lambda: sensor.streaming, timeout=6))
            self.assertTrue(sensor.polling)

    def test_auto_switch_can_be_disabled(self):
        fake = FakeAdapter(stream_works=False)
        with PX6D(opener=lambda: fake, auto_can=False) as sensor:
            self.assertTrue(wait_for(lambda: sensor.streaming))
        self.assertNotIn(0x11, [c for c, _ in fake.commands])

    def test_reconnects_after_unplug(self):
        class Unplugged(FakeAdapter):
            def read(self, n):
                raise OSError("Device not configured")
        links = [Unplugged(), FakeAdapter()]
        with PX6D(opener=lambda: links.pop(0)) as sensor:
            self.assertTrue(wait_for(lambda: sensor.streaming))


if __name__ == "__main__":
    unittest.main()
