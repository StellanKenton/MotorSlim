"""Protocol and store tests: python -m unittest discover -s tests"""

import struct
import unittest

from msupper.protocol import (DataFrame, FrameParser, MetaFrame, crc16, encode_data,
                              encode_meta)
from msupper.store import SampleStore


class ProtocolTest(unittest.TestCase):
    def test_crc_check_value(self):
        self.assertEqual(crc16(b"123456789"), 0x29B1)

    def test_doc_example(self):
        frame = encode_data(1, [0.5, -1.0])
        self.assertEqual(frame[:16].hex(" "), "a5 5a 01 0c 01 00 00 00 00 00 00 3f 00 00 80 bf")
        self.assertEqual(len(frame), 18)

    def test_roundtrip_split_and_garbage(self):
        stream = b"\x00\xa5\x13" + encode_meta(10000, ["theta", "da"]) + b"\xa5" \
            + encode_data(7, [1.0, 2.0]) + encode_data(8, [3.0, 4.0])
        parser = FrameParser()
        frames = []
        for i in range(0, len(stream), 3):
            frames += parser.feed(stream[i:i + 3])
        self.assertEqual(frames[0], MetaFrame(10000, ("theta", "da")))
        self.assertEqual(frames[1], DataFrame(7, (1.0, 2.0)))
        self.assertEqual(frames[2], DataFrame(8, (3.0, 4.0)))
        self.assertEqual(parser.stats.frames, 3)

    def test_crc_error_resyncs(self):
        bad = bytearray(encode_data(1, [1.0]))
        bad[6] ^= 0xFF
        parser = FrameParser()
        frames = parser.feed(bytes(bad) + encode_data(2, [5.0]))
        self.assertEqual(frames, [DataFrame(2, (5.0,))])
        self.assertEqual(parser.stats.crc_errors, 1)

    def test_unknown_type_skipped(self):
        body = bytes((0x7F, 1, 0x55))
        frame = b"\xa5\x5a" + body + struct.pack("<H", crc16(body))
        self.assertEqual(FrameParser().feed(frame + encode_data(3, [1.0])), [DataFrame(3, (1.0,))])


class StoreTest(unittest.TestCase):
    def test_drops_and_time_axis(self):
        store = SampleStore(capacity=100)
        store.set_meta(MetaFrame(1000, ("a",)))
        store.add([DataFrame(s, (float(s),)) for s in (0, 1, 2, 5, 6)])
        t, v = store.window(None)
        self.assertEqual(store.stats().dropped, 2)
        self.assertAlmostEqual(t[-1], 0.006)
        self.assertEqual(list(v[0]), [0.0, 1.0, 2.0, 5.0, 6.0])

    def test_seq_wrap_is_not_reset(self):
        store = SampleStore(capacity=10)
        store.set_meta(MetaFrame(1000, ("a",)))
        store.add([DataFrame(0xFFFFFFFF, (1.0,)), DataFrame(0, (2.0,))])
        self.assertEqual(store.stats().resets, 0)
        self.assertEqual(store.stats().dropped, 0)

    def test_mcu_reset_clears(self):
        store = SampleStore(capacity=10)
        store.set_meta(MetaFrame(1000, ("a",)))
        store.add([DataFrame(500, (1.0,)), DataFrame(501, (1.0,)), DataFrame(0, (9.0,))])
        t, v = store.window(None)
        self.assertEqual(store.stats().resets, 1)
        self.assertEqual(list(v[0]), [9.0])

    def test_ring_wraps_and_window(self):
        store = SampleStore(capacity=8)
        store.set_meta(MetaFrame(1000, ("a",)))
        store.add([DataFrame(s, (float(s),)) for s in range(20)])
        t, v = store.window(0.003)
        self.assertEqual(list(v[0]), [16.0, 17.0, 18.0, 19.0])

    def test_count_mismatch_dropped(self):
        store = SampleStore(capacity=8)
        store.set_meta(MetaFrame(1000, ("a", "b")))
        store.add([DataFrame(0, (1.0,))])
        self.assertEqual(store.stats().mismatched, 1)


if __name__ == "__main__":
    unittest.main()
