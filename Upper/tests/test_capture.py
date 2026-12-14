"""Capture frames (CAP_META / CAP_DATA) and their assembly."""

import unittest

import numpy as np

from msupper.capture import CaptureAssembler
from msupper.protocol import (CaptureDataFrame, CaptureMetaFrame, FrameParser, encode_cap_data,
                              encode_cap_meta, encode_data)

NAMES = ("u", "i")
SCALES = (0.001, 0.0001)
SAMPLES = 50
TRIGGER = 10
PER_FRAME = 20


def _raw():
    # u: 0 before the trigger, 1000 steps after; i: sample index
    u = np.where(np.arange(SAMPLES) >= TRIGGER, 1000, 0)
    i = np.arange(SAMPLES)
    return np.column_stack((u, i)).astype(np.int16)


def _frames(cap_id=7, order=None):
    raw = _raw()
    out = [encode_cap_meta(cap_id, 50, SAMPLES, TRIGGER, SCALES, NAMES)]
    starts = list(range(0, SAMPLES, PER_FRAME))
    for first in (order or starts):
        chunk = raw[first:first + PER_FRAME]
        out.append(encode_cap_data(cap_id, first, chunk.ravel().tolist()))
    return out


class CaptureTest(unittest.TestCase):
    def test_parse_frames(self):
        frames = FrameParser().feed(b"".join(_frames()))
        self.assertIsInstance(frames[0], CaptureMetaFrame)
        self.assertEqual(frames[0].names, NAMES)
        self.assertEqual(frames[0].trigger, TRIGGER)
        self.assertAlmostEqual(frames[0].scales[1], 0.0001, places=7)
        self.assertIsInstance(frames[1], CaptureDataFrame)
        self.assertEqual(len(frames), 1 + 3)

    def test_assemble_scaled_values_and_time(self):
        caps = CaptureAssembler().feed(FrameParser().feed(b"".join(_frames())))
        self.assertEqual(len(caps), 1)
        cap = caps[0]
        self.assertEqual(cap.values.shape, (2, SAMPLES))
        self.assertAlmostEqual(cap.t[TRIGGER], 0.0)
        self.assertAlmostEqual(cap.t[1] - cap.t[0], 50e-6)
        self.assertAlmostEqual(cap.channel("u")[TRIGGER], 1.0)
        self.assertAlmostEqual(cap.channel("u")[TRIGGER - 1], 0.0)
        self.assertAlmostEqual(cap.channel("i")[49], 0.0049)

    def test_out_of_order_and_mixed_with_stream(self):
        stream = encode_data(1, [0.5])
        parts = _frames(order=[40, 0, 20])
        data = parts[0] + stream + parts[1] + parts[2] + stream + parts[3]
        caps = CaptureAssembler().feed(FrameParser().feed(data))
        self.assertEqual(len(caps), 1)
        self.assertAlmostEqual(caps[0].channel("i")[45], 0.0045)

    def test_incomplete_and_orphans(self):
        asm = CaptureAssembler()
        first = _frames(cap_id=1)
        asm.feed(FrameParser().feed(b"".join(first[:2])))          # meta + one chunk
        caps = asm.feed(FrameParser().feed(b"".join(_frames(cap_id=2))))
        self.assertEqual([c.cap_id for c in caps], [2])
        self.assertEqual(asm.incomplete, 1)
        asm.feed(FrameParser().feed(first[2]))                     # late chunk of capture 1
        self.assertEqual(asm.orphan_frames, 1)


if __name__ == "__main__":
    unittest.main()
