"""Store sizing, overview and recording round trip."""

import tempfile
import unittest
from pathlib import Path

import numpy as np

from msupper.protocol import DataFrame, MetaFrame, encode_data, encode_meta
from msupper.recording import Recorder, read_recording
from msupper.store import MIN_CAPACITY, SampleStore, sample_at


def _fill(store, n, start=0, names=("a", "b"), period_us=1000):
    store.set_meta(MetaFrame(period_us, names))
    store.add([DataFrame(s, (float(s), -float(s))) for s in range(start, start + n)])


class StoreSizingTest(unittest.TestCase):
    def test_capacity_follows_duration_and_period(self):
        store = SampleStore(duration_s=60.0)
        _fill(store, 10, period_us=1000)
        self.assertEqual(store.capacity_info().capacity, 60_000)
        store.set_duration(120.0)
        self.assertEqual(store.capacity_info().capacity, 120_000)
        self.assertEqual(store.size(), 10)          # data kept across the resize

    def test_memory_limit_caps_capacity(self):
        store = SampleStore(duration_s=3600.0, memory_limit=1_600_000)
        _fill(store, 1, period_us=50)
        info = store.capacity_info()
        self.assertTrue(info.limited)
        self.assertEqual(info.capacity, 1_600_000 // 16)   # 8 B time + 2 x 4 B values

    def test_shrink_keeps_newest(self):
        store = SampleStore(duration_s=60.0)
        _fill(store, 25_000)
        store.set_duration(1.0)                        # below the minimum: MIN_CAPACITY
        t, v = store.window(None)
        self.assertEqual(len(t), MIN_CAPACITY)
        self.assertEqual(v[0, -1], 24_999.0)

    def test_window_copies_only_the_tail(self):
        store = SampleStore(capacity=1000)
        _fill(store, 2500)
        t, v = store.window(0.010)
        self.assertEqual(list(v[0]), [float(s) for s in range(2489, 2500)])

    def test_overview_envelope(self):
        store = SampleStore(capacity=1000)
        _fill(store, 1500)                              # ring has wrapped
        t, v = store.overview(points=50)
        full_t, full_v = store.window(None)
        self.assertAlmostEqual(v[0].min(), full_v[0].min())
        self.assertAlmostEqual(v[0].max(), full_v[0].max())
        self.assertTrue(np.all(np.diff(t) >= 0))
        self.assertLess(len(t), 200)


class SampleAtTest(unittest.TestCase):
    def test_nearest_sample_and_outside(self):
        t = np.array([0.0, 0.01, 0.02, 0.05])
        v = np.array([[1.0, 2.0, 3.0, 4.0]], dtype=np.float32)
        self.assertEqual(sample_at(t, v, 0.004)[0], 1.0)
        self.assertEqual(sample_at(t, v, 0.006)[0], 2.0)
        self.assertEqual(sample_at(t, v, 0.04)[0], 4.0)   # across a drop gap
        self.assertEqual(sample_at(t, v, 0.05)[0], 4.0)
        self.assertIsNone(sample_at(t, v, -0.001))
        self.assertIsNone(sample_at(t, v, 0.051))
        self.assertIsNone(sample_at(np.empty(0), np.empty((1, 0)), 0.0))


class RecordingTest(unittest.TestCase):
    def test_round_trip_with_meta_prefix_and_partial_frame(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "r.msrec"
            rec = Recorder()
            rec.start(path, {"source": "test"}, encode_meta(2000, ["x"]))
            stream = b"".join(encode_data(s, [s * 0.5]) for s in range(100, 200))
            rec.write(stream[5:3000], "[ 1.000] I/system: alive\r\n")   # starts mid-frame
            rec.write(stream[3000:])
            rec.stop()
            r = read_recording(path)
            self.assertEqual(r.names, ("x",))
            self.assertAlmostEqual(r.period_s, 0.002)
            self.assertEqual(r.header["source"], "test")
            self.assertEqual(len(r.t), 99)              # first frame was cut
            self.assertAlmostEqual(r.t[-1], 98 * 0.002)
            self.assertEqual(r.values[0, -1], 99.5)
            self.assertIn("alive", path.with_suffix(".log").read_text())


if __name__ == "__main__":
    unittest.main()
