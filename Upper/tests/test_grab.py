"""Statistics and CSV output of msupper.grab."""

import csv
import tempfile
import unittest
from pathlib import Path

import numpy as np

from msupper.capture import Capture
from msupper.grab import summarize, write_csv

PERIOD_S = 50e-6
TRIGGER = 4


def _capture():
    # ia: 0.0 before the trigger, 1.0 after; vbus: constant 12.0
    ia = np.where(np.arange(10) >= TRIGGER, 1.0, 0.0)
    vbus = np.full(10, 12.0)
    t = (np.arange(10) - TRIGGER) * PERIOD_S
    return Capture(cap_id=3, names=("ia", "vbus"), period_s=PERIOD_S, trigger=TRIGGER, t=t,
                   values=np.vstack((ia, vbus)))


class SummarizeTest(unittest.TestCase):
    def test_whole_and_pre_trigger(self):
        ia, vbus = summarize(_capture())
        self.assertEqual(ia["name"], "ia")
        self.assertAlmostEqual(ia["mean"], 0.6)
        self.assertEqual((ia["min"], ia["max"]), (0.0, 1.0))
        self.assertEqual((ia["pre_mean"], ia["pre_std"]), (0.0, 0.0))
        self.assertEqual((vbus["mean"], vbus["std"]), (12.0, 0.0))

    def test_trigger_at_zero_uses_all_points(self):
        cap = _capture()
        cap = Capture(cap.cap_id, cap.names, cap.period_s, 0, cap.t, cap.values)
        self.assertAlmostEqual(summarize(cap)[0]["pre_mean"], 0.6)


class CsvTest(unittest.TestCase):
    def test_header_time_and_values(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "c.csv"
            write_csv(_capture(), path)
            with open(path, newline="") as f:
                rows = list(csv.reader(f))
        self.assertEqual(rows[0], ["t_ms", "ia", "vbus"])
        self.assertEqual(len(rows), 11)
        self.assertEqual(rows[1 + TRIGGER], ["0.000", "1", "12"])
        self.assertEqual(rows[1][0], "-0.200")


if __name__ == "__main__":
    unittest.main()
