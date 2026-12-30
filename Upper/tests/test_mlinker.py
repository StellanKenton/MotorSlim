"""Mlinker: commands, firmware answers, speed and position from theta_e, safe disconnect."""

import math
import os
import time
import unittest

import numpy as np

from mlinker.motorcmd import (MODE_POSITION, MODE_SPEED, Accepted, BusVoltage, Cleared, Failed,
                              LogParser, OtherMode, Refused, Running, State, fault_text, parse_line,
                              start_commands, target_command)
from mlinker.sim import SimTransport
from mlinker.tracker import (CHANNELS, ELEC_TURN_DEG, HALF_WINDOW, POLE_PAIRS, MotorStore,
                             RotorTracker, TappedTransport)
from mlinker.waves import envelope
from msupper.protocol import DataFrame, FrameParser, MetaFrame

SPEED, SPEED_REF, POS, POS_REF = (CHANNELS.index(n) for n in ("speed", "speed_ref", "pos", "pos_ref"))
DEG_PER_MS_300RPM = 1.8


def theta_e(mech_deg):
    """Never exactly 0, which means "no angle" on the wire."""
    return math.radians((mech_deg * POLE_PAIRS) % 360.0) or 1e-6


class Rotor:
    """Feeds a tracker one frame per ms, or skips frames."""

    def __init__(self, tracker, angle=20.0):
        self.tracker = tracker
        self.angle = angle
        self.seq = 100
        self.rows = {}

    def run(self, frames, rpm=0.0, drive=True, lost=False):
        for _ in range(frames):
            self.seq += 1
            self.angle += rpm * 6.0 / 1000.0
            if lost:
                continue
            row = self.tracker.feed(self.seq, theta_e(self.angle), 0.03, 0.0, 1.0 if drive else 0.0, 0.0)
            if row is not None:
                self.rows[row[0]] = row[1]
        return self

    @property
    def last(self):
        return self.rows[max(self.rows)]


class CommandTest(unittest.TestCase):
    def test_start_sets_the_limits_first(self):
        self.assertEqual(start_commands(MODE_SPEED, -300, 100, 5000, 10), ["motor limit 100 5000", "motor speed -300 10"])
        self.assertEqual(start_commands(MODE_POSITION, 90, 120, 5000, 10), ["motor limit 120 5000", "motor pos 90"])

    def test_new_target_has_no_bandwidth(self):
        # The firmware refuses a bandwidth while the loop runs
        self.assertEqual(target_command(MODE_SPEED, 500), "motor speed 500")

    def test_out_of_range_is_never_sent(self):
        for args in ((MODE_SPEED, 701, 100, 5000, 10), (MODE_POSITION, -3601, 100, 5000, 10),
                     (MODE_SPEED, 0, 301, 5000, 10), (MODE_SPEED, 0, 100, 999, 10), (MODE_SPEED, 0, 100, 5000, 21)):
            with self.assertRaises(ValueError):
                start_commands(*args)


class LogTest(unittest.TestCase):
    """Lines in the wording of motordebug.c and motorreport.c."""

    def test_events(self):
        cases = {
            "[   12.345] I/motor: speed target -300 rpm, until stop or a trip": Accepted(MODE_SPEED, -300),
            "[   12.345] I/motor: position target 90 deg from the start angle, until stop or a trip": Accepted(MODE_POSITION, 90),
            "[   12.345] I/motor: torque requested: iq 50 mA at 500 Hz until stop, a trip or 10 s": OtherMode(),
            "[   12.345] I/motorctrl: state=FAULT fault=0x100 feedforward=on lead=on": State("FAULT", 0x100),
            "[   12.345] I/motorctrl: speed target=300 command=250 measured=248 rpm, iq reference=80 mA": Running(MODE_SPEED, 300, 248.0),
            "[   12.345] I/motorctrl: position target=90000 plan=90000 measured=89912 mdeg, iq reference=-3 mA": Running(MODE_POSITION, 90, 89.912),
            "[   12.345] I/motor: VBUS=11964 mV": BusVoltage(11.964),
            "[   12.345] I/motorctrl: fault cleared to IDLE": Cleared(),
            "[   12.345] W/motorctrl: start given up after 1000 ms, back to IDLE": Refused("start given up after 1000 ms, back to IDLE", True),
            "[   12.345] W/motor: speed 300 10 rejected: AS5600 offline or stale (MOTORCTRL -23)": Refused("speed 300 10 rejected: AS5600 offline or stale", True),
            "[   12.345] W/motorctrl: clear rejected: VBUS < 11.500 V": Refused("clear rejected: VBUS < 11.500 V"),
            "[   12.345] W/console: command failed: motor speed 9999": Failed("command failed: motor speed 9999"),
            "[   12.345] I/motorctrl: speed loop: iq limit 100 mA, ramp 5000 rpm/s": None,
            "[   12.345] I/motorctrl: last trip=0x100 VBUS=11964 mV capture=triggered (1)": None,
        }
        for line, event in cases.items():
            self.assertEqual(parse_line(line), event, line)

    def test_text_cut_anywhere(self):
        text = "[ 1.0] I/motor: speed target 300 rpm, until stop or a trip\r\n[ 1.0] I/motor: VBUS=12000 mV\r\n"
        for cut in range(len(text)):
            parser = LogParser()
            self.assertEqual(parser.feed(text[:cut]) + parser.feed(text[cut:]), [Accepted(MODE_SPEED, 300), BusVoltage(12.0)])

    def test_fault_bits(self):
        self.assertIn("超速", fault_text(0x100))
        self.assertIn("没有有效转子角", fault_text(0x80))


class TrackerTest(unittest.TestCase):
    def test_speed_and_sign(self):
        for rpm in (300, -700, 5):
            rotor = Rotor(RotorTracker()).run(50).run(200, rpm)
            self.assertAlmostEqual(rotor.last[SPEED], rpm, places=3)

    def test_speed_has_no_lag(self):
        # A ramp of 5 rpm per ms: the output belongs to the frame it is stamped with
        rotor = Rotor(RotorTracker()).run(20)
        start = rotor.seq
        for ms in range(1, 101):
            rotor.run(1, 5.0 * ms)
        self.assertAlmostEqual(rotor.rows[start + 50][SPEED], 252.5, delta=0.1)

    def _position_run(self, started=True):
        """RUN begins with one frame at rest, that angle is 0."""
        tracker = RotorTracker()
        rotor = Rotor(tracker).run(50, drive=False)
        tracker.set_target(MODE_POSITION, 3600)
        rotor.run(60, drive=False)
        return tracker, rotor.run(1) if started else rotor

    def test_zero_is_the_start_of_run(self):
        tracker, rotor = self._position_run()
        rotor.run(200, 300)
        self.assertAlmostEqual(rotor.last[POS], (200 - HALF_WINDOW) * DEG_PER_MS_300RPM, places=3)
        self.assertEqual(rotor.last[POS_REF], 3600.0)

    def test_new_start_counts_from_zero_again(self):
        tracker, rotor = self._position_run()
        rotor.run(200, 300).run(50).run(50, drive=False)
        tracker.set_target(MODE_POSITION, 0)
        rotor.run(60, drive=False).run(50)
        self.assertAlmostEqual(rotor.last[POS], 0.0, places=6)

    def test_short_gap_is_bridged(self):
        tracker, rotor = self._position_run()
        # 700 rpm: 294 electrical degrees in 10 ms, only the predicted angle resolves the turn
        rotor.run(100, 700).run(9, 700, lost=True).run(91, 700)
        self.assertTrue(tracker.verified)
        self.assertAlmostEqual(rotor.last[POS], (200 - HALF_WINDOW) * 4.2, places=3)

    def test_long_gap_hides_the_position_until_confirmed(self):
        tracker, rotor = self._position_run()
        # The rotor brakes, turns back and stops while nobody listens
        rotor.run(300, 300).run(100, 300, lost=True).run(80, -250, lost=True).run(50)
        self.assertTrue(math.isnan(rotor.last[POS]))
        self.assertFalse(tracker.needs_check)       # Not at rest for long enough
        rotor.run(100)
        self.assertTrue(tracker.needs_check)
        truth = 400 * DEG_PER_MS_300RPM - 80 * 1.5
        self.assertTrue(tracker.correct(truth + 0.4))   # Sensor noise in the answer
        rotor.run(20)
        self.assertAlmostEqual(rotor.last[POS], truth, places=3)

    def test_no_correction_while_turning(self):
        tracker, rotor = self._position_run()
        rotor.run(100, 300).run(50, 300, lost=True).run(300, 300)
        self.assertFalse(tracker.needs_check)
        self.assertFalse(tracker.correct(0.0))

    def test_start_inside_a_gap_takes_the_whole_answer(self):
        tracker, rotor = self._position_run(started=False)
        rotor.run(200, 100, lost=True).run(150)
        self.assertFalse(tracker.zero_known)
        self.assertTrue(tracker.correct(77.7))
        rotor.run(20)
        self.assertAlmostEqual(rotor.last[POS], 77.7, places=3)

    def test_restart_inside_a_gap_is_not_rounded_to_turns(self):
        tracker, rotor = self._position_run()
        rotor.run(100, 100).run(200, lost=True).run(150)
        shown = tracker._angle - tracker._zero
        self.assertTrue(tracker.correct(shown + 0.5 * ELEC_TURN_DEG))
        rotor.run(20)
        self.assertAlmostEqual(rotor.last[POS], shown + 0.5 * ELEC_TURN_DEG, places=3)

    def test_speed_survives_a_long_gap(self):
        tracker = RotorTracker()
        rotor = Rotor(tracker).run(50, drive=False)
        tracker.set_target(MODE_SPEED, 500)
        rotor.run(50, 500)
        before = rotor.seq
        rotor.run(900, -500, lost=True).run(40, -500)
        for seq, row in rotor.rows.items():
            # Right up to the gap on both sides: no speed is taken across it
            if seq > before - 20 and not math.isnan(row[SPEED]):
                self.assertAlmostEqual(row[SPEED], 500 if seq <= before else -500, places=3)
        self.assertTrue(math.isnan(rotor.last[POS]))    # The speed loop has no zero angle

    def test_lost_sensor_is_not_a_turn_to_zero(self):
        tracker, rotor = self._position_run()
        rotor.run(30)
        tracker.feed(rotor.seq + 1, 0.0, 0.0, 0.0, 1.0, 0.0)
        self.assertFalse(tracker.sensor_ok)
        rotor.seq += 1
        rotor.run(30)
        self.assertTrue(all(abs(r[SPEED]) < 1e-6 for r in rotor.rows.values() if not math.isnan(r[SPEED])))
        self.assertAlmostEqual(rotor.last[POS], 0.0, places=6)

    def test_mcu_reset_starts_over(self):
        tracker, rotor = self._position_run()
        rotor.run(100, 300)
        rotor.seq = 0
        rotor.run(1, drive=False)
        self.assertIsNone(tracker.mode)
        self.assertFalse(tracker.active)


class EnvelopeTest(unittest.TestCase):
    def test_a_single_sample_spike_survives(self):
        t = np.arange(20000) * 1e-3
        v = np.zeros((2, 20000), dtype=np.float32)
        v[1, 12345] = 80.0
        slim_t, slim_v = envelope(t, v, 1000)
        self.assertLess(len(slim_t), 2100)
        self.assertEqual(float(slim_v[1].max()), 80.0)
        self.assertAlmostEqual(float(slim_t[slim_v[1].argmax()]), 12.345, delta=0.021)
        self.assertEqual((slim_t[0], slim_t[-1]), (t[0], t[-1]))

    def test_a_falling_edge_is_not_a_saw(self):
        t = np.arange(10000) * 1e-3
        _, slim = envelope(t, np.stack((t, -t)), 500)
        self.assertTrue((np.diff(slim[0]) >= 0).all())
        self.assertTrue((np.diff(slim[1]) <= 0).all())

    def test_nan_does_not_spread(self):
        t = np.arange(10000) * 1e-3
        v = np.ones((1, 10000))
        v[0, 3000:3003] = np.nan        # Shorter than a slot
        v[0, 6000:7000] = np.nan
        slim_t, slim_v = envelope(t, v, 500)
        self.assertFalse(np.isnan(slim_v[0][slim_t < 5.9]).any())
        self.assertTrue(np.isnan(slim_v[0][(slim_t > 6.05) & (slim_t < 6.95)]).all())


class Bench:
    """Simulated board, transport tap and store on a clock that only moves when told."""

    def __init__(self):
        self.now = 0.0
        self.store = MotorStore(60.0)
        self.link = TappedTransport(SimTransport(clock=lambda: self.now), self.store)
        self.link.open()
        self.parser = FrameParser()
        self.log = ""

    def send(self, line):
        self.link.write_command(line)

    def run(self, seconds):
        for _ in range(round(seconds / 0.005)):
            self.now += 0.005
            for frame in self.parser.feed(self.link.read_scope()):
                if isinstance(frame, MetaFrame):
                    self.store.set_meta(frame)
                elif isinstance(frame, DataFrame):
                    self.store.add([frame])
            self.log += self.link.read_log().decode()

    def data(self):
        return self.store.samples.window(None)


class EndToEndTest(unittest.TestCase):
    def test_speed_run(self):
        bench = Bench()
        for line in start_commands(MODE_SPEED, 300, 100, 5000, 10):
            bench.send(line)
        bench.run(1.5)
        _, v = bench.data()
        self.assertAlmostEqual(float(v[SPEED, -200:].mean()), 300, delta=1)
        bench.send("motor stop")
        bench.run(1.0)
        _, v = bench.data()
        self.assertFalse(bench.store.tracker.active)
        self.assertAlmostEqual(float(v[SPEED, -1]), 0, delta=0.1)
        self.assertTrue(math.isnan(v[SPEED_REF, -1]))

    def test_target_is_drawn_before_the_motor_moves(self):
        bench = Bench()
        bench.send("motor pos 90")
        bench.run(1.5)
        bench.send("motor pos -90")
        bench.run(1.5)
        t, v = bench.data()
        changed = t[np.flatnonzero(v[POS_REF] == -90)[0]]
        moved = t[np.flatnonzero((t > 1.4) & (v[POS] < 89))[0]]
        self.assertLess(changed, moved)
        self.assertLess(moved - changed, 0.05)
        self.assertAlmostEqual(float(v[POS, -1]), -90, delta=0.2)

    def test_refused_target_is_not_drawn(self):
        bench = Bench()
        bench.send("motor speed 100")
        bench.run(0.5)
        bench.send("motor speed 9000")
        bench.run(0.5)
        _, v = bench.data()
        self.assertEqual(float(v[SPEED_REF, -1]), 100.0)
        self.assertIn("rejected", bench.log)

    def test_position_is_confirmed_after_lost_frames(self):
        bench = Bench()
        bench.send("motor pos 720")
        bench.run(0.4)
        bench.now += 0.3
        bench.link.read_scope()     # Read and thrown away: the frames are lost
        bench.run(1.5)
        store = bench.store
        self.assertTrue(store.tracker.needs_check)
        self.assertTrue(math.isnan(bench.data()[1][POS, -1]))
        bench.send("motor")
        bench.run(0.1)
        self.assertTrue(store.tracker.needs_check)      # Nobody said that this answer is wanted
        store.asked()
        bench.send("motor")
        bench.run(0.1)
        self.assertAlmostEqual(float(bench.data()[1][POS, -1]), 720, delta=0.2)

    def test_foreign_channels(self):
        store = MotorStore(60.0)
        store.set_meta(MetaFrame(1000, ("u", "i")))
        store.add([DataFrame(1, (0.0, 1.0))])
        self.assertTrue(store.unsupported)
        self.assertEqual(store.samples.size(), 0)


class WindowTest(unittest.TestCase):
    """The link must not close, and the program must not end, with the motor running."""

    @classmethod
    def setUpClass(cls):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        from PyQt6.QtCore import QSettings
        from PyQt6.QtWidgets import QApplication
        import tempfile
        cls.tmp = tempfile.TemporaryDirectory()
        QSettings.setPath(QSettings.Format.NativeFormat, QSettings.Scope.UserScope, cls.tmp.name)
        cls.app = QApplication.instance() or QApplication([])

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def wait(self, condition, seconds=5.0):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.app.processEvents()
            if condition():
                return True
            time.sleep(0.005)
        return False

    def open_running(self):
        from mlinker.window import MainWindow
        win = MainWindow()
        win.link_seg.set_index(1, animate=False)
        win._toggle_connection()
        self.assertTrue(self.wait(lambda: win._opened and win.store.last_rx is not None))
        win._refresh_state()
        win.target_spin.setValue(200)
        win.apply_target()
        self.assertTrue(self.wait(lambda: win.store.tracker.active))
        return win

    def test_closing_stops_the_motor_first(self):
        win = self.open_running()
        sim = win.session
        win.close()
        self.assertTrue(sim.running)            # Still connected: the stop has to get through
        self.assertTrue(self.wait(lambda: not sim.running))
        self.assertIn("> motor stop", win.console.toPlainText())
        self.assertFalse(win.store.tracker.active)

    def test_y_axis_button(self):
        from mlinker.window import MainWindow
        win = MainWindow()
        n = 3000
        t = np.arange(n) * 1e-3

        def show(level):
            v = np.zeros((len(CHANNELS), n), dtype=np.float32)
            v[SPEED] = v[SPEED_REF] = level
            win.waves.set_view(0, 3)
            win.waves.set_data(t, v)
            return win.waves.plots["speed"].plot.getViewBox().viewRange()[1]

        low, high = show(300)
        self.assertTrue(low < 300 < high)
        self.assertEqual(show(301), [low, high])        # Fits already: no jitter
        win.y_btn.click()
        self.assertEqual(win.y_btn.text(), "纵轴固定")
        self.assertEqual(show(-500), [low, high])
        win.y_btn.click()
        low, high = show(-500)
        self.assertTrue(low < -500 < high < 0)
        win.y_btn.click()
        win.mode_seg.set_index(1, animate=False)
        self.assertTrue(win.y_btn.isChecked())          # Other plots, other ranges
        win.close()

    def test_a_motor_that_does_not_stop_keeps_the_link(self):
        from mlinker import window
        win = self.open_running()
        send, limit = win.session.send, window.STOP_TIMEOUT_S
        win.session.send = lambda line: None    # The command never arrives
        window.STOP_TIMEOUT_S = 0.3
        try:
            win._toggle_connection()
            self.assertTrue(self.wait(lambda: win._force))
            self.assertTrue(win.session.running)
            self.assertTrue(win.store.tracker.active)
        finally:
            window.STOP_TIMEOUT_S = limit
            win.session.send = send
            win.session.stop()
            self.wait(lambda: not win._opened)
            win.close()


if __name__ == "__main__":
    unittest.main()
