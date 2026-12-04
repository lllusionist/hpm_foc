import math
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from PySide6.QtCore import QPointF, Qt
from PySide6.QtGui import QWheelEvent
from PySide6.QtWidgets import QApplication

from focscope import main_window
from focscope.analysis import load_csv
from focscope.channels import NCH, fault_texts
from focscope.protocol import CMD
from focscope.recorder import Recorder, write_csv


class TestRecorderClock(unittest.TestCase):
    def test_recording_preserves_sample_rate_despite_receipt_delay(self):
        clock = [100.0]
        with patch("focscope.recorder.time.monotonic",
                   side_effect=lambda: clock[0]):
            recorder = Recorder(5000.0)
            recorder.start()
            recorder.append([0.0] * NCH)
            clock[0] += 8.0
            recorder.add_event("velocity", 1.0)
            clock[0] += 8.0
            recorder.add_event("velocity", -1.0)
            clock[0] += 2.0
            recorder.append([0.0] * NCH)
            recorder.stop()

            self.assertAlmostEqual(recorder.duration(), 18.0)
            self.assertEqual(recorder.fs, 5000.0)
            self.assertAlmostEqual(recorder.received_rate(), 1.0 / 18.0)
            self.assertAlmostEqual(recorder.sample_duration(), 0.0002)
            self.assertAlmostEqual(recorder.events[0][0], 8.0)
            self.assertAlmostEqual(recorder.events[1][0], 16.0)

            with tempfile.TemporaryDirectory() as output_dir:
                path = Path(output_dir) / "recording.csv"
                write_csv(recorder, path)
                csv_text = path.read_text(encoding="utf-8-sig")
                self.assertIn("t=+8.000 velocity=1.0", csv_text)
                self.assertIn("t=+16.000 velocity=-1.0", csv_text)
                self.assertEqual(csv_text.splitlines()[-1].split(",", 1)[0], "0.0002")


class TestRecording(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication(
            ["foc-scope-test", "-platform", "offscreen"]
        )

    def test_live_rate_uses_firmware_confirmation_and_starts_a_new_time_axis(self):
        folder = Path(self.enterContext(tempfile.TemporaryDirectory()))
        cfg = folder / "scope_cfg.json"
        cfg.write_text('{"fs": 300}', encoding="utf-8")
        self.enterContext(patch.object(main_window, "CFG_PATH", cfg))
        window = main_window.MainWindow()
        self.addCleanup(window.close)
        window.timer.stop()
        self.enterContext(patch.object(window.io, "is_open", return_value=True))
        send = self.enterContext(patch.object(window.io, "send", return_value=True))

        window._apply_device_config("$FOCFG,VFS=200,VFAST=2000")
        self.assertEqual(window.fs, 200)
        send.assert_called_once_with(CMD["vofa_fast"], 1.0)
        window.store.append((1.0,) * NCH)
        window.io.q.put((2.0,) * NCH)

        window._apply_device_config("$FOCFG,VFS=2000,VFAST=2000")
        self.assertEqual(window.fs, 2000)
        self.assertEqual(window.store.fs, 2000)
        self.assertEqual(window.store.total, 0)
        self.assertEqual(window.io.poll(), [])
        self.assertEqual(send.call_count, 1)

    def test_replay_clock_is_replaced_by_the_live_clock_on_reconnect(self):
        folder = Path(self.enterContext(tempfile.TemporaryDirectory()))
        cfg = folder / "scope_cfg.json"
        cfg.write_text('{"fs": 200}', encoding="utf-8")
        path = folder / "capture.csv"
        path.write_text("# 采样率: 1000 Hz\nt_s,Ia\n0,1\n0.001,2\n", encoding="utf-8")
        self.enterContext(patch.object(main_window, "CFG_PATH", cfg))
        window = main_window.MainWindow()
        self.addCleanup(window.close)
        window.timer.stop()

        with patch.object(main_window.QFileDialog, "getOpenFileName",
                          return_value=(str(path), "")):
            window.open_replay()
        self.assertEqual(window.store.fs, 1000)
        self.assertEqual(window.store.total, 2)
        window.save_cfg()
        self.assertIn('"fs": 200.0', cfg.read_text(encoding="utf-8"))

        with (patch.object(main_window, "HAVE_SERIAL", True),
              patch.object(window.left, "current_port", return_value="COM_TEST"),
              patch.object(window.io, "open") as open_port,
              patch.object(window.io, "send", return_value=True)):
            window.connect()
        open_port.assert_called_once_with("COM_TEST")
        self.assertEqual(window.store.fs, 200)
        self.assertEqual(window.store.total, 0)
        self.assertTrue(window.plot_main.follow)

    def test_firmware_waveform_overcurrent_is_displayed_and_exported(self):
        output_dir = self.enterContext(tempfile.TemporaryDirectory())
        self.enterContext(patch.object(main_window, "CFG_PATH", Path(output_dir) / "scope_cfg.json"))
        self.enterContext(patch.object(main_window, "default_dir", return_value=output_dir))
        window = main_window.MainWindow(demo=True)
        self.addCleanup(window.close)
        window.timer.stop()
        frame = [0.0] * NCH
        frame[20] = 33.0
        expected = "/".join(fault_texts(33))
        window.btn_record.click()
        with patch.object(window, "_collect", return_value=[frame]):
            window._tick_impl()
        window.btn_record.click()

        self.assertEqual(window.lbl_fault.text(), expected)
        path, = Path(output_dir).glob("foc_wave_*.csv")
        self.assertIn(f"# 故障: {expected}", path.read_text(encoding="utf-8-sig"))

    def test_stop_recording_exports_waveforms_and_gain_values(self):
        with tempfile.TemporaryDirectory() as output_dir:
            config_path = Path(output_dir) / "scope_cfg.json"
            with (
                patch.object(main_window, "CFG_PATH", config_path),
                patch.object(main_window, "default_dir", return_value=output_dir),
                patch.object(main_window.QMessageBox, "critical") as error,
            ):
                window = main_window.MainWindow(demo=True)
                try:
                    window.left.steppers["curkp"].set_value(0.125)
                    window.left.steppers["curbw"].set_value(300.0)
                    window.btn_record.click()
                    legacy = (0.0,) * 22
                    angles = (0.75, 0.5, 0.25)
                    with patch.object(window, "_collect", return_value=[legacy + angles, legacy]):
                        window._tick_impl()
                    window.btn_record.click()

                    error.assert_not_called()
                    self.assertFalse(window.recorder.is_active())
                    self.assertGreater(window.recorder.count, 0)
                    files = list(Path(output_dir).glob("foc_wave_*.csv"))
                    self.assertEqual(len(files), 1)
                    csv = files[0].read_text(encoding="utf-8-sig")
                    self.assertIn("电流Kp=0.125", csv)
                    self.assertIn("电流BW=300.0", csv)
                    rows = [line for line in csv.splitlines()
                            if not line.startswith("#")]
                    self.assertIn("Iq", rows[0].split(","))
                    self.assertEqual(len(rows) - 1, window.recorder.count)
                    _, names, samples = load_csv(files[0])
                    self.assertEqual(names[23:26], ["pos_target", "pos_actual", "pos_error"])
                    self.assertEqual(tuple(samples[0, 23:26]), angles)
                    self.assertTrue(all(math.isnan(x) for x in samples[1, 23:26]))
                    self.assertEqual(names[26:32], [
                        "nfo_phase", "nfo_phase_vel", "nfo_phase_error",
                        "nfo_flux", "nfo_valid", "nfo_flux_phase",
                    ])
                    self.assertEqual(names[32:40], [
                        "nfo_valpha", "nfo_vbeta",
                        "duty_a_base", "duty_b_base", "duty_c_base",
                        "duty_a_comp", "duty_b_comp", "duty_c_comp",
                    ])
                    with patch.object(main_window.QFileDialog, "getOpenFileName",
                                      return_value=(str(files[0]), "")):
                        window.open_replay()
                    self.assertEqual(window.store.sample_at(22, 0), angles[0])
                    self.assertIsNone(window.store.sample_at(22, 1))
                finally:
                    window.close()


class TestPlotZoom(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication(
            ["foc-scope-test", "-platform", "offscreen"]
        )

    def _wheel(self, plot, x_pos, delta=120):
        pos = QPointF(x_pos, plot.height() * 0.5)
        ev = QWheelEvent(
            pos,
            pos,
            QPointF(0, 0).toPoint(),
            QPointF(0, delta).toPoint(),
            Qt.NoButton,
            Qt.NoModifier,
            Qt.ScrollUpdate,
            False,
        )
        plot.wheelEvent(ev)

    def test_wheel_zoom_live_keeps_following_and_paused_centers_on_midpoint(self):
        from focscope.buffers import DataStore
        from focscope.channels import ChannelModel
        from focscope.plot import PlotWidget

        store = DataStore(fs=1000.0, max_span=10.0, cache_span=10.0)
        for _ in range(1000):
            store.append((0.0,) * NCH)
        plot = PlotWidget(store, ChannelModel())
        plot.resize(600, 300)
        plot.t_span = 0.5
        plot.t_right = store.t_right()
        plot.follow = True

        x0, _, x1, _ = plot._rect()
        # Live mode: wheel zoom must NOT pause follow, keeping right edge at latest data.
        self._wheel(plot, x0 + 5.0, delta=120)
        self.assertTrue(plot.follow)
        self.assertFalse(plot.frozen)
        self.assertLess(plot.t_span, 0.5)
        self.assertAlmostEqual(plot.t_right, store.t_right(), places=9)

        # Paused mode (set_frozen(True)): wheel zoom centers on X-axis midpoint.
        plot.t_span = 0.5
        plot.set_frozen(True)
        mid_before = plot.t_right - 0.5 * plot.t_span
        self._wheel(plot, x1 - 5.0, delta=120)
        self.assertLess(plot.t_span, 0.5)
        self.assertLess(plot.t_right, store.t_right())
        self.assertAlmostEqual(plot.t_right - 0.5 * plot.t_span, mid_before, places=9)

        span_after_in = plot.t_span
        self._wheel(plot, x0 + 5.0, delta=-120)
        self.assertAlmostEqual(plot.t_span, span_after_in * 1.1, places=9)
        self.assertAlmostEqual(plot.t_right - 0.5 * plot.t_span, mid_before, places=9)
