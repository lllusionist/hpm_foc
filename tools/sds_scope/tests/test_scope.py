# -*- coding: utf-8 -*-
"""无硬件测试: demo 客户端与主窗口基本链路."""

import unittest

from PySide6.QtGui import QImage
from PySide6.QtWidgets import QApplication

from sdsscope import theme
from sdsscope.main_window import MainWindow
from sdsscope.scope_io import CHANNELS, DemoScope, fetch_status, time_axis
from sdsscope.wave_widget import _time_unit

APP = QApplication.instance() or QApplication(["sds", "-platform", "offscreen"])
theme.apply(APP)


class TestDemoClient(unittest.TestCase):
    def setUp(self):
        self.c = DemoScope()
        self.c.__enter__()

    def test_status_and_channels(self):
        s = fetch_status(self.c)
        self.assertIn("SDS824X HD", s["idn"])
        self.assertEqual(set(s["channels"]), set(CHANNELS))
        self.assertEqual([ch for ch in CHANNELS if s["channels"][ch]["on"]],
                         ["C1", "C2", "C3"])
        self.assertEqual(s["channels"]["C1"]["scale"], 0.5)
        self.assertEqual(s["memory_depth"], "14000000")

    def test_waveform_and_measurements(self):
        desc, samples = self.c.read_waveform("C1", max_points=500)
        self.assertEqual(len(samples), 500)
        self.assertEqual(len(time_axis(desc, samples)), 500)
        self.assertLess(time_axis(desc, samples)[-1], 2e-3)
        m = self.c.measure_channel("C1")
        self.assertAlmostEqual(m["FREQ"], 1000.0)
        self.assertGreater(m["PKPK"], 3.0)

    def test_run_stop_single(self):
        self.assertEqual(self.c.query_line(":TRIGger:STATus?"), "Auto")
        self.c.send(":TRIGger:STOP")
        self.assertEqual(self.c.query_line(":TRIGger:STATus?"), "Stop")
        self.c.send(":TRIGger:MODE SINGle")
        self.c.send(":TRIGger:RUN")
        self.assertEqual(self.c.query_line(":TRIGger:MODE?"), "SINGle")
        self.assertEqual(self.c.query_line(":TRIGger:STATus?"), "Auto")

    def test_channel_switch(self):
        self.c.send(":CHANnel4:SWITch ON")
        self.assertTrue(self.c.channel_info("C4")["on"])
        self.c.send(":CHANnel1:SWITch OFF")
        self.assertFalse(self.c.channel_info("C1")["on"])

    def test_screenshot_png(self):
        png = self.c.capture_png()
        self.assertTrue(png.startswith(b"\x89PNG\r\n\x1a\n"))
        self.assertFalse(QImage.fromData(png, "PNG").isNull())


class TestMainWindow(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication(["sds", "-platform", "offscreen"])
        theme.apply(cls.app)

    def setUp(self):
        self.w = MainWindow(demo=True)
        self.w.timer.stop()
        self.w.resize(1440, 880)
        self.w.show()
        self.app.processEvents()
        self.addCleanup(self.w.close)

    def test_demo_initial_state(self):
        self.assertEqual(self.w.conn_pill.text(), "DEMO")
        self.assertEqual(self.w.enabled, {"C1", "C2", "C3"})
        self.assertEqual(self.w.lbl_dev.text(), "设备: SDS824X HD")
        self.assertEqual(self.w.lbl_tb.text(), "时基: 0.2 ms/div")

    def test_poll_updates_waveform_and_measurements(self):
        for _ in range(5):
            self.w._poll()
            self.app.processEvents()
        self.assertEqual(len(self.w.t_axis), 4000)
        self.assertEqual(set(self.w.waves), {"C1", "C2", "C3"})
        self.assertEqual(self.w.meas_table.item(0, 1).text(), "1.00k")
        self.assertEqual(self.w.wave._enabled, {"C1", "C2", "C3"})

    def test_screenshot_and_scpi_terminal(self):
        self.w._screenshot()
        self.assertIsNotNone(self.w._png)
        self.assertFalse(self.w.screen.pixmap().isNull())
        self.w.ed_scpi.setText("*IDN?")
        self.w._send_scpi()
        self.assertIn("Siglent Technologies", self.w.log.toPlainText())

    def test_toggle_channel_updates_enabled(self):
        cb = self.w.ch_checks["C4"]
        cb.setChecked(True)
        self.app.processEvents()
        self.assertIn("C4", self.w.enabled)
        cb.setChecked(False)
        self.app.processEvents()
        self.assertNotIn("C4", self.w.enabled)

    def test_binary_scpi_is_rejected(self):
        self.w.ed_scpi.setText(":PRINt? PNG")
        self.w._send_scpi()
        self.assertIn("二进制查询", self.w.log.toPlainText())


class TestHelpers(unittest.TestCase):
    def test_time_unit(self):
        self.assertEqual(_time_unit(1e-3), (1e6, "µs"))
        self.assertEqual(_time_unit(1e-2), (1e3, "ms"))
        self.assertEqual(_time_unit(5.0), (1.0, "s"))


if __name__ == "__main__":
    unittest.main()
