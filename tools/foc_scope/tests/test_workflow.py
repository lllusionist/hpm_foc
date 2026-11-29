import math
import tempfile
import unittest
from pathlib import Path
from unittest.mock import call, patch

from PySide6.QtWidgets import QApplication

from focscope import main_window
from focscope.channels import NCH, index_of
from focscope.protocol import CMD, pack_cmd
from focscope.test_workflow import evaluate_nfo_preflight


class TestNfoWorkflowPreflight(unittest.TestCase):
    def setUp(self):
        self.config = {
            "CAL": 1.0,
            "PP": 14.0,
            "R": 0.039,
            "L": 2.64e-6,
            "LAM": 0.000686,
            "VLIM": 40.0,
        }
        self.status = {"errors": 0, "armed": 0, "on": 0}

    def test_valid_calibrated_idle_drive_passes(self):
        errors, minimum_speed = evaluate_nfo_preflight(self.config, self.status)

        self.assertEqual(errors, [])
        self.assertAlmostEqual(minimum_speed, 12.0 / 14.0)

    def test_uncalibrated_or_armed_drive_is_rejected(self):
        self.config["CAL"] = 0.0
        self.status["armed"] = 1

        errors, minimum_speed = evaluate_nfo_preflight(self.config, self.status)

        self.assertIsNone(minimum_speed)
        self.assertIn("电机未完成有效校准", errors)
        self.assertIn("设备仍处于使能状态，请先失能", errors)

    def test_low_speed_limit_below_nfo_threshold_is_rejected(self):
        self.config["VLIM"] = 0.5

        errors, minimum_speed = evaluate_nfo_preflight(self.config, self.status)

        self.assertIsNone(minimum_speed)
        self.assertIn("速度上限低于 NFO 10 Hz 电气有效门限", errors)


class TestNfoMode(unittest.TestCase):
    CONFIG = "$FOCFG,CAL=1,PP=14,R=0.039,L=2.64e-6,LAM=0.000836,VLIM=40,OP=1,INV=0"
    IDLE = "$FOCSW,STATUS=0x0000,ERRORS=0x0000,ARM=0,ON=0,REACH=0"

    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication(
            ["foc-scope-test", "-platform", "offscreen"]
        )

    def setUp(self):
        folder = self.enterContext(tempfile.TemporaryDirectory())
        self.enterContext(patch.object(main_window, "CFG_PATH", Path(folder) / "scope_cfg.json"))
        self.window = main_window.MainWindow()
        self.addCleanup(self.window.close)
        self.window.timer.stop()
        self.enterContext(patch.object(self.window.io, "is_open", return_value=True))
        self.tx = self.enterContext(patch.object(self.window.io, "send", return_value=True))
        self.window._set_conn_ui(True)
        self.feedback(0)
        self.tx.reset_mock()

    def feedback(self, stage, rpm=0.0):
        frame = [0.0] * NCH
        frame[index_of("sl_state")] = float(stage)
        frame[index_of("nfo_phase_vel")] = rpm / 60 * math.tau * 14
        self.window._update_nfo_feedback(frame)

    def reply(self, *, cfg=CONFIG, status=IDLE):
        self.window._apply_device_config(cfg)
        self.window._apply_device_status(status)
        self.window._progress_nfo_start()

    def select_and_enable(self):
        w = self.window
        w.mode_buttons[main_window.NFO_MODE].click()
        self.tx.assert_called_once_with(CMD["opmode"], 1.0)
        self.tx.reset_mock()
        self.assertTrue(w.btn_enable.isEnabled())
        w.btn_enable.click()
        self.tx.assert_not_called()
        self.assertEqual(w.lbl_nfo_state.text(), "等待速度给定")

    def submit_speed(self):
        self.window.ent_target.setText("8.000")
        self.window.btn_send_target.click()

    def test_select_enable_and_speed_starts_nfo(self):
        w = self.window
        self.select_and_enable()
        w._on_target_slider(1000)
        w._on_target_jump(2000)
        self.tx.assert_not_called()
        self.submit_speed()
        self.assertEqual(self.tx.call_args_list, [call(CMD["getcfg"], None), call(CMD["get_status"], None)])
        self.assertFalse(w.btn_enable.isEnabled())
        self.reply()
        self.assertEqual(w.ent_target.text(), "8.000")
        self.assertEqual(self.tx.call_args_list[-3:], [
            call(CMD["set_anticog"], 0.0), call(CMD["velocity"], 8.0),
            call(CMD["sensorless_start"], None),
        ])
        self.assertFalse(w.cb_anticog.isChecked())
        self.assertEqual(pack_cmd(CMD["sensorless_start"]), b"\x30\x00\x00\x00\x00")
        self.feedback(1)
        self.assertEqual(w.lbl_nfo_state.text(), "NFO 预定位")
        w._send_target_value(7.5)
        self.assertNotIn(call(CMD["velocity"], 7.5), self.tx.call_args_list)
        self.feedback(4, 480)
        self.assertEqual(w.lbl_nfo_state.text(), "NFO 闭环 · 480 rpm")
        self.assertFalse(w.mode_buttons[2].isEnabled())
        w._send_target_value(-8.0)
        self.tx.assert_called_with(CMD["velocity"], -8.0)
        w._send_target_value(7.5)
        self.tx.assert_called_with(CMD["velocity"], 7.5)
        w._send_heartbeat()
        self.tx.assert_called_with(CMD["heartbeat"])
        w.btn_disable.click()
        self.tx.assert_called_with(CMD["disable"], None)
        self.feedback(0)
        self.assertTrue(w.btn_enable.isEnabled())
        self.assertTrue(w.mode_buttons[2].isEnabled())
        self.tx.reset_mock()
        self.submit_speed()
        self.tx.assert_not_called()

    def test_negative_target_starts_nfo_and_positive_target_reverses_it(self):
        self.select_and_enable()
        self.window._send_target_value(-8.0)
        self.reply()
        self.assertEqual(self.tx.call_args_list[-2:], [
            call(CMD["velocity"], -8.0),
            call(CMD["sensorless_start"], None),
        ])
        self.feedback(4, -480)
        self.window._send_target_value(8.0)
        self.tx.assert_called_with(CMD["velocity"], 8.0)

    def test_refuses_armed_drive_and_uncalibrated_motor(self):
        w = self.window
        self.select_and_enable()
        for cfg, status in ((self.CONFIG, self.IDLE.replace("ARM=0", "ARM=1")),
                            (self.CONFIG.replace("CAL=1", "CAL=0"), self.IDLE)):
            with self.subTest(cfg=cfg, status=status):
                self.tx.reset_mock()
                self.submit_speed()
                self.reply(cfg=cfg, status=status)
                self.assertNotIn(call(CMD["sensorless_start"], None), self.tx.call_args_list)
                self.assertEqual(w.lbl_nfo_state.text(), "等待速度给定")

    def test_out_of_range_input_does_not_start_at_limit(self):
        w = self.window
        w._apply_device_config(self.CONFIG)
        self.select_and_enable()
        self.assertEqual(w.btn_send_target.text(), "发送速度")
        w.ent_target.setText("480")
        w.btn_send_target.click()
        w.statusbar.set_stats(200, 200, 0)
        self.assertIn("请按 rps 输入", w.statusbar.lbl_stat.text())
        self.tx.assert_not_called()
        self.reply()
        self.assertNotIn(call(CMD["sensorless_start"], None), self.tx.call_args_list)
        self.assertEqual(w.ent_target.text(), "480")

    def test_stop_cancels_pending_start_and_missing_ack_disables(self):
        w = self.window
        self.select_and_enable()
        self.submit_speed()
        w.btn_disable.click()
        self.reply()
        self.assertNotIn(call(CMD["sensorless_start"], None), self.tx.call_args_list)
        w.btn_enable.click()
        self.submit_speed()
        self.reply()
        with patch.object(main_window.time, "monotonic", return_value=w._nfo_start_until):
            w._progress_nfo_start()
        self.tx.assert_called_with(CMD["disable"], None)

    def test_encoder_speed_mode_uses_regular_enable(self):
        w = self.window
        w.mode_buttons[1].click()
        w.btn_enable.click()
        self.submit_speed()
        self.assertEqual(self.tx.call_args_list, [
            call(CMD["opmode"], 1.0), call(CMD["enable"], None),
            call(CMD["velocity"], 8.0),
        ])
        self.assertFalse(w.mode_buttons[main_window.NFO_MODE].isEnabled())


if __name__ == "__main__":
    unittest.main()
