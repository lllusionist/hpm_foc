import math
import tempfile
import unittest
from pathlib import Path
from unittest.mock import call, patch

from PySide6.QtCore import QPoint, Qt
from PySide6.QtTest import QTest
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
    CURRENT_CONFIG = CONFIG.replace("OP=1", "OP=0") + ",CLIM=3.5,NFOI=1"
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
        self.assertFalse(w.cb_nfo_if.isChecked())
        self.select_and_enable()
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
        self.assertEqual(w.lbl_nfo_state.text(), "NFO 闭环")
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

    def test_checked_if_starts_in_both_nfo_control_modes(self):
        w = self.window
        self.assertTrue(w.cb_nfo_if.isHidden())
        cases = ((main_window.NFO_MODE, "velocity", -8.0, self.CONFIG),
                 (main_window.NFO_CURRENT_MODE, "torque", -1.5, self.CURRENT_CONFIG))
        for mode, key, target, cfg in cases:
            with self.subTest(mode=mode):
                w.mode_buttons[mode].click()
                self.assertFalse(w.cb_nfo_if.isHidden())
                self.assertTrue(w.cb_nfo_if.isEnabled())
                self.tx.reset_mock()
                w.cb_nfo_if.click()
                self.assertTrue(w.cb_nfo_if.isChecked())
                self.tx.assert_not_called()
                w.btn_enable.click()
                self.assertFalse(w.cb_nfo_if.isEnabled())
                w._send_target_value(target)
                self.reply(cfg=cfg + ",IFHZ=80")
                self.assertEqual(self.tx.call_args_list[-2:], [
                    call(CMD[key], target), call(CMD["sensorless_start_if"], None),
                ])
                self.feedback(2)
                self.assertEqual(w.lbl_nfo_state.text(), "I/f 强拖")
                self.feedback(3)
                self.assertEqual(w.lbl_nfo_state.text(), "等待 NFO 接管")
                w.btn_disable.click()
                self.feedback(0)
                self.assertTrue(w.cb_nfo_if.isEnabled())
                w.cb_nfo_if.click()
        self.assertEqual(pack_cmd(CMD["sensorless_start_if"]),
                         b"\x72\x00\x00\x00\x00")

    def test_if_blocks_old_firmware_and_insufficient_speed_limit(self):
        w = self.window
        w.mode_buttons[main_window.NFO_MODE].click()
        w.cb_nfo_if.click()
        w.btn_enable.click()
        for cfg in (self.CONFIG, self.CONFIG.replace("VLIM=40", "VLIM=5") + ",IFHZ=80"):
            with self.subTest(cfg=cfg):
                self.tx.reset_mock()
                w._send_target_value(3.0)
                self.reply(cfg=cfg)
                self.assertEqual(self.tx.call_args_list, [
                    call(CMD["getcfg"], None), call(CMD["get_status"], None),
                ])

    def test_if_current_is_confirmed_before_start_in_both_modes(self):
        w = self.window
        cases = ((main_window.NFO_MODE, "velocity", 8.0, self.CONFIG),
                 (main_window.NFO_CURRENT_MODE, "torque", 2.0, self.CURRENT_CONFIG))
        for mode, key, target, cfg in cases:
            with self.subTest(mode=mode):
                cfg += ",CLIM=4,IFHZ=80,IFCUR=5,IFHOLD=1.5"
                w.mode_buttons[mode].click()
                w.cb_nfo_if.setChecked(True)
                w._apply_device_config(cfg)
                self.assertFalse(w.ent_if_current.isHidden())
                self.assertTrue(w.ent_if_current.isEnabled())
                self.assertEqual(float(w.ent_if_current.placeholderText()), 5.0)
                self.tx.reset_mock()
                w.ent_if_current.setText("3.0")
                self.tx.assert_not_called()
                w.btn_enable.click()
                w._send_target_value(target)
                self.reply(cfg=cfg)
                self.assertEqual(self.tx.call_args_list, [
                    call(CMD["getcfg"], None), call(CMD["get_status"], None),
                    call(CMD["sensorless_if_current"], 3.0),
                    call(CMD["getcfg"], None), call(CMD["get_status"], None),
                ])
                self.assertFalse(w.ent_if_current.isEnabled())
                self.reply(cfg=cfg.replace("IFCUR=5", "IFCUR=3"))
                self.assertEqual(self.tx.call_args_list[-3:], [
                    call(CMD["set_anticog"], 0.0), call(CMD[key], target),
                    call(CMD["sensorless_start_if"], None),
                ])
                w.btn_disable.click()
                self.feedback(0)
        self.assertEqual(pack_cmd(CMD["sensorless_if_current"], 3.0),
                         b"\x33\x00\x00\x40\x40")

    def test_if_current_range_and_unconfirmed_write_prevent_start(self):
        w = self.window
        cfg = self.CONFIG + ",CLIM=4,IFHZ=80,IFCUR=4,IFHOLD=1.5"
        w.mode_buttons[main_window.NFO_MODE].click()
        w.cb_nfo_if.setChecked(True)
        w._apply_device_config(cfg)
        w.btn_enable.click()
        for text in ("nan", "0", "1.4", "4.1"):
            with self.subTest(text=text):
                self.tx.reset_mock()
                w.ent_if_current.setText(text)
                self.submit_speed()
                self.reply(cfg=cfg)
                self.assertNotIn(CMD["sensorless_if_current"],
                                 [c.args[0] for c in self.tx.call_args_list])
                self.assertNotIn(call(CMD["sensorless_start_if"], None),
                                 self.tx.call_args_list)
        w.ent_if_current.setText("3")
        self.submit_speed()
        self.reply(cfg=cfg)
        self.reply(cfg=cfg)
        self.assertIsNone(w._nfo_start_request)
        self.assertNotIn(call(CMD["sensorless_start_if"], None), self.tx.call_args_list)

    def drag_target(self):
        w = self.window
        slider = w.sld_target
        slider.resize(320, 34)
        y = slider.height() // 2
        QTest.mousePress(slider, Qt.LeftButton, pos=QPoint(80, y))
        QTest.mouseMove(slider, QPoint(200, y))
        self.assertEqual(slider.value(), slider._value_at(200))
        self.assertAlmostEqual(float(w.ent_target.text()), slider.value() * w._target_step)
        self.tx.assert_not_called()

        release = QPoint(220, y)
        target = slider._value_at(release.x()) * w._target_step
        QTest.mouseRelease(slider, Qt.LeftButton, pos=release)
        self.assertAlmostEqual(float(w.ent_target.text()), target)
        return target

    def test_target_slider_sends_only_the_final_value_for_each_mode(self):
        for mode, key in ((0, "torque"), (1, "velocity"), (2, "position"), (3, "position")):
            with self.subTest(mode=mode):
                self.window.mode_buttons[mode].click()
                self.tx.reset_mock()
                target = self.drag_target()
                self.tx.assert_called_once_with(CMD[key], target)

    def test_target_slider_can_start_and_update_nfo_modes(self):
        w = self.window
        for mode, key, cfg in ((main_window.NFO_MODE, "velocity", self.CONFIG),
                               (main_window.NFO_CURRENT_MODE, "torque", self.CURRENT_CONFIG)):
            with self.subTest(mode=mode):
                w.mode_buttons[mode].click()
                w.btn_enable.click()
                self.tx.reset_mock()
                target = self.drag_target()
                self.assertEqual(self.tx.call_args_list, [
                    call(CMD["getcfg"], None), call(CMD["get_status"], None),
                ])
                self.reply(cfg=cfg)
                self.assertEqual(self.tx.call_args_list[-2:], [
                    call(CMD[key], target), call(CMD["sensorless_start"], None),
                ])
                self.feedback(4)
                self.tx.reset_mock()
                target = self.drag_target()
                self.tx.assert_called_once_with(CMD[key], target)
                w.btn_disable.click()
                self.feedback(0)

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

    def test_nfo_current_start_and_running_commands_use_signed_iq(self):
        w = self.window
        w.mode_buttons[main_window.NFO_CURRENT_MODE].click()
        self.tx.assert_called_once_with(CMD["opmode"], 0.0)
        self.tx.reset_mock()
        w.btn_enable.click()
        self.assertEqual(w.lbl_nfo_state.text(), "等待电流给定")
        self.assertEqual(w.lbl_target.text(), "目标电流 (A)")
        self.assertEqual(w.btn_send_target.text(), "发送电流")
        w.btn_send_target.click()
        self.tx.assert_not_called()

        w.ent_target.setText("-1.5")
        w.btn_send_target.click()
        self.assertEqual(self.tx.call_args_list, [
            call(CMD["getcfg"], None), call(CMD["get_status"], None),
        ])
        self.reply(cfg=self.CURRENT_CONFIG)
        self.assertEqual(self.tx.call_args_list[-3:], [
            call(CMD["set_anticog"], 0.0), call(CMD["torque"], -1.5),
            call(CMD["sensorless_start"], None),
        ])
        self.feedback(4, -180)
        self.tx.reset_mock()
        w._send_target_value(2.0)
        w._send_target_value(0.0)
        self.assertEqual(self.tx.call_args_list, [
            call(CMD["torque"], 2.0), call(CMD["torque"], 0.0),
        ])

    def test_nfo_current_requires_current_mode_and_device_limit(self):
        w = self.window
        w.mode_buttons[main_window.NFO_CURRENT_MODE].click()
        w.btn_enable.click()
        for cfg, target in (
            (self.CURRENT_CONFIG.replace("OP=0", "OP=1"), 1.0),
            (self.CURRENT_CONFIG.replace(",NFOI=1", ""), 1.0),
            (self.CURRENT_CONFIG, 4.0),
        ):
            with self.subTest(cfg=cfg, target=target):
                self.tx.reset_mock()
                w._send_target_value(target)
                self.reply(cfg=cfg)
                self.assertNotIn(call(CMD["sensorless_start"], None), self.tx.call_args_list)
                self.assertNotIn(call(CMD["torque"], target), self.tx.call_args_list)
        self.tx.reset_mock()
        w.ent_target.setText("3.501")
        w.btn_send_target.click()
        self.tx.assert_not_called()
        self.assertEqual(w.ent_target.text(), "3.501")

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
        w.ent_target.setText("5.000")
        w.btn_enable.click()
        self.assertEqual(w.ent_target.text(), "0")
        self.submit_speed()
        self.assertEqual(self.tx.call_args_list, [
            call(CMD["opmode"], 1.0), call(CMD["enable"], None),
            call(CMD["velocity"], 0.0), call(CMD["velocity"], 8.0),
        ])
        self.assertFalse(w.mode_buttons[main_window.NFO_MODE].isEnabled())

    def test_regular_enable_clears_torque_and_avoids_zeroing_position(self):
        w = self.window
        w.mode_buttons[0].click()
        w.ent_target.setText("2.500")
        self.tx.reset_mock()
        w.btn_enable.click()
        self.assertEqual(w.ent_target.text(), "0")
        self.assertEqual(self.tx.call_args_list, [
            call(CMD["enable"], None), call(CMD["torque"], 0.0),
        ])
        w.btn_disable.click()

        w.mode_buttons[2].click()
        w.ent_target.setText("1.200")
        self.tx.reset_mock()
        w.btn_enable.click()
        self.assertEqual(w.ent_target.text(), "0")
        self.assertEqual(self.tx.call_args_list, [
            call(CMD["enable"], None),
        ])


    def test_current_settings_use_device_values_and_request_readback(self):
        w = self.window
        w._apply_device_config(self.CURRENT_CONFIG + ",IBUSOC=6.5,PHASEOC=9")
        steppers = w.left.steppers
        for key, value in (("clim", 3.5), ("ibus_oc", 6.5), ("phase_oc", 9.0)):
            with self.subTest(setting=key):
                s = steppers[key]
                self.assertTrue(s.isEnabled())
                self.assertEqual(s.value(), value)
                s.edit.setText("2.5")
                self.tx.reset_mock()
                s.send.click()
                self.assertEqual(self.tx.call_args_list, [
                    call(CMD[key], 2.5), call(CMD["getcfg"], None),
                ])
        w.mode_buttons[0].click()
        cfg = self.CURRENT_CONFIG.replace("CLIM=3.5", "CLIM=1.8")
        w._apply_device_config(cfg + ",IBUSOC=6.5,PHASEOC=2")
        self.assertEqual(steppers["clim"].value(), 1.8)
        self.assertEqual(w.sld_target.maximum(), 1800)

    def test_saving_current_settings_sets_phase_threshold_before_dq_limit(self):
        w = self.window
        w._apply_device_config(self.CURRENT_CONFIG + ",IBUSOC=6.5,PHASEOC=9")
        self.tx.reset_mock()
        w.save_to_flash()
        writes = self.tx.call_args_list
        self.assertLess(writes.index(call(CMD["phase_oc"], 9.0)),
                        writes.index(call(CMD["clim"], 3.5)))
        self.assertIn(call(CMD["ibus_oc"], 6.5), writes)
        self.assertEqual(writes[-2:], [call(CMD["save"], None), call(CMD["getcfg"], None)])

    def test_save_with_older_firmware_skips_unavailable_thresholds(self):
        w = self.window
        w._apply_device_config(self.CURRENT_CONFIG)
        w.save_to_flash()
        for key in ("ibus_oc", "phase_oc"):
            self.assertFalse(w.left.steppers[key].isEnabled())
            self.assertNotIn(CMD[key], [args[0] for args, _ in self.tx.call_args_list])
        self.assertTrue(w.left.steppers["clim"].isEnabled())
        self.assertIn(call(CMD["clim"], 3.5), self.tx.call_args_list)

    def test_host_defaults_to_manual_mode_and_starts_nfo_with_pmode1(self):
        w = self.window
        self.assertEqual(w.left.current_param_mode(), 1)
        self.assertTrue(w.left.manual_motor_box.isEnabled())
        ms = w.left.motor_steppers
        ms["pole_pairs"].edit.setText("14")
        ms["phase_r"].edit.setText("0.025")
        ms["phase_l_uh"].edit.setText("6.0")
        ms["flux_mwb"].edit.setText("0.65")
        ms["vel_lim"].edit.setText("40")
        self.tx.reset_mock()
        self.assertTrue(w.apply_manual_params())
        self.assertIn(call(CMD["param_mode"], 1.0), self.tx.call_args_list)
        self.assertIn(call(CMD["pole_pairs"], 14.0), self.tx.call_args_list)
        self.assertIn(call(CMD["phase_r"], 0.025), self.tx.call_args_list)
        self.assertIn(call(CMD["phase_l"], 6.0e-6), self.tx.call_args_list)
        self.assertIn(call(CMD["flux_linkage"], 0.65), self.tx.call_args_list)
        self.assertIn(call(CMD["vel_lim"], 40.0), self.tx.call_args_list)

        manual_cfg = "$FOCFG,CAL=0,PMODE=1,PP=14,R=0.025,L=6e-6,LAM=0.00065,VLIM=40,OP=1,INV=0"
        w._apply_device_config(manual_cfg)
        self.assertEqual(w.left.current_param_mode(), 1)
        self.tx.reset_mock()
        self.select_and_enable()
        self.submit_speed()
        self.reply(cfg=manual_cfg)
        self.assertEqual(self.tx.call_args_list[-2:], [
            call(CMD["velocity"], 8.0),
            call(CMD["sensorless_start"], None),
        ])

    def test_manual_mode_save_to_flash_writes_motor_params_before_save(self):
        w = self.window
        manual_cfg = "$FOCFG,CAL=0,PMODE=1,PP=14,R=0.03,L=9e-6,LAM=0.00065,VLIM=40,OP=1,INV=0"
        w._apply_device_config(manual_cfg)
        self.tx.reset_mock()
        w.save_to_flash()
        writes = self.tx.call_args_list
        self.assertLess(writes.index(call(CMD["phase_r"], 0.03)),
                        writes.index(call(CMD["curbw"], w.left.steppers["curbw"].value())))
        self.assertIn(call(CMD["param_mode"], 1.0), writes)
        self.assertEqual(writes[-2:], [call(CMD["save"], None), call(CMD["getcfg"], None)])

    def test_apply_manual_button_clickable_after_open_and_legacy_cfg(self):
        with tempfile.TemporaryDirectory() as folder:
            with patch.object(main_window, "CFG_PATH", Path(folder) / "scope_cfg.json"):
                offline = main_window.MainWindow()
                self.addCleanup(offline.close)
                offline.timer.stop()
                self.assertEqual(offline.left.current_param_mode(), 1)
                self.assertTrue(offline.left.manual_motor_box.isEnabledTo(offline))
                self.assertTrue(offline.left.btn_apply_manual.isEnabled())
                offline.left.btn_apply_manual.click()
                offline.statusbar.set_stats(200, 200, 0)
                self.assertIn("串口未连接", offline.statusbar.lbl_stat.text())

        w = self.window
        w._apply_device_config(self.CONFIG)
        self.assertEqual(w.left.current_param_mode(), 1)
        self.assertTrue(w.left.btn_apply_manual.isEnabled())

    def test_manual_mode_preserves_inputs_on_uncalibrated_boot_and_writes_oc_limits(self):
        w = self.window
        ms = w.left.motor_steppers
        ms["phase_r"].set_value(0.0192)
        ms["phase_l_uh"].set_value(5.74)
        ms["flux_mwb"].set_value(0.664)
        ms["vel_lim"].set_value(40.0)
        ms["manual_clim"].set_value(8.0)
        ms["manual_phase_oc"].set_value(12.0)
        ms["manual_vel_kp"].set_value(0.66)
        ms["manual_vel_ki"].set_value(20.8)

        boot_cfg = (
            "$FOCFG,CAL=0,PMODE=0,PP=14,R=8.29,L=0.0034,LAM=0.013024,"
            "VLIM=30,CLIM=1.5,IBUSOC=1.5,PHASEOC=2,VELKP=0.17,VELKI=5.3,CURBW=300,OP=1,INV=0"
        )
        w._apply_device_config(boot_cfg)
        self.assertEqual(w.left.current_param_mode(), 1)
        self.assertAlmostEqual(ms["phase_r"].value(), 0.0192, places=4)
        self.assertAlmostEqual(ms["phase_l_uh"].value(), 5.74, places=2)
        self.assertAlmostEqual(ms["flux_mwb"].value(), 0.664, places=3)
        self.assertAlmostEqual(ms["manual_clim"].value(), 8.0, places=2)
        self.assertAlmostEqual(ms["manual_phase_oc"].value(), 12.0, places=1)
        self.assertAlmostEqual(ms["manual_vel_kp"].value(), 0.66, places=2)
        self.assertAlmostEqual(ms["manual_vel_ki"].value(), 20.8, places=1)

        self.tx.reset_mock()
        self.assertTrue(w.apply_manual_params())
        writes = self.tx.call_args_list
        self.assertLess(writes.index(call(CMD["phase_oc"], 12.0)),
                        writes.index(call(CMD["clim"], 8.0)))
        self.assertIn(call(CMD["ibus_oc"], 12.0), writes)
        self.assertIn(call(CMD["phase_r"], 0.0192), writes)
        self.assertIn(call(CMD["velkp"], 0.66), writes)
        self.assertIn(call(CMD["velki"], 20.8), writes)

    def test_high_speed_vel_limit_upgrades_legacy_cap_and_expands_slider(self):
        w = self.window
        w.left.apply_stepper_cfg({
            "vel_lim": {"min": 1.0, "max": 200.0, "step": 1.0, "val": 80.0},
        })
        vel_lim = w.left.motor_steppers["vel_lim"]
        self.assertGreaterEqual(vel_lim.hi, 500.0)
        vel_lim.set_value(299.0)
        vel_lim.plus.click()
        self.assertEqual(vel_lim.value(), 300.0)

        w.mode_buttons[main_window.NFO_MODE].click()
        w._apply_device_config(self.CONFIG.replace("VLIM=40", "VLIM=300"))
        self.assertEqual(w.sld_target.minimum(), -300000)
        self.assertEqual(w.sld_target.maximum(), 300000)
        self.assertEqual(vel_lim.value(), 300.0)
        self.assertEqual(w.btn_target_lim.text(), "±300 rps")

        self.tx.reset_mock()
        with patch.object(main_window.QInputDialog, "getDouble", return_value=(350.0, True)):
            w.btn_target_lim.click()
        self.assertEqual(w.sld_target.maximum(), 350000)
        self.assertEqual(vel_lim.value(), 350.0)
        self.assertEqual(self.tx.call_args_list, [
            call(CMD["vel_lim"], 350.0), call(CMD["getcfg"], None),
        ])

    def test_legacy_53ch_frame_computes_nfo_mechanical_speed_channel(self):
        w = self.window
        w._apply_device_config("$FOCFG,CAL=0,PMODE=1,PP=2,R=0.348,L=7.8e-5,LAM=0.002744,VLIM=300,OP=1,INV=0")
        legacy = [0.0] * 53
        legacy[26] = 2.0 * 3.141592653589793 * 2.0 * 50.0
        with patch.object(w, "_collect", return_value=[legacy]):
            w._tick_impl()
        self.assertAlmostEqual(w.store.latest(53), 50.0, places=3)

    def test_local_motor_presets_switch_between_5210_and_fan_and_persist(self):
        w = self.window
        self.assertIn("朗宇 5210", w._motor_presets)
        self.assertIn("风机", w._motor_presets)
        self.assertEqual(w._motor_presets["风机"]["phase_r"], 0.0975)
        self.assertEqual(w._motor_presets["风机"]["phase_l_uh"], 33.0)
        self.assertEqual(w._motor_presets["风机"]["vel_ramp"], 300.0)
        self.assertEqual(w._motor_presets["风机"]["cur_ramp"], 200.0)

        w.mode_buttons[main_window.NFO_MODE].click()
        w._apply_device_config(self.CONFIG + ",IBUSOC=12,PHASEOC=14,IFCUR=5,IFHZ=80,IFHOLD=1.5,VRR=120,CRR=180")
        self.assertEqual(w.left.steppers["vel_ramp"].value(), 120.0)
        self.assertEqual(w.left.steppers["cur_ramp"].value(), 180.0)
        self.tx.reset_mock()
        self.assertTrue(w.apply_local_preset("朗宇 5210"))
        ms = w.left.motor_steppers
        self.assertEqual(ms["pole_pairs"].value(), 14.0)
        self.assertAlmostEqual(ms["phase_r"].value(), 0.0192, places=4)
        self.assertEqual(w.sld_target.maximum(), 40000)
        self.assertIn(call(CMD["pole_pairs"], 14.0), self.tx.call_args_list)
        self.assertIn(call(CMD["vel_ramp"], 50.0), self.tx.call_args_list)
        self.assertIn(call(CMD["cur_ramp"], 200.0), self.tx.call_args_list)
        self.assertIn(call(CMD["phase_r"], 0.0192), self.tx.call_args_list)

        ms["vel_lim"].set_value(55.0)
        self.assertTrue(w.save_current_preset())
        self.tx.reset_mock()
        self.assertTrue(w.apply_local_preset("风机"))
        self.assertEqual(ms["pole_pairs"].value(), 2.0)
        self.assertAlmostEqual(ms["phase_r"].value(), 0.0975, places=4)
        self.assertEqual(ms["phase_l_uh"].value(), 33.0)
        self.assertEqual(w.sld_target.maximum(), 400000)
        self.assertIn(call(CMD["pole_pairs"], 2.0), self.tx.call_args_list)
        self.assertIn(call(CMD["phase_l"], 33.0 * 1e-6), self.tx.call_args_list)

        self.assertTrue(w.apply_local_preset("朗宇 5210"))
        self.assertEqual(ms["vel_lim"].value(), 55.0)


if __name__ == "__main__":
    unittest.main()
