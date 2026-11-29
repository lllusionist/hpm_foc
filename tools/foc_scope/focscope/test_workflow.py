# -*- coding: utf-8 -*-
"""Guided, bounded NFO parallel-observation bench run."""
import math
import time

from PySide6.QtCore import QTimer, Qt
from PySide6.QtWidgets import (
    QCheckBox, QDialog, QDoubleSpinBox, QFormLayout, QHBoxLayout, QLabel,
    QMessageBox, QPushButton, QVBoxLayout,
)

from .channels import index_of
from .protocol import CMD


def evaluate_nfo_preflight(config, status):
    """Return preflight errors and the minimum useful speed in mechanical rps."""
    errors = []
    required = ("CAL", "PP", "R", "L", "LAM", "VLIM")
    missing = [key for key in required if key not in config]
    if missing:
        errors.append("缺少设备参数 " + ", ".join(missing))
        return errors, None

    if config["CAL"] < 0.5:
        errors.append("电机未完成有效校准")
    if config["PP"] < 1 or config["R"] <= 0 or config["L"] <= 0 or config["LAM"] <= 0:
        errors.append("极对数或 R/L/磁链参数无效")
    if config["VLIM"] <= 0:
        errors.append("固件速度上限无效")
    minimum_rps = 1.2 * 10.0 / config["PP"] if config["PP"] >= 1 else 0.0
    if minimum_rps > 10.0:
        errors.append("当前极对数下 NFO 有效门限超过流程的 10 rps 安全上限")
    if any(index_of(name) is None for name in
           ("nfo_phase", "nfo_valid", "nfo_flux_phase")):
        errors.append("当前上位机通道表没有 NFO 通道，请更新到 NFO 固件/上位机")
    if status is None:
        errors.append("尚未读取设备状态")
    else:
        if status["errors"] != 0:
            errors.append("设备故障码非零，请先处理故障")
        if status["armed"] or status["on"]:
            errors.append("设备仍处于使能状态，请先失能")

    if errors:
        return errors, None
    if config["VLIM"] < minimum_rps:
        errors.append("速度上限低于 NFO 10 Hz 电气有效门限")
        return errors, None
    return errors, minimum_rps


class NfoTestDialog(QDialog):
    """Preflight, capture a low-speed forward/reverse run, then disarm."""

    STATUS_FRESH_SECONDS = 3.0

    def __init__(self, main_window):
        super().__init__(main_window)
        self.main = main_window
        self.setWindowTitle("NFO 并行观测测试")
        self.setModal(False)
        self.setMinimumWidth(560)
        self._prepared_at = 0.0
        self._running = False
        self._state = "idle"
        self._stage_deadline = 0.0
        self._disarm_requested_at = 0.0
        self._last_status_request = 0.0
        self._last_preflight_request = 0.0
        self._minimum_rps = None

        layout = QVBoxLayout(self)
        layout.addWidget(QLabel(
            "自动读取校准和驱动器状态，录制正转、反转及停机过程。\n"
            "测试只比较 NFO 与编码器的并行观测，不切换控制角度。"
        ))

        form = QFormLayout()
        self.speed = QDoubleSpinBox()
        self.speed.setRange(0.1, 50.0)
        self.speed.setDecimals(2)
        self.speed.setSingleStep(0.1)
        self.speed.setValue(1.0)
        self.duration = QDoubleSpinBox()
        self.duration.setRange(3.0, 30.0)
        self.duration.setDecimals(0)
        self.duration.setSuffix(" s")
        self.duration.setValue(8.0)
        form.addRow("正反向测试速度", self.speed)
        form.addRow("每个方向保持", self.duration)
        layout.addLayout(form)

        self.safety = QCheckBox(
            "电机转动区域无人，电机/负载固定，急停可触及"
        )
        layout.addWidget(self.safety)

        self.status = QLabel("先执行准备检查。准备检查不会使能电机。")
        self.status.setWordWrap(True)
        self.status.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(self.status)

        self.result = QLabel("")
        self.result.setWordWrap(True)
        self.result.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(self.result)

        buttons = QHBoxLayout()
        self.prepare_button = QPushButton("准备检查")
        self.start_button = QPushButton("开始录波测试")
        self.start_button.setObjectName("Accent")
        self.start_button.setEnabled(False)
        self.abort_button = QPushButton("立即停止并失能")
        self.abort_button.setEnabled(False)
        self.close_button = QPushButton("关闭")
        buttons.addWidget(self.prepare_button)
        buttons.addWidget(self.start_button)
        buttons.addWidget(self.abort_button)
        buttons.addWidget(self.close_button)
        layout.addLayout(buttons)

        self.prepare_button.clicked.connect(self.prepare)
        self.start_button.clicked.connect(self.start_test)
        self.abort_button.clicked.connect(self.abort_test)
        self.close_button.clicked.connect(self.close)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(250)

    def prepare(self):
        if self._running:
            return
        if self.main._nfo_busy():
            self.status.setText("请先失能，再准备并行观测测试。")
            return
        if not self.main.io.is_open() or self.main.io.link_lost or self.main.demo:
            self.status.setText("请先连接真实驱动器。")
            self.start_button.setEnabled(False)
            return

        self._prepared_at = 0.0
        self.start_button.setEnabled(False)
        self.result.clear()
        if not self.main.send(CMD["disable"]):
            self.status.setText("失能命令发送失败，请检查串口。")
            return
        self.main._set_enable_requested(False)
        if not self.main.send(CMD["opmode"], 1.0):
            self.status.setText("速度模式命令发送失败，请检查串口。")
            return
        self.main._mode = 1
        self.main.mode_buttons[1].setChecked(True)
        self.main._apply_target(1)
        if not self.main.send(CMD["velocity"], 0.0):
            self.status.setText("零速目标发送失败，请检查串口。")
            return
        self.main.clear_data()
        for name in ("phase", "phase_vel", "vel", "vel_set", "Iq", "Iq_set",
                     "nfo_phase", "nfo_phase_vel", "nfo_phase_error",
                     "nfo_flux", "nfo_valid", "nfo_flux_phase",
                     "nfo_valpha", "nfo_vbeta",
                     "duty_a_base", "duty_b_base", "duty_c_base",
                     "duty_a_comp", "duty_b_comp", "duty_c_comp"):
            channel = index_of(name)
            if channel is not None:
                self.main.model.set_shown(channel, True)
        self.main._sync_plots()
        self.main.request_config()
        self.main.request_statusword()
        self._prepared_at = time.monotonic()
        self._last_status_request = self._prepared_at
        self._last_preflight_request = self._prepared_at
        self.status.setText("已失能并切到速度模式，正在检查校准、参数和故障状态…")

    def _preflight(self):
        now = time.monotonic()
        if (self._prepared_at and
                (self.main._last_waveform_at < self._prepared_at or
                 now - self.main._last_waveform_at > 2.0)):
            return ["实时波形不新鲜，请检查设备遥测"], None
        if now - self.main._device_config_at > self.STATUS_FRESH_SECONDS:
            return ["设备参数读数已过期"], None
        if now - self.main._device_status_at > self.STATUS_FRESH_SECONDS:
            return ["设备状态读数已过期"], None
        errors, minimum_rps = evaluate_nfo_preflight(
            self.main._device_config, self.main._device_status
        )
        if minimum_rps is not None:
            maximum_rps = self.main._device_config["VLIM"]
            self.speed.setMinimum(minimum_rps)
            self.speed.setMaximum(min(maximum_rps, 10.0))
            self.speed.setValue(min(max(self.speed.value(), minimum_rps),
                                    self.speed.maximum()))
        return errors, minimum_rps

    def _tick(self):
        if not self.main.io.is_open() or self.main.io.link_lost:
            if self._running:
                self._abort("串口断开，测试已终止")
            else:
                self.start_button.setEnabled(False)
                self.status.setText("设备未连接。连接后可执行准备检查。")
            return

        now = time.monotonic()
        status = self.main._device_status
        if self._prepared_at and now - self._last_status_request >= 0.8:
            self.main.request_statusword()
            self._last_status_request = now

        if (self._prepared_at and not self._running and
                now - self.main._device_config_at > 2.0 and
                now - self._last_preflight_request >= 1.5):
            self.main.request_config()
            self._last_preflight_request = now

        if self._running and self._state == "disarming":
            if (status is not None and
                    self.main._device_status_at >= self._disarm_requested_at and
                    status["armed"] == 0 and
                    status["on"] == 0):
                self._finalize(disarm_confirmed=True)
            elif now >= self._stage_deadline:
                self.main.send(CMD["disable"])
                self.main.request_statusword()
                self._finalize(disarm_confirmed=False)
            return

        if not self._running:
            if self._prepared_at:
                errors, minimum = self._preflight()
                if (now - self.main._last_waveform_at > 2.0 or
                        self.main._last_waveform_at < self._prepared_at):
                    errors.append("尚无新鲜波形数据，请检查实时遥测流")
                if errors:
                    self.start_button.setEnabled(False)
                    self.status.setText("准备未通过\n• " + "\n• ".join(errors))
                else:
                    self._minimum_rps = minimum
                    cfg = self.main._device_config
                    self.status.setText(
                        "准备通过  档位=%s  极对数=%d  R=%.5g Ω  L=%.5g H  "
                        "磁链=%.5g Wb\nNFO 有效门限约 %.1f rpm，"
                        "测试速度下限 %.1f rpm，当前 %.2f rps。"
                        % (self._profile_name(cfg.get("PROF")), int(cfg["PP"]),
                           cfg["R"], cfg["L"], cfg["LAM"],
                           600.0 / cfg["PP"], minimum * 60.0,
                           self.speed.value())
                    )
                    self.start_button.setEnabled(True)
            return

        status = self.main._device_status
        if status is not None and now - self.main._device_status_at <= 1.5:
            if status["errors"]:
                self._abort("设备报告故障 0x%04X，测试已失能" % status["errors"])
                return
        elif now - self.main._device_status_at > 1.5:
            self._abort("设备状态回读超时，测试已停止并失能")
            return
        if now - self.main._last_waveform_at > 1.5:
            self._abort("实时波形中断，测试已停止并失能")
            return
        if self.main._last_fault not in (None, 0):
            self._abort("检测到故障码 0x%04X，测试已失能" % self.main._last_fault)
            return

        if self._state == "arming":
            if status is not None and status["armed"] and status["on"]:
                self._run_stage("正向", self.speed.value())
            elif now >= self._stage_deadline:
                self._abort("使能状态未确认，测试已失能")
        elif self._state in ("positive", "negative", "zero"):
            if status is not None and (not status["armed"] or not status["on"]):
                self._abort("设备已退出使能状态，测试已停止")
                return
            if now >= self._stage_deadline:
                if self._state == "positive":
                    self._run_stage("反向", -self.speed.value())
                elif self._state == "negative":
                    self._run_stage("回零", 0.0, hold_seconds=2.0)
                else:
                    self._finish()

    def start_test(self):
        if self._running:
            return
        if self.main._nfo_busy():
            self.status.setText("请先失能，再开始并行观测测试。")
            return
        errors, minimum = self._preflight()
        if errors:
            self.status.setText("请重新执行准备检查。\n• " + "\n• ".join(errors))
            self.start_button.setEnabled(False)
            return
        if not self.safety.isChecked():
            self.status.setText("先确认电机和负载区域安全。")
            return
        if self.speed.value() < minimum:
            self.status.setText("测试速度需高于 NFO 的有效门限 %.2f rps。" % minimum)
            return

        answer = QMessageBox.question(
            self, "确认电机运动",
            "即将按速度模式运行 +%.2f rps、−%.2f rps，各 %.0f 秒，最后给零速并失能。\n"
            "确认机械区域安全并开始吗？" %
            (self.speed.value(), self.speed.value(), self.duration.value()),
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
        )
        if answer != QMessageBox.Yes:
            return

        self.main.clear_data()
        self.main._record_context = (
            "NFO并行测试，正反向速度=%.3f rps，每方向=%.0f s，最后零速2 s"
            % (self.speed.value(), self.duration.value())
        )
        self.main._start_record()
        if not self.main.send(CMD["enable"]):
            self._abort("使能命令发送失败")
            return
        self.main._set_enable_requested(True)
        self._running = True
        self._state = "arming"
        self._lock_drive_controls(True)
        self._stage_deadline = time.monotonic() + 3.0
        self._last_status_request = 0.0
        self.start_button.setEnabled(False)
        self.prepare_button.setEnabled(False)
        self.abort_button.setEnabled(True)
        self.status.setText("已开始录波，等待设备确认使能…")

    def _run_stage(self, label, target, hold_seconds=None):
        if not self.main.send(CMD["velocity"], target):
            self._abort("速度目标发送失败")
            return
        self.main.ent_target.setText("%.3f" % target)
        self._state = {"正向": "positive", "反向": "negative",
                       "回零": "zero"}[label]
        duration = self.duration.value() if hold_seconds is None else hold_seconds
        self._stage_deadline = time.monotonic() + duration
        self.status.setText("正在测试 %s，目标 %.3f rps，剩余 %.0f s" %
                            (label, target, duration))

    def abort_test(self):
        self._abort("用户停止测试")

    def _abort(self, message):
        was_running = self._running
        self._running = False
        self._state = "idle"
        self._lock_drive_controls(False)
        if self.main.io.is_open() and not self.main.io.link_lost:
            self.main.send(CMD["disable"])
        self.main._set_enable_requested(False)
        self.abort_button.setEnabled(False)
        self.prepare_button.setEnabled(True)
        if was_running:
            path = self.main._stop_record(auto=True, notify=False)
            if path:
                self.result.setText("录波已保存到\n" + path)
        self.main._record_context = None
        self.status.setText(message)

    def _finish(self):
        self._state = "disarming"
        self._stage_deadline = time.monotonic() + 2.0
        self._disarm_requested_at = time.monotonic()
        self.main._set_enable_requested(False)
        if not self.main.send(CMD["disable"]):
            self._finalize(disarm_confirmed=False)
            return
        self.main.request_statusword()
        self._last_status_request = time.monotonic()
        self.status.setText("测试完成，等待设备确认失能…")

    def _finalize(self, disarm_confirmed):
        self._running = False
        self._state = "idle"
        self._lock_drive_controls(False)
        path = self.main._stop_record(auto=True, notify=False)
        self.main._record_context = None
        self.abort_button.setEnabled(False)
        self.prepare_button.setEnabled(True)
        summary = self._summarize_record()
        parts = [summary] if summary else []
        parts.append("设备已确认失能" if disarm_confirmed else
                     "失能命令或回读未能确认，请检查驱动器")
        parts.append("录波已保存到\n" + path if path else "没有生成录波文件")
        self.result.setText("\n".join(parts))
        self.status.setText("流程结束。" if disarm_confirmed else
                            "流程停止，但设备失能状态未能确认，请检查驱动器。")

    def _summarize_record(self):
        recorder = self.main.recorder
        valid_index = index_of("nfo_valid")
        error_index = index_of("nfo_phase_error")
        raw_phase_index = index_of("nfo_flux_phase")
        encoder_phase_index = index_of("phase")
        if valid_index is None or error_index is None or recorder.count == 0:
            return ""

        def metrics(start_seconds, end_seconds=None):
            start = max(0, int(start_seconds * recorder.fs))
            end = recorder.count
            if end_seconds is not None:
                end = min(end, int(end_seconds * recorder.fs))
            if end <= start:
                return None
            valid = recorder.bufs[valid_index][start:end]
            errors = recorder.bufs[error_index][start:end]
            raw_phase = recorder.bufs[raw_phase_index][start:end]
            encoder_phase = recorder.bufs[encoder_phase_index][start:end]
            valid_count = sum(1 for value in valid if value > 0.5)
            finite_errors = [abs(value) for value in errors if math.isfinite(value)]
            raw_errors = [
                abs(math.remainder(raw - encoder, 2.0 * math.pi))
                for raw, encoder in zip(raw_phase, encoder_phase)
                if math.isfinite(raw) and math.isfinite(encoder)
            ]
            fraction = 100.0 * valid_count / (end - start)
            maximum = max(finite_errors) if finite_errors else float("nan")
            raw_maximum = max(raw_errors) if raw_errors else float("nan")
            return fraction, maximum, raw_maximum

        overall = metrics(0.0)
        if overall is None:
            return ""
        lines = ["全程 NFO有效 %.1f%%，PLL角差峰值 %.3f rad，NLFO原始角差峰值 %.3f rad" % overall]
        velocity_events = []
        for event_time, name, text in recorder.events:
            if name != "velocity" or "=" not in text:
                continue
            try:
                target = float(text.split("=", 1)[1])
            except ValueError:
                continue
            velocity_events.append((event_time, target))
        for index, (start, target) in enumerate(velocity_events):
            if target == 0.0:
                continue
            end = (velocity_events[index + 1][0]
                   if index + 1 < len(velocity_events)
                   else None)
            values = metrics(start, end)
            if values is not None:
                direction = "正向" if target > 0 else "反向"
                lines.append(
                    "%s目标 %.2f rps：NFO有效 %.1f%%，PLL角差峰值 %.3f rad，"
                    "NLFO原始角差峰值 %.3f rad"
                    % (direction, target, *values)
                )
        return "\n".join(lines)

    @staticmethod
    def _profile_name(value):
        profiles = {0: "4310", 1: "5210", 2: "2312"}
        try:
            return profiles.get(int(value), "未知")
        except (TypeError, ValueError):
            return "未知"

    def _lock_drive_controls(self, locked):
        controls = [
            *self.main.mode_buttons,
            self.main.btn_enable,
            self.main.btn_calib,
            self.main.btn_anticog,
            self.main.btn_anticog_sweep,
            self.main.btn_zero,
            self.main.btn_record,
            self.main.cb_motor,
            self.main.cb_anticog,
            self.main.cb_ff,
            self.main.ent_target,
            self.main.sld_target,
            self.main.btn_send_target,
            *self.main.left.steppers.values(),
            self.main.left.btn_save,
            self.main.left.btn_reset,
        ]
        for control in controls:
            control.setEnabled(not locked)
        self.main._refresh_nfo_controls()

    def closeEvent(self, event):
        if self._running:
            self._abort("窗口关闭，测试已失能")
        super().closeEvent(event)
