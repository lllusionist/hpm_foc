# -*- coding: utf-8 -*-
"""独立示波器上位机主窗口.

布局: 顶部连接/触发工具条, 左侧实时波形 + SCPI 终端, 右侧状态/通道/测量/截图.
"""

from __future__ import annotations

from pathlib import Path

from PySide6.QtCore import Qt, QTimer, QSignalBlocker
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import (
    QWidget, QFrame, QLabel, QPushButton, QLineEdit, QPlainTextEdit,
    QVBoxLayout, QHBoxLayout, QGridLayout, QSplitter, QScrollArea,
    QTableWidget, QTableWidgetItem, QHeaderView, QCheckBox, QSpinBox,
    QFileDialog, QSizePolicy,
)

from . import theme
from .scope_io import (
    CHANNELS, CHANNEL_COLORS, DEFAULT_HOST, DEFAULT_PORT,
    DemoScope, fetch_status, make_client, time_axis,
)
from .wave_widget import WaveformWidget

MEAS_ROWS = (
    ("FREQ", "频率"), ("PER", "周期"), ("PKPK", "峰峰值"),
    ("RMS", "有效值"), ("MEAN", "平均值"), ("MAX", "最大"), ("MIN", "最小"),
)


def _card(title: str) -> tuple[QFrame, QVBoxLayout]:
    f = QFrame()
    f.setObjectName("Card")
    v = QVBoxLayout(f)
    v.setContentsMargins(10, 8, 10, 10)
    v.setSpacing(6)
    t = QLabel(title)
    t.setObjectName("CardTitle")
    v.addWidget(t)
    theme.shadow(f)
    return f, v


def _dot(color: str, size: int = 9) -> QFrame:
    d = QFrame()
    d.setFixedSize(size, size)
    d.setStyleSheet(
        "background:%s;border-radius:%dpx;border:1px solid rgba(0,0,0,0.08);"
        % (color, size // 2)
    )
    return d


class MainWindow(QWidget):
    def __init__(self, host: str = DEFAULT_HOST, port: int = DEFAULT_PORT,
                 demo: bool = False, points: int = 4000,
                 interval_ms: int = 500, parent=None):
        super().__init__(parent)
        self.host = host
        self.port = port
        self.demo = demo
        self.points = points
        self.interval_ms = interval_ms

        self.client = None
        self.status: dict = {}
        self.waves: dict[str, list[float]] = {}
        self.t_axis: list[float] = []
        self.enabled: set[str] = {ch for ch in CHANNELS[:3]}
        self._busy = False
        self._poll_count = 0
        self._png: bytes | None = None

        self.setWindowTitle("SDS800XHD 示波器上位机" + ("  [DEMO]" if demo else ""))
        self.resize(1440, 880)
        self._build_ui()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._poll)

        if demo:
            self._connect()

    # ---------------- UI ----------------
    def _build_ui(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(9)

        bar = QFrame()
        bar.setObjectName("TitleBar")
        h = QHBoxLayout(bar)
        h.setContentsMargins(12, 0, 12, 0)
        h.setSpacing(8)
        title = QLabel("SDS800XHD 示波器上位机")
        title.setObjectName("TitleText")
        h.addWidget(title)
        h.addStretch(1)
        self.conn_pill = QLabel("DEMO" if self.demo else "未连接")
        self.conn_pill.setObjectName("ConnPill")
        h.addWidget(self.conn_pill)
        self.msg = QLabel("")
        self.msg.setObjectName("Dim")
        h.addWidget(self.msg)
        root.addWidget(bar)

        root.addWidget(self._build_toolbar())

        split = QSplitter(Qt.Horizontal)
        split.addWidget(self._build_left())
        split.addWidget(self._build_right())
        split.setStretchFactor(0, 1)
        split.setStretchFactor(1, 0)
        split.setSizes([1010, 330])
        root.addWidget(split, 1)

    def _build_toolbar(self) -> QFrame:
        card = QFrame()
        card.setObjectName("Toolbar")
        v = QVBoxLayout(card)
        v.setContentsMargins(10, 8, 10, 8)
        v.setSpacing(7)
        theme.shadow(card)

        row = QHBoxLayout()
        row.setSpacing(8)
        row.addWidget(QLabel("IP"))
        self.ed_host = QLineEdit(self.host)
        self.ed_host.setFixedWidth(150)
        row.addWidget(self.ed_host)
        row.addWidget(QLabel("端口"))
        self.sp_port = QSpinBox()
        self.sp_port.setRange(1, 65535)
        self.sp_port.setValue(self.port)
        self.sp_port.setFixedWidth(72)
        row.addWidget(self.sp_port)
        self.btn_conn = QPushButton("连接")
        self.btn_conn.setObjectName("Primary")
        self.btn_conn.clicked.connect(self._toggle_connect)
        row.addWidget(self.btn_conn)
        row.addSpacing(10)
        for text, tip, slot in (
            ("运行", "连续采集 (:TRIGger:RUN)", self._run),
            ("停止", "停止采集 (:TRIGger:STOP)", self._stop),
            ("单次", "单次触发后停止", self._single),
            ("自动设置", "自动设置 (:AUToset)", self._autoset),
        ):
            b = QPushButton(text)
            b.setToolTip(tip)
            b.clicked.connect(slot)
            row.addWidget(b)
        row.addStretch(1)
        row.addWidget(QLabel("点数"))
        self.sp_points = QSpinBox()
        self.sp_points.setRange(100, 50000)
        self.sp_points.setSingleStep(500)
        self.sp_points.setValue(self.points)
        self.sp_points.setFixedWidth(84)
        row.addWidget(self.sp_points)
        row.addWidget(QLabel("刷新"))
        self.sp_interval = QSpinBox()
        self.sp_interval.setRange(100, 5000)
        self.sp_interval.setSingleStep(100)
        self.sp_interval.setValue(self.interval_ms)
        self.sp_interval.setSuffix(" ms")
        self.sp_interval.setFixedWidth(90)
        row.addWidget(self.sp_interval)
        v.addLayout(row)

        row2 = QHBoxLayout()
        row2.setSpacing(8)
        self.lbl_dev = QLabel("设备: —")
        self.lbl_dev.setObjectName("Dim")
        row2.addWidget(self.lbl_dev)
        self.lbl_trig = QLabel("触发: —")
        self.lbl_trig.setObjectName("Dim")
        row2.addWidget(self.lbl_trig)
        self.lbl_tb = QLabel("时基: —")
        self.lbl_tb.setObjectName("Dim")
        row2.addWidget(self.lbl_tb)
        self.lbl_sr = QLabel("采样率: —")
        self.lbl_sr.setObjectName("Dim")
        row2.addWidget(self.lbl_sr)
        self.lbl_mem = QLabel("存储: —")
        self.lbl_mem.setObjectName("Dim")
        row2.addWidget(self.lbl_mem)
        row2.addStretch(1)
        v.addLayout(row2)
        return card

    def _build_left(self) -> QWidget:
        w = QWidget()
        v = QVBoxLayout(w)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(9)

        wave_card, wc = _card("实时波形")
        self.wave = WaveformWidget()
        wc.addWidget(self.wave, 1)
        v.addWidget(wave_card, 1)

        term_card, tc = _card("SCPI 终端")
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(300)
        self.log.setObjectName("LogView")
        tc.addWidget(self.log, 1)
        line = QHBoxLayout()
        line.setSpacing(7)
        self.ed_scpi = QLineEdit()
        self.ed_scpi.setPlaceholderText("输入 SCPI 指令, 回车发送; 例如 :MEASure:SIMPle:VALue? PKPK")
        self.ed_scpi.returnPressed.connect(self._send_scpi)
        line.addWidget(self.ed_scpi, 1)
        btn = QPushButton("发送")
        btn.clicked.connect(self._send_scpi)
        line.addWidget(btn)
        tc.addLayout(line)
        v.addWidget(term_card, 0)
        return w

    def _build_right(self) -> QWidget:
        outer = QWidget()
        outer.setFixedWidth(372)
        ov = QVBoxLayout(outer)
        ov.setContentsMargins(0, 0, 0, 0)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        inner = QWidget()
        v = QVBoxLayout(inner)
        v.setContentsMargins(0, 0, 4, 0)
        v.setSpacing(9)

        # 通道
        ch_card, cc = _card("通道")
        self.ch_checks: dict[str, QCheckBox] = {}
        self.ch_info: dict[str, QLabel] = {}
        for ch in CHANNELS:
            row = QHBoxLayout()
            row.setSpacing(8)
            cb = QCheckBox(ch)
            cb.setChecked(ch in self.enabled)
            cb.toggled.connect(lambda on, c=ch: self._toggle_channel(c, on))
            row.addWidget(cb)
            row.addWidget(_dot(CHANNEL_COLORS[ch]))
            info = QLabel("—")
            info.setObjectName("Dim")
            row.addWidget(info, 1)
            self.ch_checks[ch] = cb
            self.ch_info[ch] = info
            cc.addLayout(row)
        v.addWidget(ch_card)

        # 测量
        meas_card, mc = _card("硬件测量")
        self.meas_table = QTableWidget(len(MEAS_ROWS), 5)
        self.meas_table.setHorizontalHeaderLabels(["项目", *CHANNELS])
        self.meas_table.setVerticalHeaderLabels([label for _, label in MEAS_ROWS])
        self.meas_table.horizontalHeader().setSectionResizeMode(QHeaderView.Fixed)
        self.meas_table.horizontalHeader().setDefaultSectionSize(60)
        self.meas_table.setColumnWidth(0, 46)
        self.meas_table.verticalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        self.meas_table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.meas_table.setAlternatingRowColors(True)
        f = self.meas_table.font()
        f.setPointSize(8)
        self.meas_table.setFont(f)
        for r in range(len(MEAS_ROWS)):
            for c in range(5):
                self.meas_table.setItem(r, c, QTableWidgetItem("—"))
        mc.addWidget(self.meas_table)
        v.addWidget(meas_card)

        # 截图
        img_card, ic = _card("示波器屏幕")
        self.screen = QLabel("未截图")
        self.screen.setObjectName("ScreenPreview")
        self.screen.setAlignment(Qt.AlignCenter)
        self.screen.setMinimumHeight(168)
        ic.addWidget(self.screen)
        row = QHBoxLayout()
        btn_refresh = QPushButton("刷新截图")
        btn_refresh.clicked.connect(self._screenshot)
        btn_save = QPushButton("保存 PNG")
        btn_save.clicked.connect(self._save_screenshot)
        row.addWidget(btn_refresh)
        row.addWidget(btn_save)
        ic.addLayout(row)
        v.addWidget(img_card)
        v.addStretch(1)

        scroll.setWidget(inner)
        ov.addWidget(scroll)
        return outer

    # ---------------- 连接 ----------------
    def _set_pill(self, text: str, on: bool):
        self.conn_pill.setText(text)
        self.conn_pill.setProperty("on", "1" if on else "0")
        self.conn_pill.style().unpolish(self.conn_pill)
        self.conn_pill.style().polish(self.conn_pill)

    def _note(self, text: str):
        self.msg.setText(text)

    def _log(self, text: str):
        self.log.appendPlainText(text)

    def _toggle_connect(self):
        if self.client is not None:
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        if self.client is not None:
            return
        host = self.ed_host.text().strip() or DEFAULT_HOST
        port = self.sp_port.value()
        try:
            c = make_client(host, port, self.demo)
            c.__enter__()
        except Exception as e:
            self._note(f"连接失败: {e}")
            self._set_pill("未连接", False)
            return
        self.client = c
        self.points = self.sp_points.value()
        self.interval_ms = self.sp_interval.value()
        self._set_pill("DEMO" if self.demo else "已连接", True)
        self.btn_conn.setText("断开")
        self._note("已连接 %s:%d" % (host, port))
        self._log(f">> 连接 {host}:{port} ({'demo' if self.demo else 'SCPI Socket'})")
        self._refresh_status(measure_on=True)
        self.timer.start(self.interval_ms)

    def _disconnect(self):
        self.timer.stop()
        if self.client is not None:
            try:
                self.client.__exit__(None, None, None)
            except Exception:
                pass
            self.client = None
        self.btn_conn.setText("连接")
        self._set_pill("未连接", False)
        self._note("已断开")
        self.wave.clear()
        self.waves.clear()
        self.t_axis = []

    def closeEvent(self, ev):
        self._disconnect()
        super().closeEvent(ev)

    # ---------------- 采集 ----------------
    def _poll(self):
        if self.client is None or self._busy:
            return
        self._busy = True
        try:
            self.points = self.sp_points.value()
            series: dict[str, list[float]] = {}
            t: list[float] = []
            for ch in list(self.enabled):
                desc, samples = self.client.read_waveform(ch, max_points=self.points)
                if not samples:
                    continue
                series[ch] = samples
                t = time_axis(desc, samples)
            self.t_axis = t
            self.waves = series
            self.wave.set_waveforms(t, series, self.enabled)

            self._poll_count += 1
            if self._poll_count % 5 == 0:
                self._refresh_status(measure_on=True)
            else:
                try:
                    st = self.client.query_line(":TRIGger:STATus?")
                    self.lbl_trig.setText(f"触发: {st}")
                except Exception:
                    pass
            self._note("刷新 %d 次 · %s" % (self._poll_count, "demo" if self.demo else "在线"))
        except Exception as e:
            self._note(f"采集失败: {e}")
            self._log(f"!! {e}")
            self._disconnect()
        finally:
            self._busy = False

    def _refresh_status(self, measure_on: bool = False):
        if self.client is None:
            return
        snap = fetch_status(self.client, measure_on=measure_on)
        self.status = snap
        self.lbl_dev.setText("设备: %s" % snap.get("idn", "—").split(",")[1].strip()
                             if "," in snap.get("idn", "") else "设备: —")
        self.lbl_trig.setText("触发: %s" % snap.get("trigger_status", "—"))
        tb = snap.get("timebase_scale_s")
        self.lbl_tb.setText("时基: %s" % ("—" if tb is None else f"{tb * 1e3:g} ms/div"))
        sr = snap.get("sample_rate_hz")
        self.lbl_sr.setText("采样率: %s" % ("—" if sr is None else f"{sr / 1e9:g} GSa/s" if sr >= 1e9 else f"{sr / 1e6:g} MSa/s"))
        self.lbl_mem.setText("存储: %s" % snap.get("memory_depth", "—"))

        for ch, info in snap.get("channels", {}).items():
            with QSignalBlocker(self.ch_checks[ch]):
                self.ch_checks[ch].setChecked(bool(info.get("on")))
            scale = info.get("scale")
            off = info.get("offset")
            unit = info.get("unit") or "V"
            self.ch_info[ch].setText(
                "—" if scale is None else f"{scale:g} {unit}/div · 偏移 {off:g} {unit}"
            )
        self.enabled = {ch for ch, info in snap.get("channels", {}).items() if info.get("on")}
        if self.waves:
            self.wave.set_waveforms(self.t_axis, self.waves, self.enabled)

        for r, (key, _) in enumerate(MEAS_ROWS):
            for c, ch in enumerate(CHANNELS, 1):
                val = snap.get("measurements", {}).get(ch, {}).get(key)
                self.meas_table.item(r, c).setText("—" if val is None else self._fmt(val, key))

    @staticmethod
    def _fmt(v: float, key: str) -> str:
        if key == "FREQ":
            if v >= 1e6:
                return f"{v / 1e6:.2f}M"
            if v >= 1e3:
                return f"{v / 1e3:.2f}k"
            return f"{v:.0f}"
        if key == "PER":
            return f"{v * 1e6:.1f}µs" if v < 1e-3 else f"{v * 1e3:.2f}ms"
        return f"{v:.4g}"

    # ---------------- 控制 ----------------
    def _toggle_channel(self, ch: str, on: bool):
        if ch in self.enabled and on:
            return
        self.enabled.add(ch) if on else self.enabled.discard(ch)
        if self.client is not None:
            try:
                self.client.send(f":CHANnel{ch[1:]}:SWITch {'ON' if on else 'OFF'}")
            except Exception as e:
                self._note(f"通道设置失败: {e}")
        self.wave.set_waveforms(self.t_axis, self.waves, self.enabled)

    def _run(self):
        self._scpi_action(":TRIGger:RUN", "连续采集")

    def _stop(self):
        self._scpi_action(":TRIGger:STOP", "已停止")

    def _single(self):
        if self.client is None:
            return
        try:
            self.client.send(":TRIGger:MODE SINGle")
            self.client.send(":TRIGger:RUN")
            self._note("单次触发已就绪")
        except Exception as e:
            self._note(f"触发失败: {e}")

    def _autoset(self):
        self._scpi_action(":AUToset", "自动设置完成")

    def _scpi_action(self, cmd: str, note: str):
        if self.client is None:
            self._note("请先连接示波器")
            return
        try:
            self.client.send(cmd)
            self._log(f"> {cmd}")
            self._note(note)
        except Exception as e:
            self._note(f"发送失败: {e}")

    def _send_scpi(self):
        if self.client is None:
            self._note("请先连接示波器")
            return
        cmd = self.ed_scpi.text().strip()
        if not cmd:
            return
        upper = cmd.upper()
        if "PRINT? PNG" in upper or "WAVEFORM:DATA?" in upper:
            self._log("> 二进制查询请用工具栏「刷新截图」或波形区")
            return
        try:
            if "?" in cmd:
                reply = self.client.query_line(cmd)
                self._log(f"> {cmd}\n< {reply}")
            else:
                self.client.send(cmd)
                self._log(f"> {cmd}")
        except Exception as e:
            self._log(f"> {cmd}\n!! {e}")

    # ---------------- 截图 ----------------
    def _screenshot(self):
        if self.client is None:
            self._note("请先连接示波器")
            return
        try:
            png = self.client.capture_png()
        except Exception as e:
            self._note(f"截图失败: {e}")
            return
        self._png = png
        img = QImage.fromData(png, "PNG")
        if img.isNull():
            self._note("截图数据无法解析")
            return
        pm = QPixmap.fromImage(img)
        self.screen.setPixmap(
            pm.scaled(self.screen.width() - 8, 200, Qt.KeepAspectRatio, Qt.SmoothTransformation)
        )
        self._note("截图已更新")

    def _save_screenshot(self):
        if not self._png:
            self._note("还没有截图")
            return
        path, _ = QFileDialog.getSaveFileName(self, "保存示波器截图", "scope.png", "PNG (*.png)")
        if not path:
            return
        Path(path).write_bytes(self._png)
        self._note(f"已保存 {path}")
