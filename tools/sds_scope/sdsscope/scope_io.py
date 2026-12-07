# -*- coding: utf-8 -*-
"""示波器连接层: 真实 SCPI 客户端 + 无硬件 demo 客户端.

真实客户端直接复用 tools/sds824_scope.py, 协议部分不再重写:
  - Socket 5025, 命令以 \\n 结尾
  - 波形 = :WAVeform:PREamble? + :WAVeform:DATA?
  - 截图 = :PRINt? PNG
"""

from __future__ import annotations

import math
import re
import sys
import time
from pathlib import Path
from typing import Iterable

from PySide6.QtCore import QBuffer, QByteArray, Qt
from PySide6.QtGui import QColor, QImage, QPainter, QPen

_TOOLS = Path(__file__).resolve().parents[2]
if str(_TOOLS) not in sys.path:
    sys.path.insert(0, str(_TOOLS))

from sds824_scope import CHANNELS, MEAS_ITEMS, Sds824Client, WaveDesc  # noqa: E402

CHANNEL_COLORS = {
    "C1": "#d9a017",
    "C2": "#1a73e8",
    "C3": "#1a9d4b",
    "C4": "#8b5cf6",
}
DEFAULT_HOST = "169.254.134.73"
DEFAULT_PORT = 5025


def make_client(host: str, port: int, demo: bool, timeout: float = 1.5):
    """返回未打开连接的客户端对象, 用 with 语句进入."""
    if demo:
        return DemoScope(timeout=timeout)
    return Sds824Client(host=host, port=port, timeout=timeout)


def fetch_status(client, measure_on: bool = True) -> dict:
    """取一次静态状态; 真实客户端有自己的同名方法, demo 走通用实现."""
    if hasattr(client, "status_snapshot") and type(client).__name__ == "Sds824Client":
        return client.status_snapshot(measure_on=measure_on)
    snap = {
        "idn": client.query_line("*IDN?"),
        "trigger_status": client.query_line(":TRIGger:STATus?"),
        "timebase_scale_s": client.query_float(":TIMebase:SCALe?"),
        "timebase_delay_s": client.query_float(":TIMebase:DELay?"),
        "sample_rate_hz": client.query_float(":ACQuire:SRATe?"),
        "memory_depth": client.query_line(":ACQuire:MDEPth?"),
        "channels": {},
        "measurements": {},
    }
    for ch in CHANNELS:
        info = client.channel_info(ch)
        snap["channels"][ch] = info
        if measure_on and info["on"]:
            snap["measurements"][ch] = client.measure_channel(ch)
    return snap


def time_axis(desc: WaveDesc, samples: list[float]) -> list[float]:
    """把波形样本换算成相对触发点的秒坐标."""
    if not samples:
        return []
    dt = desc.dt_sample
    t0 = desc.h_offset - desc.wave_array_count * desc.h_interval * 0.5
    return [t0 + i * dt for i in range(len(samples))]


class DemoScope:
    """无硬件演示客户端, 接口与 Sds824Client 中用到的部分一致."""

    def __init__(self, host: str = "demo", port: int = 5025, timeout: float = 1.0):
        self.host = host
        self.port = port
        self.timeout = timeout
        self._on = {ch: i < 3 for i, ch in enumerate(CHANNELS)}
        self._mode = "AUTO"
        self._running = True
        self._phase = 0.0
        self._tick = 0
        self._log: list[str] = []

    def __enter__(self) -> "DemoScope":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        return None

    # ---------- SCPI 基础 ----------
    def send(self, cmd: str) -> None:
        c = cmd.strip().upper()
        self._log.append(c)
        if c.startswith((":TRIG:RUN", ":TRIGGER:RUN")):
            self._running = True
        elif c.startswith((":TRIG:STOP", ":TRIGGER:STOP")):
            self._running = False
        elif "SING" in c and "MODE" in c:
            self._mode = "SINGle"
            self._running = True
        elif "NORM" in c and "MODE" in c:
            self._mode = "NORMal"
        elif "AUTO" in c and "MODE" in c:
            self._mode = "AUTO"
        elif c.startswith(":AUTOSET"):
            self._on = {ch: True for ch in CHANNELS}
        m = re.match(r":CHANNEL(\d):SWITCH\s+(ON|OFF)$", c)
        if m:
            self._on[f"C{m.group(1)}"] = m.group(2) == "ON"

    def query_line(self, cmd: str) -> str:
        c = cmd.strip().upper()
        if c == "*IDN?":
            return "Siglent Technologies,SDS824X HD,SDS824XHD-Demo,1.0.0"
        if c in (":TRIG:STAT?", ":TRIGGER:STATUS?"):
            return "Auto" if self._running else "Stop"
        if c in (":TRIG:MODE?", ":TRIGGER:MODE?"):
            return self._mode
        if c in (":TIMEB:SCAL?", ":TIMEBASE:SCALE?"):
            return "2.000E-04"
        if c in (":TIMEB:DEL?", ":TIMEBASE:DELAY?"):
            return "0.000E+00"
        if c in (":ACQ:SRAT?", ":ACQUIRE:SRATE?"):
            return "2.000E+09"
        if c in (":ACQ:MDEP?", ":ACQUIRE:MDEPTH?"):
            return "14000000"
        if c in (":WAV:MAXP?", ":WAVEFORM:MAXPOINT?"):
            return "5000000"
        m = re.match(r":CHANNEL(\d):SWITCH\?$", c)
        if m:
            return "ON" if self._on[f"C{m.group(1)}"] else "OFF"
        m = re.match(r":CHANNEL(\d):(SCALE|OFFSET|PROBE|UNIT|COUPLING)\?$", c)
        if m:
            idx = int(m.group(1)) - 1
            field = m.group(2)
            if field == "SCALE":
                return ("500E-03", "1.000E+00", "200E-03", "100E-03")[idx]
            if field == "OFFSET":
                return ("0.000E+00", "-0.500E+00", "1.000E+00", "0.000E+00")[idx]
            if field == "PROBE":
                return "1.000E+00"
            if field == "UNIT":
                return "V"
            return "DC"
        return "0"

    def query_float(self, cmd: str) -> float | None:
        try:
            return float(self.query_line(cmd))
        except ValueError:
            return None

    def channel_info(self, ch: str) -> dict:
        idx = ch[1:]
        return {
            "channel": ch,
            "on": self.query_line(f":CHANnel{idx}:SWITch?") == "ON",
            "switch": self.query_line(f":CHANnel{idx}:SWITch?"),
            "scale": self.query_float(f":CHANnel{idx}:SCALe?"),
            "offset": self.query_float(f":CHANnel{idx}:OFFSet?"),
            "probe": self.query_float(f":CHANnel{idx}:PROBe?"),
            "unit": self.query_line(f":CHANnel{idx}:UNIT?"),
            "coupling": self.query_line(f":CHANnel{idx}:COUPling?"),
        }

    # ---------- 波形 ----------
    def _samples(self, ch: str, count: int) -> list[float]:
        t = [i * (2e-3 / count) for i in range(count)]
        phase = self._phase if self._running else 0.0
        if ch == "C1":
            return [1.8 * math.sin(2 * math.pi * 1000 * x + phase) for x in t]
        if ch == "C2":
            return [0.9 * math.sin(2 * math.pi * 2000 * x + phase + 0.7) for x in t]
        if ch == "C3":
            return [0.45 * math.cos(2 * math.pi * 500 * x + phase) for x in t]
        return [0.25 * math.sin(2 * math.pi * 3000 * x + phase + 1.2) for x in t]

    def read_waveform(self, ch: str, max_points: int = 4000, width: str = "WORD"):
        count = max(2, min(4000, max_points if max_points > 0 else 4000))
        samples = self._samples(ch, count)
        self._tick += 1
        self._phase += 0.14
        unit = self.query_line(f":CHANnel{ch[1:]}:UNIT?")
        desc = WaveDesc(
            comm_type=1,
            comm_order=1,
            wave_array_count=count,
            sparsing_factor=1,
            v_gain=1.0,
            v_offset=0.0,
            code_per_div=7680.0,
            adc_bit=16,
            h_interval=2e-3 / count,
            h_offset=1e-3,
            probe=1.0,
            unit=unit,
        )
        return desc, samples

    def max_waveform_points(self) -> int:
        return 5_000_000

    def measure_channel(self, ch: str, items: Iterable[str] = MEAS_ITEMS):
        s = self._samples(ch, 2000)
        vmin, vmax = min(s), max(s)
        mean = sum(s) / len(s)
        rms = math.sqrt(sum(x * x for x in s) / len(s))
        freq = {"C1": 1000.0, "C2": 2000.0, "C3": 500.0, "C4": 3000.0}[ch]
        values = {
            "FREQ": freq,
            "PER": 1.0 / freq,
            "PKPK": vmax - vmin,
            "AMPL": vmax - vmin,
            "MAX": vmax,
            "MIN": vmin,
            "MEAN": mean,
            "RMS": rms,
        }
        return {k: values.get(k) for k in items}

    def capture_png(self) -> bytes:
        """生成一张示意截图, 便于 demo 模式验证截图链路."""
        img = QImage(1024, 600, QImage.Format_RGB32)
        img.fill(QColor("#ffffff"))
        p = QPainter(img)
        p.setPen(QPen(QColor("#dfe3e9"), 1))
        for x in range(0, 1024, 102):
            p.drawLine(x, 0, x, 600)
        for y in range(0, 600, 60):
            p.drawLine(0, y, 1024, y)
        for i, ch in enumerate(CHANNELS):
            if not self._on[ch]:
                continue
            p.setPen(QPen(QColor(CHANNEL_COLORS[ch]), 2))
            phase = self._phase
            for x in range(0, 1023):
                t = x / 1023.0
                v = math.sin(2 * math.pi * (1 + i) * t + phase)
                y = 300 - v * (90 - 12 * i) - i * 70
                if x == 0:
                    last = (x, y)
                else:
                    p.drawLine(last[0], last[1], x, y)
                    last = (x, y)
        p.setPen(QPen(QColor("#1f2328")))
        p.drawText(16, 32, "SDS824X HD  DEMO SCREEN")
        p.end()
        buf = QBuffer()
        buf.open(QBuffer.WriteOnly)
        img.save(buf, "PNG")
        return bytes(QByteArray(buf.data()))
