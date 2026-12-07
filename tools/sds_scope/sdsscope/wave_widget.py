# -*- coding: utf-8 -*-
"""四通道波形绘制控件: 时间轴 + 电压轴 + 网格 + 图例."""

from __future__ import annotations

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QPainter, QPainterPath, QPen, QPolygonF
from PySide6.QtWidgets import QWidget

from . import theme
from .scope_io import CHANNEL_COLORS


def _time_unit(span_s: float) -> tuple[float, str]:
    """选一个合适的时间单位, 返回 (倍率, 名称)."""
    if span_s <= 0:
        return 1e3, "ms"
    if span_s < 2e-3:
        return 1e6, "µs"
    if span_s < 2.0:
        return 1e3, "ms"
    return 1.0, "s"


class WaveformWidget(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("WaveCanvas")
        self.setMinimumSize(420, 260)
        self.setAttribute(Qt.WA_StyledBackground, True)
        self._t: list[float] = []
        self._series: dict[str, list[float]] = {}
        self._enabled: set[str] = set()
        self._cursor: float | None = None

    def set_waveforms(self, t, series: dict[str, list[float]], enabled) -> None:
        self._t = list(t)
        self._series = {k: list(v) for k, v in series.items()}
        self._enabled = set(enabled)
        self.update()

    def clear(self) -> None:
        self._t = []
        self._series = {}
        self.update()

    def paintEvent(self, ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        p.fillRect(self.rect(), QColor(theme.PANEL))

        w, h = self.width(), self.height()
        box = QRectF(62.0, 14.0, w - 78.0, h - 48.0)
        if box.width() < 40 or box.height() < 30:
            return

        # 圆角白底 + 描边, 四角透出面板底色
        path = QPainterPath()
        path.addRoundedRect(box.adjusted(0.5, 0.5, -0.5, -0.5), 9, 9)
        p.fillPath(path, QColor(theme.PANEL))
        p.setPen(QPen(QColor(theme.BORDER), 1.0))
        p.drawPath(path)

        x0, y0, x1, y1 = box.left(), box.top(), box.right(), box.bottom()
        visible = [(k, v) for k, v in self._series.items()
                   if k in self._enabled and len(v) == len(self._t) and v]
        if not visible:
            p.setPen(QPen(QColor(theme.FG_FAINT)))
            p.drawText(box, Qt.AlignCenter, "连接示波器后显示波形")
            return

        lo = min(min(v) for _, v in visible)
        hi = max(max(v) for _, v in visible)
        if hi - lo < 1e-9:
            lo, hi = lo - 1.0, hi + 1.0
        pad = (hi - lo) * 0.12
        lo, hi = lo - pad, hi + pad

        t0, tn = self._t[0], self._t[-1]
        if tn - t0 < 1e-12:
            tn = t0 + 1e-9

        def px(t: float) -> float:
            return x0 + (t - t0) / (tn - t0) * box.width()

        def py(v: float) -> float:
            return y1 - (v - lo) / (hi - lo) * box.height()

        # 网格: 10 列 x 8 行
        p.setPen(QPen(QColor(theme.PLOT_GRID), 1))
        for i in range(1, 10):
            x = x0 + box.width() * i / 10.0
            p.drawLine(x, y0, x, y1)
        for i in range(1, 8):
            y = y0 + box.height() * i / 8.0
            p.drawLine(x0, y, x1, y)

        # 零线
        if lo < 0 < hi:
            p.setPen(QPen(QColor(theme.BORDER_LT), 1, Qt.DashLine))
            p.drawLine(x0, py(0.0), x1, py(0.0))

        # 曲线
        n = len(self._t)
        step = max(1, n // 2500)
        for ch, values in visible:
            poly = QPolygonF()
            for i in range(0, n, step):
                poly.append(QPointF(px(self._t[i]), py(values[i])))
            if (n - 1) % step:
                poly.append(QPointF(px(self._t[-1]), py(values[-1])))
            p.setPen(QPen(QColor(CHANNEL_COLORS.get(ch, theme.ACCENT)), 1.6))
            p.drawPolyline(poly)

        # 坐标轴文字
        p.setPen(QPen(QColor(theme.FG_DIM)))
        f = p.font()
        f.setPointSize(8)
        p.setFont(f)
        scale, unit = _time_unit(tn - t0)
        for i in range(11):
            t = t0 + (tn - t0) * i / 10.0
            x = x0 + box.width() * i / 10.0
            label = f"{(t - t0) * scale:.2f}"
            tw = p.fontMetrics().horizontalAdvance(label)
            p.drawText(QRectF(x - tw / 2, y1 + 3, tw + 2, 15), Qt.AlignCenter, label)
        p.drawText(QRectF(x1 - 30, y1 + 3, 34, 15), Qt.AlignRight, unit)
        for i in range(9):
            v = hi - (hi - lo) * i / 8.0
            y = y0 + box.height() * i / 8.0
            label = f"{v:+.2f}"
            p.drawText(QRectF(4, y - 7, 54, 14), Qt.AlignRight, label)
        p.drawText(QRectF(4, y0 - 13, 54, 14), Qt.AlignRight, "V")

        # 图例
        lx, ly = x0 + 10, y0 + 10
        for ch, values in visible:
            p.setPen(QPen(QColor(CHANNEL_COLORS.get(ch, theme.ACCENT)), 3))
            p.drawLine(lx, ly + 5, lx + 16, ly + 5)
            vpp = max(values) - min(values)
            p.setPen(QPen(QColor(theme.FG)))
            p.drawText(lx + 22, ly + 9, f"{ch}  {vpp:.2f} Vpp")
            ly += 17
