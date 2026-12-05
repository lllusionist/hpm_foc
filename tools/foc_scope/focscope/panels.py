# -*- coding: utf-8 -*-
"""界面组件: 标题栏 / 左侧控制面板 / 右侧数据面板 / 底部状态栏 / 通道设置对话框."""
from time import monotonic

from PySide6.QtCore import Qt, Signal, QRectF, QPointF, QSize, QEvent
from PySide6.QtGui import (QColor, QPainter, QPixmap, QPen, QBrush, QFont, QIcon,
                           QPolygonF)
from PySide6.QtWidgets import (
    QWidget, QFrame, QLabel, QPushButton, QToolButton, QComboBox, QLineEdit,
    QVBoxLayout, QHBoxLayout, QGridLayout, QSlider, QScrollArea, QDialog,
    QTableWidget, QTableWidgetItem, QHeaderView, QCheckBox, QAbstractItemView,
    QSizePolicy, QDoubleSpinBox, QStyle, QToolTip, QButtonGroup, QStackedWidget,
    QGraphicsDropShadowEffect,
)

from . import theme
from .channels import (CHANNELS, NCH, STATUS_ITEMS, WAVE_CHANNELS, DISPLAY_GROUPS,
                       DEFAULT_GROUP_ORDER, OTHER_GROUP, fault_texts, index_of,
                       normalize_group_order)
from .vofa_source import source_info
from .fwconfig import load as _load_fw

_FW = _load_fw()


def num(v, dec=3):
    if v is None:
        return "-"
    if v == 0:
        return "0"
    a = abs(v)
    if a >= 100000 or a < 0.001:
        return "%.3g" % v
    return ("%%.%df" % dec) % v


def dot(color, size=10):
    lb = QLabel()
    lb.setFixedSize(size, size)
    lb.setStyleSheet("background:%s;border-radius:%dpx;" % (color, size // 2))
    return lb


def card(title):
    """返回 (卡片 Frame, 内容垂直布局)."""
    f = QFrame()
    f.setObjectName("Card")
    v = QVBoxLayout(f)
    v.setContentsMargins(11, 9, 11, 11)
    v.setSpacing(7)
    if title:
        t = QLabel(title)
        t.setObjectName("CardTitle")
        v.addWidget(t)
    theme.shadow(f)
    return f, v


def _send_icon(color, size=12):
    """现画一个向右的小三角, 代替字体里可能缺字的 ➤."""
    pm = QPixmap(size, size)
    pm.fill(Qt.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.Antialiasing, True)
    p.setPen(Qt.NoPen)
    p.setBrush(QColor(color))
    s = float(size)
    p.drawPolygon(QPolygonF([QPointF(s * 0.28, s * 0.18),
                             QPointF(s * 0.80, s * 0.50),
                             QPointF(s * 0.28, s * 0.82)]))
    p.end()
    return QIcon(pm)


def _nav_icon(kind, color, size=18):
    """用 QPainter 现画 18x18 的线性图标, 不依赖外部资源文件."""
    pm = QPixmap(size, size)
    pm.fill(Qt.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.Antialiasing, True)
    pen = QPen(QColor(color))
    pen.setWidthF(1.5)
    pen.setCapStyle(Qt.RoundCap)
    pen.setJoinStyle(Qt.RoundJoin)
    p.setPen(pen)
    s = float(size)
    if kind == "wave":
        pts = [(0.08, 0.56), (0.24, 0.56), (0.38, 0.22),
               (0.58, 0.80), (0.72, 0.46), (0.92, 0.46)]
        for i in range(len(pts) - 1):
            p.drawLine(QPointF(s * pts[i][0], s * pts[i][1]),
                       QPointF(s * pts[i + 1][0], s * pts[i + 1][1]))
    else:  # "tune": 三条滑杆
        for y, x in ((0.27, 0.36), (0.50, 0.66), (0.73, 0.44)):
            p.drawLine(QPointF(s * 0.10, s * y), QPointF(s * 0.90, s * y))
            p.setBrush(QColor("#ffffff"))
            p.drawEllipse(QPointF(s * x, s * y), s * 0.09, s * 0.09)
    p.end()
    return QIcon(pm)


class IconRail(QFrame):
    """窗口最左侧的窄导航条: 图标在上、小字在下, 竖直排列, 互斥选中.

    它占独立一列 (宽 64), 页面内容仍在 LeftPanel 里, 由 changed 信号驱动切页.
    """

    changed = Signal(int)

    def __init__(self, items, parent=None):
        """items: [(文字, 图标类型), ...], 图标类型目前支持 "wave" / "tune"."""
        super().__init__(parent)
        self.setObjectName("Rail")
        self.setFixedWidth(74)
        v = QVBoxLayout(self)
        v.setContentsMargins(6, 6, 6, 6)
        v.setSpacing(4)

        self.group = QButtonGroup(self)
        self.group.setExclusive(True)
        self._buttons = []
        self._icons = []

        for i, (label, kind) in enumerate(items):
            b = QToolButton()
            b.setObjectName("RailItem")
            b.setText(label)
            b.setCheckable(True)
            b.setCursor(Qt.PointingHandCursor)
            b.setToolButtonStyle(Qt.ToolButtonTextUnderIcon)
            b.setIconSize(QSize(20, 20))
            b.setFixedHeight(56)
            b.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
            normal = _nav_icon(kind, theme.FG_DIM)
            active = _nav_icon(kind, theme.ACCENT)
            b.setIcon(normal)
            b.setToolTip(label)
            self.group.addButton(b, i)
            v.addWidget(b)
            self._buttons.append(b)
            self._icons.append((normal, active))

        v.addStretch(1)
        self._buttons[0].setChecked(True)
        self._buttons[0].setIcon(self._icons[0][1])
        self.group.idClicked.connect(self._on_click)

    def _on_click(self, index):
        for i, b in enumerate(self._buttons):
            b.setIcon(self._icons[i][1 if i == index else 0])
        self.changed.emit(index)

    def set_index(self, index):
        """选中某一项并发出 changed."""
        if 0 <= index < len(self._buttons):
            self._buttons[index].click()


class TitleBar(QFrame):
    request_settings = Signal()
    request_clear = Signal()
    request_spectrum = Signal()
    request_vector = Signal()
    request_replay = Signal()
    request_min = Signal()
    request_max = Signal()
    request_close = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("TitleBar")
        self.setFixedHeight(42)
        self._drag = None
        lay = QHBoxLayout(self)
        lay.setContentsMargins(10, 0, 6, 0)
        lay.setSpacing(4)

        icon = QLabel()
        icon.setPixmap(self._make_icon())
        lay.addWidget(icon)

        title = QLabel("FOC 上位机")
        title.setObjectName("TitleText")
        lay.addWidget(title)
        lay.addSpacing(10)

        for text, tip, sig in (
            ("设置", "通道设置", self.request_settings),
            ("清空", "清空数据", self.request_clear),
            ("频谱", "FFT 频谱", self.request_spectrum),
            ("矢量", "矢量图 (dq/αβ)", self.request_vector),
            ("回放", "打开波形记录 CSV", self.request_replay),
        ):
            b = QToolButton()
            b.setObjectName("TitleBtn")
            b.setText(text)
            b.setToolTip(tip)
            b.setCursor(Qt.PointingHandCursor)
            b.setFixedHeight(26)
            b.setMinimumWidth(30)
            if sig:
                b.clicked.connect(sig.emit)
            lay.addWidget(b)

        lay.addStretch(1)

        self._conn = QLabel("未连接")
        self._conn.setObjectName("ConnPill")
        self._conn.setProperty("on", "0")
        lay.addWidget(self._conn)
        lay.addSpacing(8)

        for text, sig, name in (("–", self.request_min, "min"),
                                ("□", self.request_max, "max"),
                                ("✕", self.request_close, "close")):
            b = QToolButton()
            b.setText(text)
            b.setObjectName("WinClose" if name == "close" else "WinBtn")
            b.setFixedSize(34, 26)
            b.clicked.connect(sig.emit)
            lay.addWidget(b)

    @staticmethod
    def _make_icon():
        pm = QPixmap(22, 22)
        pm.fill(Qt.transparent)
        p = QPainter(pm)
        p.setRenderHint(QPainter.Antialiasing, True)
        p.setPen(Qt.NoPen)
        p.setBrush(QBrush(QColor(theme.ACCENT)))
        p.drawRoundedRect(QRectF(1, 1, 20, 20), 5, 5)
        p.setPen(QPen(QColor("#ffffff")))
        f = QFont("Microsoft YaHei UI", 9)
        f.setBold(True)
        p.setFont(f)
        p.drawText(QRectF(0, 0, 22, 22), Qt.AlignCenter, "F")
        p.end()
        return pm

    def set_connected(self, on, text):
        self._conn.setText(text)
        self._conn.setProperty("on", "1" if on else "0")
        self._conn.style().unpolish(self._conn)
        self._conn.style().polish(self._conn)

    # 拖动 / 双击最大化
    def mousePressEvent(self, ev):
        if ev.button() == Qt.LeftButton:
            self._drag = ev.globalPosition().toPoint() - self.window().frameGeometry().topLeft()

    def mouseMoveEvent(self, ev):
        if self._drag and (ev.buttons() & Qt.LeftButton):
            w = self.window()
            if getattr(w, "_is_max", False):
                w.restore_from_max()
                self._drag = ev.globalPosition().toPoint() - w.frameGeometry().topLeft()
            w.move(ev.globalPosition().toPoint() - self._drag)

    def mouseReleaseEvent(self, ev):
        self._drag = None

    def mouseDoubleClickEvent(self, ev):
        self.request_max.emit()


class _DblLabel(QLabel):
    """双击可触发回调的标签."""
    doubleClicked = Signal()

    def mouseDoubleClickEvent(self, ev):
        self.doubleClicked.emit()


class TargetSlider(QSlider):
    """目标值滑条: 悬停显示光标处数值; 点击/拖动直接跳到该位置."""

    jumped = Signal(int)   # 鼠标释放时的最终值 (int, 需 ×scale)

    def __init__(self, parent=None):
        super().__init__(Qt.Horizontal, parent)
        self.scale = 1.0
        self.decimals = 3
        self._dragging = False
        self.setMouseTracking(True)

    def set_scale(self, scale, decimals=3):
        self.scale = float(scale) if scale else 1.0
        self.decimals = decimals

    def _value_at(self, x):
        hw = self.style().pixelMetric(QStyle.PM_SliderLength, None, self)
        span = max(1, self.width() - hw)
        pos = int(x - hw / 2)
        return self.style().sliderValueFromPosition(self.minimum(), self.maximum(), pos, span)

    def _fmt(self, iv):
        return num(iv * self.scale, self.decimals)

    def paintEvent(self, ev):
        super().paintEvent(ev)
        # 0 处的小圆点标记: 内白外蓝圈, 位于进度条下方
        if self.minimum() <= 0 <= self.maximum():
            hw = self.style().pixelMetric(QStyle.PM_SliderLength, None, self)
            span = max(1, self.width() - hw)
            x = hw / 2.0 + self.style().sliderPositionFromValue(
                self.minimum(), self.maximum(), 0, span)
            p = QPainter(self)
            p.setRenderHint(QPainter.Antialiasing, True)
            p.setPen(QPen(QColor(theme.ACCENT), 1.6))
            p.setBrush(QBrush(QColor("#ffffff")))
            r = 3.5
            p.drawEllipse(QPointF(x, self.height() - 6.0), r, r)
            p.end()

    def mousePressEvent(self, ev):
        if ev.button() == Qt.LeftButton:
            self._dragging = True
            self.setValue(self._value_at(ev.position().x()))
            ev.accept()
            return
        super().mousePressEvent(ev)

    def mouseMoveEvent(self, ev):
        if self._dragging:
            self.setValue(self._value_at(ev.position().x()))
            ev.accept()
            return
        v = self._value_at(ev.position().x())
        QToolTip.showText(ev.globalPosition().toPoint(), self._fmt(v), self)
        super().mouseMoveEvent(ev)

    def mouseReleaseEvent(self, ev):
        if ev.button() == Qt.LeftButton and self._dragging:
            self._dragging = False
            self.setValue(self._value_at(ev.position().x()))
            self.jumped.emit(self.value())
            ev.accept()
            return
        super().mouseReleaseEvent(ev)


class Stepper(QWidget):
    changed = Signal(float)
    sent = Signal(float)
    configChanged = Signal()

    def __init__(self, label, value, lo, hi, step, decimals=3, unit="", parent=None):
        super().__init__(parent)
        self.lo, self.hi, self.step, self.dec = lo, hi, step, decimals
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(4)
        self.lbl = _DblLabel(label)
        self.lbl.setObjectName("Dim")
        self.lbl.setFixedWidth(78)
        self.lbl.setCursor(Qt.PointingHandCursor)
        self.lbl.setToolTip("双击修改 最小值/最大值/步长")
        self.lbl.doubleClicked.connect(self.open_range_dialog)
        lay.addWidget(self.lbl)

        self.minus = QPushButton("−")
        self.minus.setObjectName("Flat")
        self.minus.setFixedWidth(20)
        lay.addWidget(self.minus)

        self.edit = QLineEdit()
        self.edit.setAlignment(Qt.AlignCenter)
        self.edit.setText(num(value, decimals))
        self.edit.setFixedHeight(24)
        lay.addWidget(self.edit, 1)

        self.plus = QPushButton("+")
        self.plus.setObjectName("Flat")
        self.plus.setFixedWidth(20)
        lay.addWidget(self.plus)

        self.send = QToolButton()
        self.send.setIcon(_send_icon(theme.ACCENT))
        self.send.setIconSize(QSize(12, 12))
        self.send.setToolTip("发送")
        self.send.setFixedSize(24, 24)
        self.send.setCursor(Qt.PointingHandCursor)
        self.send.setStyleSheet("background:transparent;border:none;"
                                "QToolButton:hover{background:#eceff4;border-radius:6px;}")
        lay.addWidget(self.send)

        self.minus.clicked.connect(lambda: self._bump(-1))
        self.plus.clicked.connect(lambda: self._bump(1))
        self.send.clicked.connect(self._emit_sent)
        self.edit.editingFinished.connect(self._emit_sent)   # 回车或失焦自动下发

    def _bump(self, sign):
        try:
            v = float(self.edit.text() or 0)
        except ValueError:
            v = 0.0
        v = min(self.hi, max(self.lo, v + sign * self.step))
        self.edit.setText(num(v, self.dec))
        self.changed.emit(v)

    def _emit_sent(self):
        try:
            v = float(self.edit.text() or 0)
        except ValueError:
            return
        self.sent.emit(v)

    def value(self):
        try:
            return float(self.edit.text() or 0)
        except ValueError:
            return 0.0

    def set_range(self, mn, mx, st):
        self.lo, self.hi, self.step = float(mn), float(mx), float(st)
        try:
            v = min(self.hi, max(self.lo, float(self.edit.text() or 0)))
            self.edit.setText(num(v, self.dec))
        except ValueError:
            pass

    def set_value(self, v):
        """回填设备值; 若超出现有量程则自动扩大量程, 不夹死显示."""
        try:
            v = float(v)
        except (TypeError, ValueError):
            return
        if v > self.hi:
            self.hi = v
        if v < self.lo:
            self.lo = v
        self.edit.setText(num(v, self.dec))

    def open_range_dialog(self):
        win = QDialog(self.window())
        win.setWindowTitle("配置 " + self.lbl.text())
        win.setMinimumWidth(270)
        g = QGridLayout(win)
        g.setContentsMargins(14, 14, 14, 14)
        g.setSpacing(8)
        entries = {}
        for r, (text, val) in enumerate((("最小值", self.lo), ("最大值", self.hi), ("步长", self.step))):
            g.addWidget(QLabel(text), r, 0)
            e = QLineEdit(num(val))
            e.setAlignment(Qt.AlignCenter)
            g.addWidget(e, r, 1)
            entries[text] = e
        err = QLabel("")
        err.setStyleSheet("color:%s;background:transparent;" % theme.RED)
        g.addWidget(err, 3, 0, 1, 2)

        def ok():
            try:
                mn = float(entries["最小值"].text())
                mx = float(entries["最大值"].text())
                st = float(entries["步长"].text())
            except ValueError:
                err.setText("请输入数字")
                return
            if mx <= mn or st <= 0:
                err.setText("需满足 最大>最小 且 步长>0")
                return
            self.set_range(mn, mx, st)
            self.configChanged.emit()
            win.accept()

        brow = QHBoxLayout()
        brow.addStretch(1)
        okb = QPushButton("确定")
        okb.setObjectName("Accent")
        okb.clicked.connect(ok)
        cb = QPushButton("取消")
        cb.clicked.connect(win.reject)
        brow.addWidget(cb)
        brow.addWidget(okb)
        g.addLayout(brow, 4, 0, 1, 2)
        entries["最小值"].setFocus()
        entries["最小值"].selectAll()
        win.exec()


class LeftPanel(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedWidth(304)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(8, 8, 8, 8)
        lay.setSpacing(8)

        # ---- 两个页面, 由窗口最左侧的 IconRail 驱动切页 ----
        self.pages = QStackedWidget()
        lay.addWidget(self.pages, 1)

        page_wave = QWidget()
        wl = QVBoxLayout(page_wave)
        wl.setContentsMargins(0, 0, 0, 0)
        wl.setSpacing(8)
        page_cfg = QWidget()
        cl = QVBoxLayout(page_cfg)
        cl.setContentsMargins(0, 0, 0, 0)
        cl.setSpacing(8)
        self.pages.addWidget(page_wave)
        self.pages.addWidget(page_cfg)

        # ---- 连接设备 ----
        cf, cv = card("连接设备")
        row = QHBoxLayout()
        row.setSpacing(6)
        row.addWidget(QLabel("设备"))
        self.cmb_port = QComboBox()
        self.cmb_port.setSizeAdjustPolicy(QComboBox.AdjustToContents)
        self.cmb_port.currentIndexChanged.connect(self._update_port_preview)
        row.addWidget(self.cmb_port, 1)
        cv.addLayout(row)
        self.lbl_port = QLabel("—")
        self.lbl_port.setWordWrap(True)
        self.lbl_port.setStyleSheet("color:%s;background:transparent;" % theme.FG_FAINT)
        cv.addWidget(self.lbl_port)
        self._port_infos = {}
        row = QHBoxLayout()
        row.setSpacing(6)
        self.btn_connect = QPushButton("连接")
        self.btn_connect.setObjectName("Accent")
        self.btn_disconnect = QPushButton("断开连接")
        self.btn_disconnect.setEnabled(False)
        row.addWidget(self.btn_connect)
        row.addWidget(self.btn_disconnect)
        cv.addLayout(row)
        wl.addWidget(cf)

        # ---- 驱动器状态 ----
        cf, cv = card("驱动器状态")
        self.status_widgets = {}
        grid = QGridLayout()
        grid.setHorizontalSpacing(14)
        grid.setVerticalSpacing(6)
        for idx, (key, name, kind) in enumerate(STATUS_ITEMS):
            r, c = divmod(idx, 2)
            cell = QWidget()
            h = QHBoxLayout(cell)
            h.setContentsMargins(0, 0, 0, 0)
            h.setSpacing(6)
            d = dot(theme.FG_FAINT)
            h.addWidget(d)
            lb = QLabel(name)
            lb.setObjectName("Dim")
            h.addWidget(lb)
            h.addStretch(1)
            grid.addWidget(cell, r, c)
            self.status_widgets[key] = d
        cv.addLayout(grid)
        wl.addWidget(cf)
        wl.addStretch(1)

        # ---- 本地电机配置（一键切换） ----
        cf, cv = card("本地电机配置")
        prow = QHBoxLayout()
        prow.setSpacing(6)
        self.cmb_preset = QComboBox()
        self.cmb_preset.setToolTip("选择已保存的本地电机方案，点击后一键填入界面（已连接且失能时同步写入驱动器）")
        prow.addWidget(self.cmb_preset, 1)
        self.btn_preset_apply = QPushButton("应用")
        self.btn_preset_apply.setObjectName("Accent")
        self.btn_preset_apply.setToolTip("把当前选中的本地方案填入界面并写入驱动器")
        prow.addWidget(self.btn_preset_apply)
        cv.addLayout(prow)

        srow = QHBoxLayout()
        srow.setSpacing(6)
        self.btn_preset_save = QPushButton("保存当前到方案")
        self.btn_preset_save.setToolTip("把当前左侧的全部电机/驱动器/保护参数保存到当前选中的本地方案")
        self.btn_preset_save_as = QPushButton("另存为...")
        self.btn_preset_save_as.setToolTip("以新名称新建一套本地电机参数方案")
        srow.addWidget(self.btn_preset_save, 1)
        srow.addWidget(self.btn_preset_save_as)
        cv.addLayout(srow)
        cl.addWidget(cf)

        # ---- 无感参数模式（默认手动填参） ----
        cf, cv = card("无感参数模式")
        self.cmb_param_mode = QComboBox()
        self.cmb_param_mode.addItem("手动填写参数（免编码器无感）", 1)
        self.cmb_param_mode.addItem("自动校准（需接编码器 0x27）", 0)
        self.cmb_param_mode.setCurrentIndex(0)
        self.cmb_param_mode.setToolTip(
            "手动填写参数模式：不接编码器，手动填写极对数/R/L/磁链即可跑 NFO 无感；\n"
            "自动校准模式：需接入编码器并点击工具栏「校准」(0x27)，跑完后自动使用校准值。"
        )
        cv.addWidget(self.cmb_param_mode)
        self.lbl_param_hint = QLabel("")
        self.lbl_param_hint.setObjectName("Dim")
        self.lbl_param_hint.setWordWrap(True)
        cv.addWidget(self.lbl_param_hint)

        self.manual_motor_box = QWidget()
        mv = QVBoxLayout(self.manual_motor_box)
        mv.setContentsMargins(0, 2, 0, 0)
        mv.setSpacing(6)
        self.motor_steppers = {}
        motor_params = [
            ("pole_pairs", "极对数", _FW.get_float("pole_pairs", 14.0) or 14.0, 1.0, 40.0, 1.0, 0,
             "电机极对数（如 5210/4310 为 14，2312 为 7）"),
            ("phase_r", "相电阻 Ω", _FW.get_float("phase_resistance", 0.030) or 0.030, 0.001, 100.0, 0.005, 4,
             "单相定子电阻 R (Ω)"),
            ("phase_l_uh", "相电感 µH", (_FW.get_float("phase_inductance", 9.0e-6) or 9.0e-6) * 1e6, 0.1, 50000.0, 1.0, 2,
             "单相定子电感 L (µH，1 mH = 1000 µH)"),
            ("flux_mwb", "磁链 mWb", (_FW.get_float("flux_linkage", 0.00065) or 0.00065) * 1e3, 0.001, 500.0, 0.01, 3,
             "永磁体磁链 ψf (mWb) = 示波器滑行法 Ke(V_peak/Hz) / 2π × 1000"),
            ("vel_lim", "速度限值rps", _FW.get_float("velocity_limit", 40.0) or 40.0, 1.0, 500.0, 1.0, 1,
             "机械转速上限 (rps，1 rps = 60 rpm)"),
            ("manual_clim", "电流限制 A", 8.0, 0.5, 14.4, 0.5, 2,
             "dq 电流指令限幅 (A)，须 ≤ 相过流 × 0.9；5210 典型 8 A，4310 云台 1.5 A"),
            ("manual_phase_oc", "相过流 A", 12.0, 0.6, 16.0, 0.5, 1,
             "硬件相过流保护阈值 (A)，无感预定位/强拖默认 3~5 A，4310 默认 2 A 会立即过流"),
            ("manual_vel_kp", "速度Kp", 0.66, 0.001, 100.0, 0.05, 3,
             "速度环比例增益（5210 典型 0.66；4310 默认 0.17 在 I-f 接管 NFO 时偏弱会掉速失锁）"),
            ("manual_vel_ki", "速度Ki", 20.8, 0.001, 200.0, 0.5, 2,
             "速度环积分增益（5210 典型 20.8；4310 默认 5.3 在 I-f 接管瞬间来不及补足转矩）"),
            ("manual_vel_ramp", "转速斜坡rps/s", _FW.get_float("velocity_ramp_rate", 50.0) or 50.0, 0.1, 100000.0, 10.0, 1,
             "目标转速加减速斜坡速率 (rps/s)，下发至驱动器 5kHz 平滑执行"),
            ("manual_cur_ramp", "电流斜坡 A/s", _FW.get_float("current_ramp_rate", 200.0) or 200.0, 0.1, 100000.0, 10.0, 1,
             "目标电流与无感起转电流斜坡速率 (A/s)，下发至驱动器 5kHz 平滑执行"),
        ]
        for key, label, default, lo, hi, step, dec, tip in motor_params:
            s = Stepper(label, default, lo, hi, step, dec)
            s.setToolTip(tip)
            self.motor_steppers[key] = s
            mv.addWidget(s)
        self.btn_apply_manual = QPushButton("写入手动参数到驱动器")
        self.btn_apply_manual.setToolTip("在失能状态下将上述手动电机参数及模式写入驱动器，并自动重算电流环 Kp/Ki")
        mv.addWidget(self.btn_apply_manual)
        cv.addWidget(self.manual_motor_box)
        cl.addWidget(cf)
        self.update_param_mode_ui()

        # ---- 驱动器参数 ----
        cf, cv = card("驱动器参数")
        self.steppers = {}
        params = [
            ("curkp", "电流环Kp", _FW.get_float("current_kp", 0.0), 0.0, 100000.0, 0.001, 3),
            ("curki", "电流环Ki", _FW.get_float("current_ki", 0.0), 0.0, 10000000.0, 0.001, 3),
            ("curbw", "电流带宽Hz", _FW.get_float("current_ctrl_bw", 300.0), 0.0, 5000.0, 0.001, 3),
            ("velkp", "速度环Kp", _FW.get_float("vel_p_gain", 0.10), 0.0, 100.0, 0.001, 3),
            ("velki", "速度环Ki", _FW.get_float("vel_i_gain", 0.01), 0.0, 100.0, 0.001, 3),
            ("vel_ramp", "转速斜坡rps/s", _FW.get_float("velocity_ramp_rate", 50.0) or 50.0, 0.1, 100000.0, 10.0, 2),
            ("cur_ramp", "电流斜坡 A/s", _FW.get_float("current_ramp_rate", 200.0) or 200.0, 0.1, 100000.0, 10.0, 2),
            ("poskp", "位置环Kp", _FW.get_float("pos_p_gain", 30.0), 0.0, 1000.0, 0.001, 3),
        ]
        for key, label, default, lo, hi, step, dec in params:
            s = Stepper(label, default, lo, hi, step, dec)
            self.steppers[key] = s
            cv.addWidget(s)
        self.btn_read = QPushButton("从设备读取参数")
        self.btn_read.setToolTip("发送读取命令, 用设备当前参数回填各输入框")
        cv.addWidget(self.btn_read)
        cl.addWidget(cf)

        # ---- 保护阈值 ----
        cf, cv = card("保护阈值")
        for key, label, default, lo, hi, step, help_text in (
            ("uv", "欠压 V", _FW.get_float("protect_under_voltage", 9.0), 0.0, 60.0, 0.001, ""),
            ("ov", "过压 V", _FW.get_float("protect_over_voltage", 15.0), 0.0, 60.0, 0.001, ""),
            ("clim", "电流限制 A", _FW.get_float("current_limit", 1.5), 0.5, 14.4, 0.1,
             "dq 电流给定的限幅，最高为相过流阈值的 90%"),
            ("ibus_oc", "母线过流 A", _FW.get_float("protect_i_bus_max", 1.5), 0.1, 16.0, 0.1,
             "滤波后的正向母线电流连续超过该值时触发保护"),
            ("phase_oc", "相过流 A", _FW.get_float("protect_over_current", 2.0), 0.6, 16.0, 0.1,
             "Ia、Ib、Ic 任一相的电流绝对值超过该值时快速关断"),
        ):
            s = Stepper(label, default, lo, hi, step, 3)
            s.setToolTip(help_text)
            self.steppers[key] = s
            cv.addWidget(s)
        cl.addWidget(cf)

        # ---- 参数写入 (作用于全部参数, 不只是阈值) ----
        cf, cv = card("参数写入")
        self.btn_save = QPushButton("保存到 Flash (3F)")
        self.btn_save.setToolTip("把当前全部参数写入设备 Flash, 掉电保存")
        cv.addWidget(self.btn_save)
        self.btn_reset = QPushButton("恢复默认参数 (3B)")
        self.btn_reset.setObjectName("Danger")
        self.btn_reset.setToolTip("恢复固件出厂默认参数, 会清掉校准 (需重新校准)")
        cv.addWidget(self.btn_reset)
        cl.addWidget(cf)
        cl.addStretch(1)

        hint = QLabel("滚轮=时间缩放 · Ctrl/Shift+滚轮=幅值\n拖动=平移 · 双击绘图区=自动量程\n总览: 拖动=定位 · 双击=返回正常波形")
        hint.setObjectName("Dim")
        hint.setStyleSheet("color:%s;background:transparent;" % theme.FG_FAINT)
        wl.addWidget(hint)

    def set_page(self, index):
        """切页: 0 = 波形控制, 1 = 参数配置."""
        if 0 <= index < self.pages.count():
            self.pages.setCurrentIndex(index)

    def current_param_mode(self):
        data = self.cmb_param_mode.currentData()
        return 1 if data is None else int(data)

    def set_param_mode(self, mode):
        target = 1 if int(mode) == 1 else 0
        idx = self.cmb_param_mode.findData(target)
        if idx >= 0 and idx != self.cmb_param_mode.currentIndex():
            blocked = self.cmb_param_mode.blockSignals(True)
            self.cmb_param_mode.setCurrentIndex(idx)
            self.cmb_param_mode.blockSignals(blocked)
        self.update_param_mode_ui()

    def update_param_mode_ui(self):
        manual = self.current_param_mode() == 1
        self.manual_motor_box.setEnabled(manual)
        if manual:
            self.lbl_param_hint.setText(
                "当前：手动填参模式（默认）—— 填写极对数/R/L/磁链后点下方按钮写入，即可免编码器启动 NFO。"
            )
        else:
            self.lbl_param_hint.setText(
                "当前：自动校准模式 —— 需连接编码器，点击工具栏「校准」(0x27) 完成后即可运行有感或无感。"
            )

    def show_page(self, index):
        self.set_page(index)

    def set_presets(self, names, active=None):
        """填充本地电机方案下拉框并选中 active（不触发切换信号）."""
        blocked = self.cmb_preset.blockSignals(True)
        self.cmb_preset.clear()
        for name in names:
            self.cmb_preset.addItem(name, name)
        idx = self.cmb_preset.findData(active) if active else -1
        if idx < 0 and self.cmb_preset.count() > 0:
            idx = 0
        if idx >= 0:
            self.cmb_preset.setCurrentIndex(idx)
        self.cmb_preset.blockSignals(blocked)

    def current_preset_name(self):
        data = self.cmb_preset.currentData()
        return data if data is not None else self.cmb_preset.currentText().strip()

    def populate_ports(self, infos):
        """填充串口下拉 (USB 优先, 蓝牙最后), 默认选第一个 USB."""
        self._port_infos = {d["device"]: d for d in infos}
        cur = self.cmb_port.currentData()
        self.cmb_port.blockSignals(True)
        self.cmb_port.clear()
        for d in infos:
            self.cmb_port.addItem("%s  ·  %s" % (d["device"], d["desc"]), d["device"])
        self.cmb_port.blockSignals(False)

        idx = None
        if cur:
            for i in range(self.cmb_port.count()):
                if self.cmb_port.itemData(i) == cur:
                    idx = i
                    break
        if idx is None and infos:
            idx = 0
            for i, d in enumerate(infos):
                if d["kind"] == "usb":
                    idx = i
                    break
        if idx is not None:
            self.cmb_port.setCurrentIndex(idx)
        self._update_port_preview()

    def _update_port_preview(self, *args):
        dev = self.cmb_port.currentData()
        d = self._port_infos.get(dev)
        if not d:
            self.lbl_port.setText("—")
            self.lbl_port.setToolTip("")
            return
        tag = {"usb": "USB", "bt": "蓝牙", "debug": "调试器", "other": "串口"}.get(d["kind"], "串口")
        self.lbl_port.setText("%s · %s" % (tag, d["desc"]))
        self.lbl_port.setToolTip(d["hwid"] or d["desc"])

    def current_port(self):
        return self.cmb_port.currentData() or self.cmb_port.currentText().split("  ·  ")[0].strip()

    def stepper_cfg(self):
        cfg = {k: {"min": s.lo, "max": s.hi, "step": s.step} for k, s in self.steppers.items()}
        for k, s in self.motor_steppers.items():
            cfg[k] = {"min": s.lo, "max": s.hi, "step": s.step, "val": s.value()}
        return cfg

    def apply_stepper_cfg(self, cfg):
        if not isinstance(cfg, dict):
            return
        for k, s in list(self.steppers.items()) + list(self.motor_steppers.items()):
            d = cfg.get(k)
            if not isinstance(d, dict):
                continue
            try:
                mn, mx, st = float(d["min"]), float(d["max"]), float(d["step"])
            except (KeyError, TypeError, ValueError):
                continue
            if mx > mn and st > 0:
                if k == "vel_lim" and mx < s.hi:
                    mx = s.hi
                s.set_range(mn, mx, st)
            if k in self.motor_steppers and "val" in d:
                try:
                    s.set_value(float(d["val"]))
                except (TypeError, ValueError):
                    pass


class GripStrip(QWidget):
    """分组卡片左缘的拖动手柄.

    小手光标只在这一条上出现, 其余区域保持普通箭头, 避免整块都是抓手.
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedWidth(GroupBlock.GRIP_W)
        self.setCursor(Qt.OpenHandCursor)
        self.setMouseTracking(True)
        self.setAttribute(Qt.WA_Hover, True)
        self.setToolTip("按住这里拖动, 可调整这一组数据在面板中的前后位置")
        self._hover = False

    def enterEvent(self, ev):
        self._hover = True
        self.update()
        super().enterEvent(ev)

    def leaveEvent(self, ev):
        self._hover = False
        self.update()
        super().leaveEvent(ev)

    def paintEvent(self, ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        p.setPen(Qt.NoPen)
        if self._hover:
            p.setBrush(QColor(26, 115, 232, 30))
            p.drawRoundedRect(QRectF(0.5, 1.5, self.width() - 1.0,
                                     self.height() - 3.0), 4, 4)
        p.setBrush(QColor(theme.ACCENT if self._hover else theme.FG_FAINT))
        cx = self.width() / 2.0
        cy = self.height() / 2.0
        for dy in (-9.0, -3.0, 3.0, 9.0):
            for dx in (-2.6, 2.6):
                p.drawEllipse(QPointF(cx + dx, cy + dy), 1.25, 1.25)


class GroupBlock(QWidget):
    """右侧数据面板里的一个分组块: 毛玻璃卡片, 靠左缘手柄拖动调整前后顺序."""

    GRIP_W = 18

    def __init__(self, title, parent=None):
        super().__init__(parent)
        self.title = title
        self.setObjectName("GroupBlock")
        self.setAttribute(Qt.WA_StyledBackground, True)  # QWidget 必须显式开启才画 QSS 背景
        self.setAttribute(Qt.WA_Hover, True)
        self.setMouseTracking(True)
        h = QHBoxLayout(self)
        h.setContentsMargins(4, 6, 10, 8)
        h.setSpacing(4)
        self.grip = GripStrip(self)
        h.addWidget(self.grip)
        col = QVBoxLayout()
        col.setContentsMargins(0, 0, 0, 0)
        col.setSpacing(4)
        h.addLayout(col, 1)
        self.head = QLabel("%s" % title)
        self.head.setObjectName("Dim")
        self.head.setStyleSheet(
            "color:%s;background:transparent;font-weight:600;" % theme.FG_DIM)
        col.addWidget(self.head)
        self.body = QVBoxLayout()
        self.body.setContentsMargins(0, 0, 0, 0)
        self.body.setSpacing(4)
        col.addLayout(self.body)
        self.rows = []
        self._apply_shadow()

    def _apply_shadow(self):
        """卡片投影: 拖动期间会先摘掉, 结束时必须重新创建 (Qt 会销毁被摘下的效果对象)."""
        eff = QGraphicsDropShadowEffect(self)
        eff.setBlurRadius(18)
        eff.setOffset(0, 3)
        eff.setColor(QColor(31, 35, 40, 40))
        self.setGraphicsEffect(eff)

    def add_row(self, w):
        self.body.addWidget(w)
        self.rows.append(w)

    def set_dragging(self, on):
        """拖动中: 变成半透明占位框并去掉阴影 (阴影留给跟手的浮动预览)."""
        if on:
            self.setStyleSheet(
                "QWidget#GroupBlock{background:#30FFFFFF;"
                "border:1px dashed #B01A73E8;border-radius:10px;}")
            self.setGraphicsEffect(None)
            self.grip.setCursor(Qt.ClosedHandCursor)
        else:
            self.setStyleSheet("")
            self._apply_shadow()
            self.grip.setCursor(Qt.OpenHandCursor)


class DragGhost(QWidget):
    """跟手的浮动预览: 拖动时把分组块整张图挂到鼠标下."""

    def __init__(self):
        super().__init__(None, Qt.Tool | Qt.FramelessWindowHint | Qt.WindowStaysOnTopHint)
        self.setAttribute(Qt.WA_TranslucentBackground)
        self.setAttribute(Qt.WA_TransparentForMouseEvents)
        self.setAttribute(Qt.WA_ShowWithoutActivating)
        self.lb = QLabel(self)
        self.lb.setAttribute(Qt.WA_TransparentForMouseEvents)
        eff = QGraphicsDropShadowEffect(self.lb)
        eff.setBlurRadius(24)
        eff.setOffset(0, 7)
        eff.setColor(QColor(31, 35, 40, 80))
        self.lb.setGraphicsEffect(eff)
        self._margin = 20

    def show_pixmap(self, pm, pos):
        self.lb.setPixmap(pm)
        m = self._margin
        self.lb.setGeometry(m, m, pm.width(), pm.height())
        self.setFixedSize(pm.width() + 2 * m, pm.height() + 2 * m)
        self.move(pos.x() - m, pos.y() - m)
        self.show()
        self.raise_()


class SortableGroupBox(QWidget):
    """纵向堆叠的分组块容器: 按住任意一块上下拖动即可调整顺序."""

    orderChanged = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.v = QVBoxLayout(self)
        self.v.setContentsMargins(0, 0, 0, 0)
        self.v.setSpacing(9)
        self.blocks = []
        self._drag = None
        self._press_g = None
        self._grab_off = None
        self._moved = False
        self._ghost = None

    def add_block(self, block):
        block.setParent(self)
        block.installEventFilter(self)   # 拖动中移动/松开靠 grabMouse 回到这里
        block.grip.installEventFilter(self)  # 只有手柄能发起拖动
        self.v.addWidget(block)
        self.blocks.append(block)
        return block

    def order(self):
        return [b.title for b in self.blocks]

    def find(self, title):
        for b in self.blocks:
            if b.title == title:
                return b
        return None

    def set_order(self, names):
        """按给定组名重排; 未列出的组保持原有相对顺序排在最后."""
        rank = {n: i for i, n in enumerate(names)}
        tail = len(rank)
        ordered = sorted(enumerate(self.blocks),
                         key=lambda t: (rank.get(t[1].title, tail), t[0]))
        self.blocks = [b for _, b in ordered]
        self._reflow()

    def _reflow(self):
        for b in self.blocks:
            self.v.removeWidget(b)
        for b in self.blocks:
            self.v.addWidget(b)

    # ---------- 拖动 ----------
    def eventFilter(self, obj, ev):
        t = ev.type()
        try:
            if t == QEvent.MouseButtonPress and ev.button() == Qt.LeftButton:
                block = self._block_of(obj)
                if block is not None:
                    self._begin(block, ev)
                    return True
            elif t == QEvent.MouseMove and self._drag is not None:
                self._on_move(ev)
                return True
            elif t == QEvent.MouseButtonRelease and self._drag is not None:
                self._finish()
                return True
        except Exception:
            self._finish(force=True)
        return super().eventFilter(obj, ev)

    def _block_of(self, obj):
        """只有左缘手柄算拖动起点, 卡片其余地方不响应."""
        for b in self.blocks:
            if obj is b.grip:
                return b
        return None

    def _begin(self, block, ev):
        self._drag = block
        self._moved = False
        gp = ev.globalPosition()
        self._press_g = gp
        top_left = block.mapToGlobal(block.rect().topLeft())
        self._grab_off = (gp.x() - top_left.x(), gp.y() - top_left.y())
        # 显式抓鼠标: 即使平台不保留隐式抓取, 后续移动/松开也一定回到这一块
        try:
            block.grabMouse()
        except Exception:
            pass

    def _on_move(self, ev):
        gp = ev.globalPosition()
        if not self._moved:
            if (abs(gp.x() - self._press_g.x()) < 5 and
                    abs(gp.y() - self._press_g.y()) < 5):
                return
            self._moved = True
            # 先抓原样的卡片图给浮动预览, 再把原位置换成占位框
            pixmap = self._drag.grab()
            self._drag.set_dragging(True)
            self._ghost = DragGhost()
            self._ghost.show_pixmap(pixmap, self._drag.mapToGlobal(
                self._drag.rect().topLeft()))
        if self._ghost is not None:
            self._ghost.move(int(gp.x() - self._grab_off[0]) - self._ghost._margin,
                             int(gp.y() - self._grab_off[1]) - self._ghost._margin)
        i = self.blocks.index(self._drag)
        if i > 0:
            prev = self.blocks[i - 1]
            if gp.y() < prev.mapToGlobal(prev.rect().topLeft()).y() + prev.height() * 0.5:
                self._swap(i, i - 1)
                return
        if i < len(self.blocks) - 1:
            nxt = self.blocks[i + 1]
            if gp.y() > nxt.mapToGlobal(nxt.rect().topLeft()).y() + nxt.height() * 0.5:
                self._swap(i, i + 1)

    def _swap(self, a, b):
        self.blocks[a], self.blocks[b] = self.blocks[b], self.blocks[a]
        self._reflow()

    def _finish(self, force=False):
        block, moved = self._drag, self._moved
        self._drag = None
        self._moved = False
        if block is not None:
            try:
                block.releaseMouse()
            except Exception:
                pass
            try:
                block.set_dragging(False)
            except Exception:
                pass
        if self._ghost is not None:
            self._ghost.close()
            self._ghost.deleteLater()
            self._ghost = None
        if moved and not force:
            self.orderChanged.emit()



class RightDataPanel(QWidget):
    visChanged = Signal()
    orderChanged = Signal()

    def __init__(self, model, store=None, parent=None):
        super().__init__(parent)
        self.model = model
        self.store = store
        self.stat_mode = False
        self._last_values_at = 0.0
        self._row_txt = [""] * NCH
        self.setFixedWidth(300)
        self.setObjectName("DataPanel")
        self.setAttribute(Qt.WA_StyledBackground, True)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(10, 8, 8, 8)
        lay.setSpacing(6)

        head = QHBoxLayout()
        title = QLabel("数据")
        title.setObjectName("CardTitle")
        head.addWidget(title)
        head.addStretch(1)
        self.btn_stat = QPushButton("统计")
        self.btn_stat.setCheckable(True)
        self.btn_stat.setObjectName("Toggle")
        self.btn_stat.setFixedWidth(52)
        self.btn_stat.setToolTip("显示 min / max / 均值 (自上次清空起)")
        self.btn_stat.toggled.connect(self._on_stat)
        head.addWidget(self.btn_stat)
        lay.addLayout(head)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setViewportMargins(0, 0, 0, 0)
        inner = QWidget()
        self.v = QVBoxLayout(inner)
        # 左右留出余量, 免得分组卡片的投影被滚动区域裁掉
        self.v.setContentsMargins(4, 4, 12, 8)
        self.v.setSpacing(7)

        self.rows = {}
        self.name_labels = {}
        self.dots = {}
        self.checks = {}
        self.power_val = None

        self.sortbox = SortableGroupBox()
        self.groups = {}
        seen = set()
        wave_set = set(WAVE_CHANNELS)
        for title_text, keys in DISPLAY_GROUPS:
            indices = []
            for key in keys:
                idx = index_of(key)
                if idx is not None and idx in wave_set and idx not in seen:
                    seen.add(idx)
                    indices.append(idx)
            if not indices and title_text != "母线":
                continue
            self._build_group(title_text, indices)
            if title_text == "母线":
                self.power_val = self._add_derived(self.groups[title_text],
                                                   "母线功率", "W", theme.FG)
        rest = [i for i in WAVE_CHANNELS if i not in seen]
        if rest:
            self._build_group(OTHER_GROUP, rest)

        # 按保存的顺序排列, 未保存过的用默认顺序
        self.sortbox.set_order(normalize_group_order(
            getattr(model, "group_order", DEFAULT_GROUP_ORDER)))
        self.sortbox.orderChanged.connect(self._on_order_changed)

        self.v.addWidget(self.sortbox)
        self.v.addStretch(1)
        scroll.setWidget(inner)
        lay.addWidget(scroll, 1)

    def _build_group(self, title, indices):
        block = self.sortbox.add_block(GroupBlock(title))
        self.groups[title] = block
        for idx in indices:
            block.add_row(self._make_row(idx))
        return block

    def _on_order_changed(self):
        order = self.sortbox.order()
        self.model.group_order = list(order)
        self.orderChanged.emit()

    def _make_row(self, i):
        row = QWidget()
        h = QHBoxLayout(row)
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(7)
        cb = QCheckBox()
        cb.setChecked(self.model.shown[i])
        cb.setFixedWidth(18)
        cb.setCursor(Qt.ArrowCursor)
        cb.toggled.connect(lambda on, i=i: self._on_vis(i, on))
        h.addWidget(cb)
        d = dot(self.model.color[i])
        h.addWidget(d)
        name = QLabel(self.model.disp[i])
        name.setStyleSheet("color:%s;background:transparent;" % theme.FG_DIM)
        h.addWidget(name)
        h.addStretch(1)
        val = QLabel("-")
        val.setStyleSheet("color:%s;background:transparent;font-family:%s;font-weight:600;" %
                          (self.model.color[i], theme.MONO))
        h.addWidget(val)
        self.rows[i] = val
        self.name_labels[i] = name
        self.dots[i] = d
        self.checks[i] = cb
        return row

    def _on_vis(self, i, on):
        self.model.set_shown(i, on)
        self.visChanged.emit()

    def refresh_names(self):
        for i in self.rows:
            self.name_labels[i].setText(self.model.disp[i])
            self.checks[i].blockSignals(True)
            self.checks[i].setChecked(self.model.shown[i])
            self.checks[i].blockSignals(False)
            self.rows[i].setStyleSheet(
                "color:%s;background:transparent;font-family:%s;font-weight:600;" %
                (self.model.color[i], theme.MONO))
        self.update()

    def _add_derived(self, block, name, unit, color):
        row = QWidget()
        h = QHBoxLayout(row)
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(7)
        h.addWidget(dot(theme.FG_DIM))
        lb = QLabel(name)
        lb.setStyleSheet("color:%s;background:transparent;" % theme.FG_DIM)
        h.addWidget(lb)
        h.addStretch(1)
        val = QLabel("-")
        val.setStyleSheet("color:%s;background:transparent;font-family:%s;font-weight:600;" %
                          (color, theme.MONO))
        h.addWidget(val)
        block.add_row(row)
        return val

    def _on_stat(self, on):
        self.stat_mode = bool(on)
        self.update()

    def update_values(self, vals, force=False):
        # 30 Hz 刷新 30 个 QLabel 纯属浪费: 人眼读不出差别, 但 setText 会触发重排.
        # 限到 ~12 Hz, 并且文本没变就不 setText (省掉无效的布局刷新).
        now = monotonic()
        if not force and now - self._last_values_at < 0.08:
            return
        self._last_values_at = now
        vbus_val = None
        ibus_val = None
        stat = self.stat_mode and self.store is not None
        for i in self.rows:
            v = vals[i] if i < len(vals) else None
            sname = CHANNELS[i][0]
            if stat:
                st = self.store.stats(i)
                if st is None:
                    txt = "-"
                else:
                    g, o = self.model.gain[i], self.model.off[i]
                    lo, hi = st[0], st[1]
                    if g < 0:
                        lo, hi = hi, lo
                    txt = "%s/%s/%s" % (num(lo * g + o, 3),
                                        num(hi * g + o, 3),
                                        num(st[2] * g + o, 3))
                if txt != self._row_txt[i]:
                    self.rows[i].setText(txt)
                    self._row_txt[i] = txt
                continue
            if v is None:
                txt = "-"
            elif sname.startswith("fault") or sname == "statusword":
                mask = int(round(v))
                txt = "/".join(fault_texts(mask)) if mask else "无"
            elif sname.startswith("sat"):
                txt = "1" if v > 0.5 else "0"
            else:
                txt = num(v)
            if txt != self._row_txt[i]:
                self.rows[i].setText(txt)
                self._row_txt[i] = txt
            if sname.startswith("Vbus"):
                vbus_val = v
            elif sname.startswith("Ibus"):
                ibus_val = v
        if not stat and self.power_val is not None and vbus_val is not None and ibus_val is not None:
            self.power_val.setText(num(vbus_val * ibus_val, 3))


class StatusBarWidget(QFrame):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("StatusBar")
        self.setFixedHeight(30)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(12, 0, 12, 0)
        lay.setSpacing(10)
        self.conn_dot = dot(theme.FG_FAINT, 9)
        lay.addWidget(self.conn_dot)
        self.lbl_conn = QLabel("未连接")
        lay.addWidget(self.lbl_conn)
        lay.addWidget(self._sep())
        self.lbl_info = QLabel("FW: —   HW: —")
        lay.addWidget(self.lbl_info)
        lay.addWidget(self._sep())
        self.lbl_io = QLabel("TX 0 B  RX 0 B")
        lay.addWidget(self.lbl_io)
        lay.addStretch(1)
        self.lbl_stat = QLabel("")
        lay.addWidget(self.lbl_stat)
        self._message_until = 0.0

    def _sep(self):
        s = QFrame()
        s.setObjectName("StatusSep")
        s.setFixedSize(1, 14)
        return s

    def set_connected(self, on):
        self.conn_dot.setStyleSheet("background:%s;border-radius:4px;" %
                                    (theme.GREEN if on else theme.FG_FAINT))
        self.lbl_conn.setText("已连接" if on else "未连接")

    def set_io(self, tx, rx):
        self.lbl_io.setText("TX %d B   RX %d B" % (tx, rx))

    def set_stats(self, fs, fps, dropped):
        if monotonic() >= self._message_until:
            self.lbl_stat.setText("采样 %.0f Hz · %.0f 帧/s · 丢帧 %d" % (fs, fps, dropped))

    def flash(self, text):
        """留出阅读时间，再恢复显示串口统计。"""
        self._message_until = monotonic() + 4.0
        self.lbl_stat.setText(text)


class ChannelDialog(QDialog):
    """通道设置: 显示名/增益/偏置/图1/图2; 以及显示时长/采样率."""

    def __init__(self, model, max_span=10.0, cache_span=60.0, fs=5000.0, parent=None):
        super().__init__(parent)
        self.model = model
        self.setWindowTitle("通道设置")
        self.resize(700, 640)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(12, 12, 12, 12)
        lay.setSpacing(8)

        top = QHBoxLayout()
        top.addWidget(QLabel("最大显示时长(s)"))
        self.ent_span = QLineEdit(num(max_span))
        self.ent_span.setFixedWidth(70)
        top.addWidget(self.ent_span)
        top.addSpacing(12)
        top.addWidget(QLabel("缓存时长(s)"))
        self.ent_cache = QLineEdit(num(cache_span))
        self.ent_cache.setFixedWidth(70)
        top.addWidget(self.ent_cache)
        top.addSpacing(12)
        top.addWidget(QLabel("采样率(Hz)"))
        self.ent_fs = QLineEdit(num(fs, 0))
        self.ent_fs.setFixedWidth(80)
        top.addWidget(self.ent_fs)
        top.addStretch(1)
        lay.addLayout(top)

        path, _, ok = source_info()
        if ok:
            src = "已自动绑定固件 vofa.c"
        else:
            src = "使用内置默认通道"
        text = "通道来源: " + src
        extra = _FW.summary()
        if extra:
            text += "   |   参数来源: " + extra
        self.lbl_src = QLabel(text)
        self.lbl_src.setWordWrap(True)
        self.lbl_src.setStyleSheet("color:%s;background:transparent;" % theme.FG_FAINT)
        if path:
            self.lbl_src.setToolTip(path)
        lay.addWidget(self.lbl_src)

        self.table = QTableWidget(len(WAVE_CHANNELS), 5)
        self.table.setHorizontalHeaderLabels(["短名", "显示名", "增益", "偏置", "显示"])
        self.table.verticalHeader().setVisible(False)
        self.table.setSelectionMode(QAbstractItemView.NoSelection)
        self.table.setEditTriggers(QAbstractItemView.DoubleClicked | QAbstractItemView.EditKeyPressed)
        hh = self.table.horizontalHeader()
        hh.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        hh.setSectionResizeMode(1, QHeaderView.Stretch)
        hh.setSectionResizeMode(2, QHeaderView.ResizeToContents)
        hh.setSectionResizeMode(3, QHeaderView.ResizeToContents)
        hh.setSectionResizeMode(4, QHeaderView.ResizeToContents)

        for row, i in enumerate(WAVE_CHANNELS):
            self._fill_row(row, i)
        lay.addWidget(self.table)

        brow = QHBoxLayout()
        b1 = QPushButton("全选")
        b2 = QPushButton("清空")
        b1.clicked.connect(lambda: self._set_all(True))
        b2.clicked.connect(lambda: self._set_all(False))
        brow.addWidget(b1)
        brow.addWidget(b2)
        brow.addStretch(1)
        lay.addLayout(brow)

        brow = QHBoxLayout()
        brow.addStretch(1)
        ok = QPushButton("确定")
        ok.setObjectName("Accent")
        cancel = QPushButton("取消")
        ok.clicked.connect(self._accept)
        cancel.clicked.connect(self.reject)
        brow.addWidget(cancel)
        brow.addWidget(ok)
        lay.addLayout(brow)

    def _fill_row(self, row, i):
        it0 = QTableWidgetItem(self.model.short[i])
        it0.setFlags(it0.flags() & ~Qt.ItemIsEditable)
        it0.setForeground(QColor(self.model.color[i]))
        self.table.setItem(row, 0, it0)
        self.table.setItem(row, 1, QTableWidgetItem(self.model.disp[i]))
        self.table.setItem(row, 2, QTableWidgetItem(num(self.model.gain[i])))
        self.table.setItem(row, 3, QTableWidgetItem(num(self.model.off[i])))
        it = QTableWidgetItem()
        it.setFlags(Qt.ItemIsUserCheckable | Qt.ItemIsEnabled)
        it.setCheckState(Qt.Checked if self.model.shown[i] else Qt.Unchecked)
        self.table.setItem(row, 4, it)

    def _set_all(self, on):
        for row in range(self.table.rowCount()):
            self.table.item(row, 4).setCheckState(Qt.Checked if on else Qt.Unchecked)

    def result_values(self):
        span = cache = fs = None
        for ent, name in ((self.ent_span, "span"), (self.ent_cache, "cache"), (self.ent_fs, "fs")):
            try:
                v = float(ent.text())
            except (TypeError, ValueError):
                continue
            if name == "span":
                span = v
            elif name == "cache":
                cache = v
            else:
                fs = v
        return span, cache, fs

    def _accept(self):
        for row, i in enumerate(WAVE_CHANNELS):
            name = self.table.item(row, 1).text().strip()
            if name:
                self.model.disp[i] = name
            try:
                self.model.gain[i] = float(self.table.item(row, 2).text())
            except (TypeError, ValueError):
                pass
            try:
                self.model.off[i] = float(self.table.item(row, 3).text())
            except (TypeError, ValueError):
                pass
            self.model.set_shown(i, self.table.item(row, 4).checkState() == Qt.Checked)
        self.accept()
