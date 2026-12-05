# -*- coding: utf-8 -*-
"""主窗口: 组装布局、串口/演示数据、主循环、配置持久化."""
import json
import math
import os
import time
from typing import NamedTuple, Optional

from PySide6.QtCore import Qt, QTimer, QPoint, QUrl, QStandardPaths
from PySide6.QtGui import QDesktopServices, QGuiApplication
from PySide6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QLabel, QPushButton, QComboBox,
    QSplitter, QLineEdit, QToolButton, QFrame, QMessageBox, QButtonGroup, QScrollArea,
    QFileDialog, QCheckBox, QInputDialog,
)

from . import theme
from .channels import ChannelModel, NCH, CHANNELS, index_of, STATUS_ITEMS, fault_texts
from .fwconfig import load as _load_fw
from .buffers import DataStore
from .protocol import CMD, FLOAT32_MAX, HEARTBEAT_INTERVAL_MS, MODES
from .serial_io import SerialIO, HAVE_SERIAL
from .plot import PlotWidget, OverviewWidget
from .panels import (TitleBar, LeftPanel, RightDataPanel, StatusBarWidget,
                     ChannelDialog, IconRail, num, TargetSlider)
from .recorder import Recorder, write_csv, default_dir, make_filename
from .presets import merge_presets
from .test_workflow import NfoTestDialog

CMD_NAME = {v: k for k, v in CMD.items()}

CFG_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "scope_cfg.json")
EDGE = 5

# 从固件源码自动读取限幅/采样率 (读不到用默认)
_FW = _load_fw()
_CUR_LIM = _FW.get_float("current_limit", 8.0)
_VEL_LIM = _FW.get_float("velocity_limit", 30.0)
DEFAULT_FS = _FW.fs or 200.0
PHASE_OC_ISR = _FW.fault_code("PHASE_OC_ISR", 1 << 5)
NFO_MODE = len(MODES)
NFO_CURRENT_MODE = NFO_MODE + 1
NFO_OP_MODES = {NFO_MODE: 1, NFO_CURRENT_MODE: 0}
MODE_NAMES = (*MODES, "NFO 无感", "NFO 电流")
NFO_STAGES = {1: "NFO 预定位", 2: "I/f 强拖", 3: "等待 NFO 接管", 4: "NFO 闭环"}
NFO_REPLY_TIMEOUT = 2.0
CURRENT_CONFIG_FIELDS = {"clim": "CLIM", "ibus_oc": "IBUSOC", "phase_oc": "PHASEOC"}
_NFO_PHASE_VEL_IDX = index_of("nfo_phase_vel")
_NFO_VEL_IDX = index_of("nfo_vel")

TARGET_DEFS = {
    # (标签, 命令键, 最小, 最大, 步长) —— 量程取自固件 current_limit / velocity_limit
    0: ("目标电流 (A)",    "torque",   -_CUR_LIM, _CUR_LIM, 0.001),
    1: ("目标速度 (rps)",  "velocity", -_VEL_LIM, _VEL_LIM, 0.001),
    2: ("目标角度 (rad)",  "position", -3.14159, 3.14159, 0.001),   # 单圈角度, 0 居中
    3: ("目标角度 (rad)",  "position", -3.14159, 3.14159, 0.001),
}


class NfoStartRequest(NamedTuple):
    requested_at: float
    target: float
    if_current: Optional[float]
    confirming: bool


class MainWindow(QWidget):
    def __init__(self, demo=False):
        super().__init__()
        self.demo = demo
        self.setWindowTitle("FOC 上位机")
        self.setWindowFlags(Qt.Window | Qt.FramelessWindowHint)
        self.setMinimumSize(1180, 720)
        self.setObjectName("MainWindow")
        self.setAttribute(Qt.WA_StyledBackground, True)
        self.setMouseTracking(True)
        self.cfg = self._load_cfg()

        self.model = ChannelModel()
        self.model.load_cfg(self.cfg.get("channels"))
        self.max_span = float(self.cfg.get("max_span", 10.0))
        self.cache_span = float(self.cfg.get("cache_span", 60.0))
        try:
            self.fs = float(self.cfg.get("fs", DEFAULT_FS))
        except (ValueError, TypeError):
            self.fs = DEFAULT_FS
        if not math.isfinite(self.fs) or self.fs <= 0:
            self.fs = DEFAULT_FS
        self._live_fs = self.fs
        self._device_wave_fs = None
        self._fast_wave_requested = False
        self._replaying = False
        self.store = DataStore(self.fs, self.max_span, self.cache_span)
        self.recorder = Recorder(self.fs)
        self.record_max_sec = float(self.cfg.get("record_max_sec", 120.0))
        self.io = SerialIO()
        self._enable_requested = False
        self._mode = None
        self._target_defs = TARGET_DEFS.copy()
        self._cur_lim = float(self.cfg.get("cur_limit", _CUR_LIM))
        self._vel_lim = float(self.cfg.get("vel_limit", _VEL_LIM))
        self._frozen = False
        self._last_fault = None
        self._nfo_enabled = False
        self._nfo_stage = None
        self._nfo_start_request = None
        self._nfo_start_until = 0.0
        self._device_config = {}
        self._device_config_at = 0.0
        self._device_status = None
        self._device_status_at = 0.0
        self._last_waveform_at = 0.0
        self._fault_idx = index_of("fault")
        if self._fault_idx is None:
            self._fault_idx = index_of("statusword")
        self._cfg_wait_until = 0.0
        self._demo_t = 0.0
        self._stat_t = time.time()
        self._stat_frames = 0
        self._resize_edge = None
        self._resize_geo = None
        self._is_max = False
        self._normal_geo = None

        self._motor_presets = merge_presets(self.cfg.get("motor_presets"))
        active_preset = self.cfg.get("active_preset")
        self._active_preset = active_preset if active_preset in self._motor_presets else "风机"

        self._build()
        self._wire()
        self._set_conn_ui(False)
        self.left.apply_stepper_cfg(self.cfg.get("steppers") or {})
        self.left.set_param_mode(self.cfg.get("param_mode", 1))
        self.left.set_presets(list(self._motor_presets.keys()), self._active_preset)
        self._update_target_defs()
        self._apply_saved_view()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(33)

        self._heartbeat_timer = QTimer(self)
        self._heartbeat_timer.timeout.connect(self._send_heartbeat)
        self._heartbeat_timer.start(HEARTBEAT_INTERVAL_MS)

        self._last_ports_key = None
        self.refresh_ports()
        self._port_timer = QTimer(self)
        self._port_timer.timeout.connect(self._auto_refresh_ports)
        self._port_timer.start(1500)

    # ================= 构建界面 =================
    def _build(self):
        outer = QVBoxLayout(self)
        outer.setContentsMargins(EDGE, EDGE, EDGE, EDGE)
        outer.setSpacing(0)
        root = QFrame()
        root.setObjectName("Root")
        root.setProperty("max", "0")
        self._outer = outer
        self._root = root
        outer.addWidget(root)
        v = QVBoxLayout(root)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(0)

        self.title = TitleBar()
        v.addWidget(self.title)

        tb_wrap = QWidget()
        tb_lay = QVBoxLayout(tb_wrap)
        tb_lay.setContentsMargins(8, 8, 8, 0)
        tb_lay.setSpacing(0)
        tb_lay.addWidget(self._build_toolbar())
        v.addWidget(tb_wrap)

        body = QHBoxLayout()
        body.setContentsMargins(8, 8, 8, 8)
        body.setSpacing(8)
        self.left = LeftPanel()
        left_scroll = QScrollArea()
        left_scroll.setWidgetResizable(True)
        left_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        left_scroll.setFrameShape(QFrame.NoFrame)
        left_scroll.setWidget(self.left)
        left_scroll.setFixedWidth(318)

        # 最左侧导航条: 波形控制 / 参数配置, 驱动 LeftPanel 的两个页面
        self.rail = IconRail([("波形控制", "wave"), ("参数配置", "tune")])
        self.rail.changed.connect(self.left.set_page)

        body.addWidget(self.rail)
        body.addWidget(left_scroll)
        body.addWidget(self._build_center(), 1)
        self.right = RightDataPanel(self.model, self.store)
        body.addWidget(self.right)
        v.addLayout(body, 1)

        self.statusbar = StatusBarWidget()
        v.addWidget(self.statusbar)

        self._restore_geometry()

    def _build_toolbar(self):
        bar = QFrame()
        bar.setObjectName("Toolbar")
        rows = QVBoxLayout(bar)
        rows.setContentsMargins(10, 8, 10, 8)
        rows.setSpacing(7)
        drive = QHBoxLayout()
        drive.setSpacing(8)
        tools = QHBoxLayout()
        tools.setSpacing(8)
        rows.addLayout(drive)
        rows.addLayout(tools)

        drive.addWidget(QLabel("模式"))
        seg = QFrame()
        seg.setObjectName("Seg")
        seg_lay = QHBoxLayout(seg)
        seg_lay.setContentsMargins(3, 3, 3, 3)
        seg_lay.setSpacing(2)
        self.mode_buttons = []
        self.mode_group = QButtonGroup(self)
        self.mode_group.setExclusive(True)
        for i, name in enumerate(MODE_NAMES):
            b = QPushButton(name)
            b.setObjectName("SegItem")
            b.setCheckable(True)
            b.setCursor(Qt.PointingHandCursor)
            if i not in NFO_OP_MODES:
                b.setFixedWidth(58)
            b.clicked.connect(lambda _=False, idx=i: self._on_mode(idx))
            self.mode_group.addButton(b, i)
            seg_lay.addWidget(b)
            self.mode_buttons.append(b)
        drive.addWidget(seg)

        self.lbl_fault = QLabel("—")
        self.btn_clear_fault = QPushButton("清除错误")
        self.btn_clear_fault.setEnabled(False)
        self.btn_clear_fault.setToolTip("先发送失能，再请求清除固件故障")

        self.btn_calib = QPushButton("校准")
        self.btn_calib.setToolTip("开始 R/L 参数校准 (电机需可自由转动)")
        # 两种齿槽标定方法写的是同一张表, 选一个即可
        self.btn_anticog_sweep = QPushButton("齿槽扫描★")
        self.btn_anticog_sweep.setToolTip(
            "【推荐】恒速扫描法 (0x2E): 速度环匀速 0.1 rps 正反各 4 圈,\n"
            "按机械角把电流分箱平均。约 90 s, 噪声比位置保持法低一个数量级,\n"
            "无步进扰动。实测 0.1 rps 转速纹波 -19%, 位置锁定分量 -35%")
        self.btn_anticog = QPushButton("齿槽标定(慢)")
        self.btn_anticog.setToolTip(
            "位置保持法 (0x28): 位置环把转子锁在每 0.7° 一格, 停稳后取 64 点平均,\n"
            "正反各扫一遍。约 2~4 分钟, 结果噪声较大 (单点约 3 mA)。\n"
            "保留作备用/对比: 电机行程受限、无法连续转圈时用这个")
        # 电机配置档 (固件 0x5F): 一键切换标称参数, 切换后会作废标定
        drive.addWidget(QLabel("电机"))
        self.cb_motor = QComboBox()
        self.cb_motor.addItems(["4310 云台", "5210 航模", "2312 航模"])
        self.cb_motor.setPlaceholderText("档位待确认")
        self.cb_motor.setCurrentIndex(-1)
        self.cb_motor.setToolTip(
            "电机配置档 (0x5F):\n"
            "  4310 云台: 8.29Ω / 3.4mH / 14 对极 / 0.9A / 带宽 300Hz\n"
            "  5210 航模: 0.03Ω / 9µH / KV300 / 44A / 带宽 1000Hz\n"
            "  2312 航模: 0.144Ω / 28.5µH / 7 对极 / KV960 / 带宽 600Hz\n"
            "⚠ 切换会作废标定 (编码器零位/极对数都变了), 必须重新跑 0x27")
        self.cb_motor.setFixedWidth(96)
        drive.addWidget(self.cb_motor)
        self._motor_profile = None
        self._motor_req = None
        # 用 activated(用户操作才触发): 重复选同一项也能重新下发,
        # 程序里 setCurrentIndex 同步状态时不会误发
        self.cb_motor.activated.connect(self._on_motor_profile)

        self.btn_enable = QPushButton("使能")
        self.btn_enable.setObjectName("Toggle")
        self.btn_enable.setCheckable(True)
        self.btn_disable = QPushButton("失能")
        self.btn_disable.setObjectName("Toggle")
        self.btn_disable.setCheckable(True)
        self.btn_zero = QPushButton("当前位置置零")
        self.btn_record = QPushButton("● 记录波形")
        self.btn_record.setObjectName("Toggle")
        self.btn_record.setCheckable(True)
        self.btn_record.setToolTip("开始录制全分辨率波形+命令; 再点一下停止并保存到桌面")
        for b in (self.btn_enable, self.btn_disable):
            drive.addWidget(b)
        drive.addStretch(1)
        drive.addWidget(QLabel("错误"))
        drive.addWidget(self.lbl_fault)
        drive.addWidget(self.btn_clear_fault)

        for b in (self.btn_calib, self.btn_anticog, self.btn_anticog_sweep, self.btn_zero):
            tools.addWidget(b)

        # A/B 调试开关 (固件 0x2A / 0x2B, 运行时即时生效)
        self.cb_anticog = QCheckBox("齿槽补偿")
        self.cb_anticog.setChecked(True)
        self.cb_anticog.setToolTip(
            "齿槽前馈在线开关 (0x2A)。用途: 做 A/B 验证补偿是否有效\n"
            "(低速匀速运行, 开/关各录 20~30 s, 对比通道 7 的转速纹波)。\n"
            "需要先跑过一次齿槽标定 (表在 Flash 里, 读参数看 COG=1)")
        self.cb_ff = QCheckBox("摩擦前馈")
        self.cb_ff.setChecked(True)
        self.cb_ff.setToolTip(
            "摩擦前馈在线开关 (0x2B)。稳态低速实测开关差异很小\n"
            "(0.1 rps: 0.0204 vs 0.0209 rps), 主要作用在启动/突破静摩擦时。\n"
            "出现低速抖动时可关掉排查是不是 BREAK/MOVE 换挡引起的")
        self.btn_dump_cog = QPushButton("导出齿槽表")
        self.btn_dump_cog.setToolTip(
            "0x2C: 把 Flash 里的 512 点齿槽表通过串口逐行打印 (索引,值),\n"
            "可用上位机日志/串口助手保存成 txt 做离线 FFT")
        for w in (self.cb_anticog, self.cb_ff, self.btn_dump_cog):
            tools.addWidget(w)
        self.btn_nfo_test = QPushButton("NFO 并行观测")
        self.btn_nfo_test.setToolTip("有感速度模式下对照编码器与 NFO 估算，自动录波")
        self.btn_nfo_test.setEnabled(False)
        tools.addWidget(self.btn_nfo_test)
        tools.addStretch(1)
        tools.addWidget(self.btn_record)
        self.btn_dump_cog.clicked.connect(lambda: self.send(CMD["dump_cog"]))
        self.cb_anticog.toggled.connect(
            lambda on: self.send(CMD["set_anticog"], 1.0 if on else 0.0))
        self.cb_ff.toggled.connect(
            lambda on: self.send(CMD["set_ff"], 1.0 if on else 0.0))
        return bar

    def _build_center(self):
        w = QWidget()
        v = QVBoxLayout(w)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(6)

        self.split = QSplitter(Qt.Vertical)
        self.plot_top = PlotWidget(self.store, self.model)
        self.plot_top.setToolTip(
            "左键拖动: 左右平移时间 / 上下缩放数值轴\n"
            "（第一次水平拖动会自动暂停跟随, 右上角会提示）\n"
            "双击: 恢复跟随最新数据    滚轮: 缩放时间轴")
        self.overview = OverviewWidget(self.store, self.model)
        self.plot_main = PlotWidget(self.store, self.model)
        self.plot_main.setToolTip(
            "左键拖动: 左右平移时间 / 上下缩放数值轴\n"
            "双击: 恢复跟随最新数据    滚轮: 缩放时间轴")
        self.split.addWidget(self.plot_top)
        self.split.addWidget(self.overview)
        self.split.addWidget(self.plot_main)
        self.split.setStretchFactor(0, 0)
        self.split.setStretchFactor(1, 0)
        self.split.setStretchFactor(2, 1)
        sizes = self.cfg.get("split", [210, 74, 360])
        if not (isinstance(sizes, list) and len(sizes) == 3):
            sizes = [210, 74, 360]
        self.split.setSizes(sizes)
        v.addWidget(self.split, 1)

        # 底部操作区统一收进一张白卡片, 和左右面板同一套层次
        ctrl = QFrame()
        ctrl.setObjectName("Card")
        theme.shadow(ctrl)
        cv = QVBoxLayout(ctrl)
        cv.setContentsMargins(11, 9, 11, 10)
        cv.setSpacing(8)

        row = QHBoxLayout()
        row.setSpacing(8)
        self.btn_clear = QPushButton("清空数据")
        row.addWidget(self.btn_clear)
        row.addWidget(QLabel("曲线冻结"))
        self.btn_freeze = QPushButton("关闭")
        self.btn_freeze.setCheckable(True)
        self.btn_freeze.setFixedWidth(64)
        row.addWidget(self.btn_freeze)
        row.addStretch(1)
        self.btn_auto = QPushButton("Auto")
        row.addWidget(self.btn_auto)
        cv.addLayout(row)

        row2 = QHBoxLayout()
        row2.setSpacing(8)
        self.lbl_target = QLabel(TARGET_DEFS[0][0])
        row2.addWidget(self.lbl_target)
        self.ent_target = QLineEdit("0")
        self.ent_target.setFixedWidth(72)
        self.ent_target.setAlignment(Qt.AlignCenter)
        row2.addWidget(self.ent_target)
        self.sld_target = TargetSlider()
        self.sld_target.setMinimumHeight(34)
        row2.addWidget(self.sld_target, 1)
        self.btn_target_lim = QPushButton("上限")
        self.btn_target_lim.setFixedHeight(26)
        self.btn_target_lim.setToolTip("点击直接修改当前滑条的限幅上限")
        row2.addWidget(self.btn_target_lim)
        self.btn_send_target = QToolButton()
        self.btn_send_target.setObjectName("SendBtn")
        self.btn_send_target.setToolTip("发送目标值（回车）")
        self.btn_send_target.setFixedHeight(26)
        self.btn_send_target.setCursor(Qt.PointingHandCursor)
        row2.addWidget(self.btn_send_target)
        cv.addLayout(row2)

        self.nfo_controls = QWidget()
        nfo_row = QHBoxLayout(self.nfo_controls)
        nfo_row.setContentsMargins(0, 0, 0, 0)
        nfo_row.setSpacing(8)
        self.cb_nfo_if = QCheckBox("I/f + NFO")
        self.cb_nfo_if.setToolTip(
            "勾选后，先由 I/f 升到接管转速，再切换到 NFO。\n"
            "不勾选时先尝试 NFO 直启，锁相失败可自动限流助启动一次。")
        nfo_row.addWidget(self.cb_nfo_if)
        self.lbl_if_current = QLabel("强拖电流 (A)")
        self.ent_if_current = QLineEdit()
        self.ent_if_current.setFixedWidth(66)
        self.ent_if_current.setAlignment(Qt.AlignCenter)
        self.lbl_if_current.setBuddy(self.ent_if_current)
        nfo_row.addWidget(self.lbl_if_current)
        nfo_row.addWidget(self.ent_if_current)
        self.lbl_nfo_state = QLabel()
        self.lbl_nfo_state.setToolTip("闭环时显示 NFO 估算的机械转速。波形中的「电机转速」来自编码器。")
        nfo_row.addWidget(self.lbl_nfo_state)
        nfo_row.addStretch(1)
        cv.addWidget(self.nfo_controls)
        v.addWidget(ctrl)

        self._apply_target(None)
        return w

    # ================= 信号 =================
    def _wire(self):
        self.title.request_settings.connect(self.open_settings)
        self.title.request_clear.connect(self.clear_data)
        self.title.request_spectrum.connect(self.open_spectrum)
        self.title.request_vector.connect(self.open_vector)
        self.title.request_replay.connect(self.open_replay)
        self.title.request_min.connect(self.showMinimized)
        self.title.request_max.connect(self._toggle_max)
        self.title.request_close.connect(self.close)

        self.left.btn_connect.clicked.connect(self.connect)
        self.left.btn_disconnect.clicked.connect(self.disconnect)
        self.left.btn_save.clicked.connect(self.save_to_flash)
        self.left.btn_reset.clicked.connect(self.reset_defaults)
        self.left.btn_read.clicked.connect(self.request_config)
        for key, s in self.left.steppers.items():
            s.changed.connect(lambda v, k=key: self._stepper_send(k, v))
            s.sent.connect(lambda v, k=key: self._stepper_send(k, v))
            s.configChanged.connect(self._save_cfg_later)
        for key, s in self.left.motor_steppers.items():
            s.changed.connect(lambda v, k=key: self._motor_stepper_send(k, v))
            s.sent.connect(lambda v, k=key: self._motor_stepper_send(k, v))
            s.configChanged.connect(self._save_cfg_later)
        self.left.cmb_preset.activated.connect(lambda _idx: self.apply_local_preset())
        self.left.btn_preset_apply.clicked.connect(lambda: self.apply_local_preset())
        self.left.btn_preset_save.clicked.connect(self.save_current_preset)
        self.left.btn_preset_save_as.clicked.connect(self.save_current_preset_as)
        self.left.cmb_param_mode.activated.connect(self._on_param_mode_changed)
        self.left.btn_apply_manual.clicked.connect(self.apply_manual_params)

        self.btn_enable.clicked.connect(self.enable)
        self.btn_disable.clicked.connect(self.disable)
        self.btn_clear_fault.clicked.connect(self.clear_fault)
        self.btn_calib.clicked.connect(self._start_calibration)
        self.btn_anticog.clicked.connect(lambda: self.send(CMD["anticog"]))
        self.btn_anticog_sweep.clicked.connect(lambda: self.send(CMD["anticog_sweep"]))
        self.btn_zero.clicked.connect(lambda: self.send(CMD["home"]))
        self.btn_record.clicked.connect(self.toggle_record)
        self.btn_nfo_test.clicked.connect(self.open_nfo_test)
        self.btn_clear.clicked.connect(self.clear_data)
        self.btn_freeze.clicked.connect(self.toggle_freeze)
        self.btn_auto.clicked.connect(self.autoscale_all)
        self.btn_target_lim.clicked.connect(self._edit_target_limit)
        self.btn_send_target.clicked.connect(self._send_target_now)
        self.cb_nfo_if.toggled.connect(self._refresh_nfo_controls)
        self.sld_target.valueChanged.connect(self._on_target_slider)
        self.sld_target.jumped.connect(self._on_target_jump)
        self.ent_target.returnPressed.connect(self._send_target_now)

        self.right.visChanged.connect(self._on_vis_changed)
        self.right.orderChanged.connect(self._save_cfg_later)
        self.overview.viewChanged.connect(self._on_overview_view)
        self.overview.resetRequested.connect(self._reset_view)

        self._sync_plots()

    # ================= 串口 =================
    def refresh_ports(self):
        infos = SerialIO.ports_info()
        self.left.populate_ports(infos)
        self._last_ports_key = self._ports_key(infos)

    @staticmethod
    def _ports_key(infos):
        return tuple((d["device"], d["desc"], d["kind"]) for d in infos)

    def _auto_refresh_ports(self):
        try:
            if self.left.cmb_port.view().isVisible():
                return
        except Exception:
            pass
        infos = SerialIO.ports_info()
        key = self._ports_key(infos)
        if key != self._last_ports_key:
            self.left.populate_ports(infos)
            self._last_ports_key = key

    def connect(self):
        if not HAVE_SERIAL:
            QMessageBox.critical(self, "错误", "未安装 pyserial: pip install pyserial")
            return
        dev = self.left.current_port()
        if not dev:
            QMessageBox.warning(self, "提示", "先选择串口 (可点刷新)")
            return
        try:
            self.io.open(dev)
        except Exception as e:
            import traceback
            QMessageBox.critical(self, "打开失败", "%s\n\n%s" % (e, traceback.format_exc()))
            return
        if not self.send(CMD["disable"]):
            self.io.close()
            self._set_conn_ui(False)
            return
        self.demo = False
        if self._replaying:
            self._replaying = False
            self.fs = self.store.fs = self._live_fs
            self.store.max_span = self.max_span
            self.store.cache_span = self.cache_span
            for plot in (self.plot_top, self.plot_main):
                plot.max_span = self.max_span
                plot.t_span = min(plot.t_span, self.max_span)
                plot.follow = True
            self.clear_data()
        elif self.fs != self._live_fs:
            self.fs = self.store.fs = self._live_fs
            self.clear_data()
        self._set_conn_ui(True)
        # 脚本可能留下裁剪后的波形布局。上位机使用完整通道表。
        self.send(CMD["vofa_mask_reset"])
        # 连接后把当前选择的运行模式下发给固件 (未选择模式则不发送)
        if self._mode is not None:
            self.send(CMD["opmode"], float(NFO_OP_MODES.get(self._mode, self._mode)))
        # 连接后自动读取一次设备参数
        self.request_config()
        self.request_statusword()

    def disconnect(self):
        if self.io.is_open() and not self.io.link_lost:
            self.send(CMD["disable"])
            if self._fast_wave_requested:
                self.send(CMD["vofa_fast"], 0.0)
        self.io.close()
        self._set_conn_ui(False)

    def _send_heartbeat(self):
        if self.io.is_open() and not self.io.link_lost:
            self.io.send(CMD["heartbeat"])

    def _set_conn_ui(self, on):
        self.left.btn_connect.setEnabled(not on)
        self.left.btn_disconnect.setEnabled(on)
        self.title.set_connected(on, "已连接" if on else "未连接")
        self.statusbar.set_connected(on)
        for button in (self.btn_disable, self.btn_anticog,
                       self.btn_anticog_sweep, self.btn_zero):
            button.setEnabled(on)
        self._last_fault = None
        if not on:
            self._device_wave_fs = None
            self._fast_wave_requested = False
            self._device_config = {}
            self._device_config_at = 0.0
            self._device_status = None
            self._device_status_at = 0.0
            self._last_waveform_at = 0.0
            self._nfo_stage = None
        self.lbl_fault.setToolTip("")
        self._motor_profile = None
        self._motor_req = None
        self.cb_motor.setCurrentIndex(-1)
        if not on:
            self._cfg_wait_until = 0.0
            self.ent_if_current.clear()
            self._clear_enable()
            self._clear_mode()
        self._show_fault()

    def _clear_mode(self):
        self._mode = None
        self.mode_group.setExclusive(False)
        for b in self.mode_buttons:
            b.setChecked(False)
        self.mode_group.setExclusive(True)
        self._apply_target(None)

    def send(self, cid, val=None):
        if not self.io.send(cid, val):
            self.statusbar.flash("命令发送失败，请检查串口连接")
            return False
        self._record_event(cid, val)
        return True

    def _record_event(self, cid, val):
        """录制中时, 把发出的命令记进时间线 (与波形写同一文件)."""
        if not self.recorder.is_active():
            return
        name = CMD_NAME.get(cid, "0x%02X" % cid)
        if cid == CMD["opmode"] and val is not None:
            try:
                i = int(val)
                val = "%s(%d)" % (MODES[i] if 0 <= i < len(MODES) else "?", i)
            except (TypeError, ValueError):
                pass
        self.recorder.add_event(name, val)

    def _stepper_send(self, key, val):
        field = CURRENT_CONFIG_FIELDS.get(key)
        if field is not None:
            if field not in self._device_config or not self._valid_current_setting(val):
                return
        manual_key = {
            "clim": "manual_clim",
            "phase_oc": "manual_phase_oc",
            "velkp": "manual_vel_kp",
            "velki": "manual_vel_ki",
            "vel_ramp": "manual_vel_ramp",
            "cur_ramp": "manual_cur_ramp",
        }.get(key)
        if manual_key and manual_key in self.left.motor_steppers:
            self.left.motor_steppers[manual_key].set_value(val)
        if self.send(CMD[key], val) and field is not None:
            self.request_config()

    def _valid_manual_motor_params(self):
        ms = self.left.motor_steppers
        pp = ms["pole_pairs"].value()
        r = ms["phase_r"].value()
        l_uh = ms["phase_l_uh"].value()
        lam_mwb = ms["flux_mwb"].value()
        vlim = ms["vel_lim"].value()
        clim = ms["manual_clim"].value()
        phase_oc = ms["manual_phase_oc"].value()
        vel_kp = ms["manual_vel_kp"].value()
        vel_ki = ms["manual_vel_ki"].value()
        vel_ramp = ms["manual_vel_ramp"].value()
        cur_ramp = ms["manual_cur_ramp"].value()
        if not (1 <= round(pp) <= 40) or abs(pp - round(pp)) > 1e-4:
            self.statusbar.flash("极对数须为 1~40 的整数")
            return None
        if not all(math.isfinite(x) and x > 0.0 for x in (
            r, l_uh, lam_mwb, vlim, clim, phase_oc, vel_kp, vel_ki, vel_ramp, cur_ramp
        )):
            self.statusbar.flash("电机参数、限流、速度环及斜坡参数须全部大于 0")
            return None
        if clim > phase_oc * 0.9 + 1e-4:
            self.statusbar.flash("电流限制须 ≤ 相过流 × 0.9（上限 %.2f A）" % (phase_oc * 0.9))
            return None
        return {
            "pole_pairs": float(int(round(pp))),
            "phase_r": float(r),
            "phase_l": float(l_uh * 1e-6),
            "flux_linkage": float(lam_mwb),
            "vel_lim": float(vlim),
            "clim": float(clim),
            "phase_oc": float(phase_oc),
            "vel_kp": float(vel_kp),
            "vel_ki": float(vel_ki),
            "vel_ramp": float(vel_ramp),
            "cur_ramp": float(cur_ramp),
        }

    def _motor_stepper_send(self, key, val):
        if self.left.current_param_mode() != 1:
            return
        self._save_cfg_later()
        if not self.io.is_open() or self.io.link_lost:
            return
        if self._enable_requested or self._nfo_busy():
            self.statusbar.flash("请先失能再修改电机参数")
            return
        if not math.isfinite(val) or val <= 0.0:
            self.statusbar.flash("请输入大于 0 的有效电机参数")
            return
        if key in ("manual_clim", "manual_phase_oc"):
            stepper_key = "clim" if key == "manual_clim" else "phase_oc"
            field = CURRENT_CONFIG_FIELDS[stepper_key]
            if field not in self._device_config or not self._valid_current_setting(val):
                return
            if (key == "manual_clim"
                    and val > self.left.motor_steppers["manual_phase_oc"].value() * 0.9 + 1e-4):
                self.statusbar.flash("电流限制须 ≤ 相过流 × 0.9")
                return
            self.left.steppers[stepper_key].set_value(val)
            if self.send(CMD["param_mode"], 1.0) and self.send(CMD[stepper_key], float(val)):
                self.request_config()
            return
        if key in ("manual_vel_kp", "manual_vel_ki", "manual_vel_ramp", "manual_cur_ramp"):
            stepper_key = {
                "manual_vel_kp": "velkp",
                "manual_vel_ki": "velki",
                "manual_vel_ramp": "vel_ramp",
                "manual_cur_ramp": "cur_ramp",
            }[key]
            self.left.steppers[stepper_key].set_value(val)
            if self.send(CMD["param_mode"], 1.0) and self.send(CMD[stepper_key], float(val)):
                self.request_config()
            return
        cmd_map = {
            "pole_pairs": ("pole_pairs", lambda v: float(int(round(v)))),
            "phase_r": ("phase_r", float),
            "phase_l_uh": ("phase_l", lambda v: float(v * 1e-6)),
            "flux_mwb": ("flux_linkage", float),
            "vel_lim": ("vel_lim", float),
        }
        if key == "pole_pairs" and (not (1 <= round(val) <= 40) or abs(val - round(val)) > 1e-4):
            self.statusbar.flash("极对数须为 1~40 的整数")
            return
        cmd_key, conv = cmd_map[key]
        if self.send(CMD["param_mode"], 1.0) and self.send(CMD[cmd_key], conv(val)):
            self.request_config()

    def _on_param_mode_changed(self, _idx):
        mode = self.left.current_param_mode()
        if self.io.is_open() and not self.io.link_lost and (self._enable_requested or self._nfo_busy()):
            self.statusbar.flash("请先失能再切换参数模式")
            self.left.set_param_mode(0 if mode == 1 else 1)
            return
        self.left.update_param_mode_ui()
        self._save_cfg_later()
        if self.io.is_open() and not self.io.link_lost:
            if mode == 1:
                self.apply_manual_params()
            elif self.send(CMD["param_mode"], 0.0):
                self.request_config()
                self.statusbar.flash("已切到自动校准模式，请接编码器后运行校准 (0x27)")

    def _snapshot_current_preset(self):
        ms = self.left.motor_steppers
        st = self.left.steppers
        return {
            "pole_pairs": float(int(round(ms["pole_pairs"].value()))),
            "phase_r": float(ms["phase_r"].value()),
            "phase_l_uh": float(ms["phase_l_uh"].value()),
            "flux_mwb": float(ms["flux_mwb"].value()),
            "vel_lim": float(ms["vel_lim"].value()),
            "clim": float(ms["manual_clim"].value()),
            "phase_oc": float(ms["manual_phase_oc"].value()),
            "ibus_oc": float(st["ibus_oc"].value()),
            "curbw": float(st["curbw"].value()),
            "vel_kp": float(ms["manual_vel_kp"].value()),
            "vel_ki": float(ms["manual_vel_ki"].value()),
            "vel_ramp": float(ms["manual_vel_ramp"].value()),
            "cur_ramp": float(ms["manual_cur_ramp"].value()),
            "pos_kp": float(st["poskp"].value()),
            "uv": float(st["uv"].value()),
            "ov": float(st["ov"].value()),
            "param_mode": int(self.left.current_param_mode()),
            "use_if": bool(self.cb_nfo_if.isChecked()),
            "if_current": self.ent_if_current.text().strip(),
        }

    def save_current_preset(self):
        name = self.left.current_preset_name() or self._active_preset
        if not name:
            return False
        self._motor_presets[name] = self._snapshot_current_preset()
        self._active_preset = name
        self.left.set_presets(list(self._motor_presets.keys()), name)
        self.save_cfg()
        self.statusbar.flash(f"已保存当前全部参数到本地配置「{name}」")
        return True

    def save_current_preset_as(self):
        base = self.left.current_preset_name() or "新电机"
        name, ok = QInputDialog.getText(
            self, "另存为本地电机配置", "配置名称：", text=base,
        )
        name = name.strip() if ok else ""
        if not name:
            return False
        self._motor_presets[name] = self._snapshot_current_preset()
        self._active_preset = name
        self.left.set_presets(list(self._motor_presets.keys()), name)
        self.save_cfg()
        self.statusbar.flash(f"已另存本地电机配置「{name}」")
        return True

    def apply_local_preset(self, name=None):
        target_name = name or self.left.current_preset_name()
        preset = self._motor_presets.get(target_name)
        if not preset:
            return False
        connected = self.io.is_open() and not self.io.link_lost
        if connected and (self._enable_requested or self._nfo_busy()):
            self.left.set_presets(list(self._motor_presets.keys()), self._active_preset)
            self.statusbar.flash("请先失能再切换本地电机配置")
            return False

        ms = self.left.motor_steppers
        st = self.left.steppers
        ms["pole_pairs"].set_value(preset["pole_pairs"])
        ms["phase_r"].set_value(preset["phase_r"])
        ms["phase_l_uh"].set_value(preset["phase_l_uh"])
        ms["flux_mwb"].set_value(preset["flux_mwb"])
        ms["vel_lim"].set_value(preset["vel_lim"])
        ms["manual_clim"].set_value(preset["clim"])
        ms["manual_phase_oc"].set_value(preset["phase_oc"])
        vel_ramp = float(preset.get("vel_ramp", st["vel_ramp"].value()))
        cur_ramp = float(preset.get("cur_ramp", st["cur_ramp"].value()))
        ms["manual_vel_kp"].set_value(preset["vel_kp"])
        ms["manual_vel_ki"].set_value(preset["vel_ki"])
        ms["manual_vel_ramp"].set_value(vel_ramp)
        ms["manual_cur_ramp"].set_value(cur_ramp)

        st["clim"].set_value(preset["clim"])
        st["phase_oc"].set_value(preset["phase_oc"])
        st["ibus_oc"].set_value(preset["ibus_oc"])
        st["curbw"].set_value(preset["curbw"])
        st["velkp"].set_value(preset["vel_kp"])
        st["velki"].set_value(preset["vel_ki"])
        st["vel_ramp"].set_value(vel_ramp)
        st["cur_ramp"].set_value(cur_ramp)
        st["poskp"].set_value(preset["pos_kp"])
        st["uv"].set_value(preset["uv"])
        st["ov"].set_value(preset["ov"])

        self._cur_lim = max(0.001, float(preset["clim"]))
        self._vel_lim = max(0.001, float(preset["vel_lim"]))
        self._update_target_defs()
        self.left.set_param_mode(preset.get("param_mode", 1))
        self.cb_nfo_if.setChecked(bool(preset.get("use_if", True)))
        self.ent_if_current.setText(str(preset.get("if_current", "") or ""))
        self._active_preset = target_name
        self.left.set_presets(list(self._motor_presets.keys()), target_name)
        self._refresh_nfo_controls()
        self.save_cfg()

        if not connected:
            self.statusbar.flash(f"已切换本地配置「{target_name}」（连接串口后可一键写入驱动器）")
            return True

        for key in ("uv", "ov", "poskp"):
            if not self.send(CMD[key], st[key].value()):
                return False
        if "IBUSOC" in self._device_config:
            if not self.send(CMD["ibus_oc"], st["ibus_oc"].value()):
                return False
        if not self.apply_manual_params():
            return False
        if "IFCUR" in self._device_config:
            try:
                if_cur = float(self.ent_if_current.text().strip())
            except ValueError:
                if_cur = 0.0
            if math.isfinite(if_cur) and if_cur > 0.0:
                self.send(CMD["sensorless_if_current"], if_cur)
                self.request_config()
        self.statusbar.flash(f"已一键切换到「{target_name}」并写入驱动器")
        return True

    def apply_manual_params(self):
        params = self._valid_manual_motor_params()
        if params is None:
            return False
        self.left.set_param_mode(1)
        self.left.steppers["phase_oc"].set_value(params["phase_oc"])
        self.left.steppers["clim"].set_value(params["clim"])
        self.left.steppers["velkp"].set_value(params["vel_kp"])
        self.left.steppers["velki"].set_value(params["vel_ki"])
        self.left.steppers["vel_ramp"].set_value(params["vel_ramp"])
        self.left.steppers["cur_ramp"].set_value(params["cur_ramp"])
        self._save_cfg_later()
        if not self.io.is_open() or self.io.link_lost:
            self.statusbar.flash("串口未连接；参数已保存至本地界面，连接后再写入驱动器")
            return False
        if self._enable_requested or self._nfo_busy():
            self.statusbar.flash("请先失能再写入电机参数")
            return False
        seq = [
            (CMD["param_mode"], 1.0),
            (CMD["pole_pairs"], params["pole_pairs"]),
            (CMD["phase_r"], params["phase_r"]),
            (CMD["phase_l"], params["phase_l"]),
            (CMD["flux_linkage"], params["flux_linkage"]),
            (CMD["vel_lim"], params["vel_lim"]),
            (CMD["curbw"], self.left.steppers["curbw"].value()),
            (CMD["velkp"], params["vel_kp"]),
            (CMD["velki"], params["vel_ki"]),
            (CMD["vel_ramp"], params["vel_ramp"]),
            (CMD["cur_ramp"], params["cur_ramp"]),
        ]
        if "PHASEOC" in self._device_config:
            seq.append((CMD["phase_oc"], params["phase_oc"]))
        if "IBUSOC" in self._device_config and self.left.steppers["ibus_oc"].value() < params["clim"]:
            ibus_oc = min(16.0, max(params["clim"], params["phase_oc"]))
            self.left.steppers["ibus_oc"].set_value(ibus_oc)
            seq.append((CMD["ibus_oc"], ibus_oc))
        if "CLIM" in self._device_config:
            seq.append((CMD["clim"], params["clim"]))
        for cid, v in seq:
            if not self.send(cid, v):
                return False
        self.request_config()
        self.statusbar.flash("手动电机参数及限流/过流阈值已下发（调试满意后可点「保存到 Flash (3F)」）")
        return True

    def _valid_current_setting(self, value):
        if 0 < value <= FLOAT32_MAX:
            return True
        self.statusbar.flash("请输入大于 0 的有效电流值（A）")
        return False

    def reset_defaults(self):
        r = QMessageBox.question(
            self, "恢复默认参数",
            "将恢复固件出厂默认参数并清除校准 (需重新校准), 继续?",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if r == QMessageBox.Yes and self.send(CMD["reset"]):
            self._motor_profile = None
            self._motor_req = None
            self.cb_motor.setCurrentIndex(-1)
            self._update_calibration_button()
            # 固件恢复默认后是 4310 档, 读回让界面同步
            QTimer.singleShot(500, self.request_config)

    # ================= 读取/保存设备参数 =================
    def save_to_flash(self):
        if not self.io.is_open():
            return
        # 先把界面当前参数全部下发, 再保存, 确保 Flash 与界面一致。
        # 若支持双模式 (PMODE), 先按当前模式同步参数模式和电机本体参数, 再算带宽/PI。
        # 电流带宽会按 R/L 重算 Kp/Ki, 所以先发带宽, 再发电流环 Kp/Ki(手动值优先)。
        # 先写相过流阈值，让下发的电流限制按新阈值计算。
        if "PMODE" in self._device_config:
            mode = self.left.current_param_mode()
            if mode == 1:
                params = self._valid_manual_motor_params()
                if params is None:
                    return
                self.left.steppers["phase_oc"].set_value(params["phase_oc"])
                self.left.steppers["clim"].set_value(params["clim"])
                self.left.steppers["velkp"].set_value(params["vel_kp"])
                self.left.steppers["velki"].set_value(params["vel_ki"])
                self.left.steppers["vel_ramp"].set_value(params["vel_ramp"])
                self.left.steppers["cur_ramp"].set_value(params["cur_ramp"])
                if "IBUSOC" in self._device_config and self.left.steppers["ibus_oc"].value() < params["clim"]:
                    self.left.steppers["ibus_oc"].set_value(
                        min(16.0, max(params["clim"], params["phase_oc"]))
                    )
                for cid, val in (
                    (CMD["param_mode"], 1.0),
                    (CMD["pole_pairs"], params["pole_pairs"]),
                    (CMD["phase_r"], params["phase_r"]),
                    (CMD["phase_l"], params["phase_l"]),
                    (CMD["flux_linkage"], params["flux_linkage"]),
                    (CMD["vel_lim"], params["vel_lim"]),
                ):
                    if not self.send(cid, val):
                        return
            else:
                if not self.send(CMD["param_mode"], 0.0):
                    return
        values = {
            key: stepper.value() for key, stepper in self.left.steppers.items()
            if key not in CURRENT_CONFIG_FIELDS or CURRENT_CONFIG_FIELDS[key] in self._device_config
        }
        for key in CURRENT_CONFIG_FIELDS.keys() & values.keys():
            if not self._valid_current_setting(values[key]):
                return
        for key in sorted(values, key=lambda key: key not in ("curbw", "phase_oc")):
            if not self.send(CMD[key], values[key]):
                return
        if self.send(CMD["save"]):
            self.request_config()
            self.statusbar.flash("保存请求已发送；写入结果见固件日志")

    def request_config(self):
        if not self.io.is_open():
            return
        if self.send(CMD["getcfg"]):
            self._cfg_wait_until = time.monotonic() + 1.5
            self.statusbar.flash("正在读取设备参数…")

    def request_statusword(self):
        if self.io.is_open():
            self.send(CMD["get_status"])

    def open_nfo_test(self):
        if self._nfo_busy():
            return
        if not self.io.is_open() or self.demo:
            QMessageBox.information(self, "NFO 测试流程", "请先连接驱动器，再开始测试准备。")
            return
        dialog = getattr(self, "_nfo_test_dialog", None)
        if dialog is None:
            dialog = NfoTestDialog(self)
            self._nfo_test_dialog = dialog
        dialog.show()
        dialog.raise_()
        dialog.activateWindow()

    def _nfo_busy(self):
        return (self._nfo_enabled or self._nfo_start_request is not None
                or self._nfo_start_until != 0.0
                or self._nfo_stage in NFO_STAGES)

    def _refresh_nfo_controls(self):
        dialog = getattr(self, "_nfo_test_dialog", None)
        parallel_running = dialog is not None and dialog._running
        connected = self.io.is_open() and not self.io.link_lost
        busy = self._nfo_busy()
        for key, field in CURRENT_CONFIG_FIELDS.items():
            self.left.steppers[key].setEnabled(
                connected and not parallel_running and field in self._device_config
            )
        self.left.cmb_param_mode.setEnabled(not parallel_running and not busy and not self._enable_requested)
        self.left.btn_apply_manual.setEnabled(
            not parallel_running and not busy and not self._enable_requested
            and self.left.current_param_mode() == 1
        )
        self.btn_nfo_test.setEnabled(connected and not self.demo and not busy)
        self.cb_nfo_if.setEnabled(connected and not self.demo and not parallel_running
                                  and not busy and self._nfo_stage == 0)
        cfg = self._device_config
        show_if_current = self._mode in NFO_OP_MODES and self.cb_nfo_if.isChecked()
        can_set_if_current = "IFCUR" in cfg and "IFHOLD" in cfg
        self.lbl_if_current.setVisible(show_if_current)
        self.ent_if_current.setVisible(show_if_current)
        self.ent_if_current.setEnabled(
            connected and not self.demo and not parallel_running and can_set_if_current
            and self._nfo_stage == 0 and self._nfo_start_request is None
            and not self._nfo_start_until
        )
        self.ent_if_current.setPlaceholderText(num(cfg["IFCUR"], 3) if can_set_if_current else "板载值")
        self.ent_if_current.setToolTip(
            "单位 A。启动前应用，留空使用驱动器当前值。" if can_set_if_current
            else "更新固件后可在此设置强拖电流。"
        )
        if not parallel_running:
            for idx, button in enumerate(self.mode_buttons):
                button.setEnabled(not busy and (idx not in NFO_OP_MODES or not self._enable_requested))
            self.cb_anticog.setEnabled(not busy)
            self.cb_motor.setEnabled(not busy)
            for button in (self.btn_anticog, self.btn_anticog_sweep, self.btn_zero):
                button.setEnabled(connected and not busy)
        self.nfo_controls.setVisible(self._mode in NFO_OP_MODES or self._nfo_stage in NFO_STAGES)
        if self._nfo_start_request is not None:
            label = "正在确认强拖电流" if self._nfo_start_request.confirming else "正在读取状态"
        elif self._nfo_start_until:
            label = "等待无感启动"
        else:
            idle_label = "NFO 待使能"
            if self._nfo_enabled:
                idle_label = "等待电流给定" if self._mode == NFO_CURRENT_MODE else "等待速度给定"
            label = NFO_STAGES.get(self._nfo_stage, idle_label)
        self.lbl_nfo_state.setText(label)

    def _nfo_target_valid(self, target, *, starting=False):
        cfg = self._device_config
        if self._mode == NFO_CURRENT_MODE:
            return (cfg.get("PP", 0) >= 1 and cfg.get("VLIM", 0) > 0
                    and cfg.get("CLIM", 0) > 0
                    and abs(target) <= cfg["CLIM"]
                    and (not starting or target != 0.0))
        speed = abs(target)
        return (cfg.get("PP", 0) >= 1 and speed <= cfg.get("VLIM", 0)
                and speed * cfg["PP"] >= 10.0)

    def _start_nfo(self, target):
        text = self.ent_if_current.text().strip() if self.cb_nfo_if.isChecked() else ""
        try:
            if_current = float(text) if text else None
        except ValueError:
            self.statusbar.flash("请输入有效的 I/f 强拖电流 (A)")
            return
        if if_current is not None and (not math.isfinite(if_current) or if_current <= 0.0):
            self.statusbar.flash("I/f 强拖电流须为正数，单位 A")
            return
        self._request_nfo_start(target, if_current)

    def _request_nfo_start(self, target, if_current, *, confirming=False):
        requested_at = time.monotonic()
        if self.send(CMD["getcfg"]) and self.send(CMD["get_status"]):
            self._nfo_start_request = NfoStartRequest(requested_at, target, if_current, confirming)
            self._show_fault()
            return True
        return False

    @staticmethod
    def _nfo_params_ready(cfg):
        if cfg.get("PP", 0) < 1 or cfg.get("VLIM", 0) <= 0:
            return False
        if any(cfg.get(key, 0) <= 0 for key in ("R", "L", "LAM")):
            return False
        return cfg.get("CAL") == 1 or cfg.get("PMODE") == 1

    def _progress_nfo_start(self):
        now = time.monotonic()
        if self._nfo_start_until and now >= self._nfo_start_until:
            if self.disable():
                self.statusbar.flash("未收到无感启动确认，已请求失能")
        if self._nfo_start_request is None:
            return
        requested_at, target, if_current, confirming = self._nfo_start_request
        cfg, status = self._device_config, self._device_status
        use_if = self.cb_nfo_if.isChecked()
        if now - requested_at >= NFO_REPLY_TIMEOUT:
            error = "未收到设备参数或状态，无感启动已取消"
        elif min(self._device_config_at, self._device_status_at) < requested_at:
            return
        elif (status["armed"] or status["on"] or status["errors"]
              or self._last_fault not in (None, 0) or self._nfo_stage != 0):
            error = "驱动器有故障或仍在运行，请先失能并处理故障"
        elif not self._nfo_params_ready(cfg):
            if self.left.current_param_mode() == 1 and "PMODE" in cfg:
                error = "手动参数未写入驱动器或无效，请在「参数配置」页点击「写入手动参数到驱动器」"
            else:
                error = "无感启动需要有效的电机标定参数"
        elif self._mode == NFO_CURRENT_MODE and cfg.get("NFOI") != 1:
            error = "设备固件需要更新才可使用 NFO 电流模式"
        elif use_if and cfg.get("IFHZ", 0) <= 0:
            error = "设备固件需要更新才可使用 I/f + NFO"
        elif cfg.get("OP") != NFO_OP_MODES[self._mode]:
            error = f"设备尚未确认控制模式，请失能后重新选择 {MODE_NAMES[self._mode]}"
        elif not self._nfo_target_valid(target, starting=True):
            if self._mode == NFO_CURRENT_MODE:
                error = "启动电流须为非零值，且处于设备限流范围内"
            else:
                error = "目标速度幅值须在 NFO 有效门限与固件限速之间"
        elif use_if and cfg["IFHZ"] > cfg["VLIM"] * cfg["PP"]:
            error = "固件限速低于 I/f 接管转速，已取消启动"
        elif use_if and if_current is not None:
            minimum, maximum = cfg.get("IFHOLD", 0.0), cfg.get("CLIM", 0.0)
            reported = cfg.get("IFCUR")
            if reported is None or minimum <= 0.0:
                error = "设备固件需要更新才可设置 I/f 强拖电流"
            elif not minimum <= if_current <= maximum:
                error = f"I/f 强拖电流须在接管电流 {minimum:g} A 与限流 {maximum:g} A 之间"
            elif math.isclose(reported, if_current, rel_tol=1e-7):
                error = None
            elif confirming:
                error = f"驱动器回读强拖电流为 {reported:g} A，与给定不符，已取消启动"
            elif (self.send(CMD["sensorless_if_current"], if_current)
                  and self._request_nfo_start(target, if_current, confirming=True)):
                return
            else:
                error = "I/f 强拖电流发送失败，已取消启动"
        else:
            error = None

        if error is None:
            start_cmd = CMD["sensorless_start_if" if use_if else "sensorless_start"]
            if self.send(CMD["set_anticog"], 0.0):
                blocked = self.cb_anticog.blockSignals(True)
                self.cb_anticog.setChecked(False)
                self.cb_anticog.blockSignals(blocked)
                if self.send(CMD[self._target_key], target) and self.send(start_cmd):
                    self._nfo_start_until = time.monotonic() + NFO_REPLY_TIMEOUT
                    start_mode = "I/f + NFO" if use_if else "NFO 直启"
                    self.statusbar.flash(f"已发送 {start_mode} 请求，等待预定位")
        self._nfo_start_request = None
        self._show_fault()
        if error:
            self.statusbar.flash(error)

    def _update_nfo_feedback(self, vals):
        # 短帧可能来自旧固件或尚未复位的通道掩码。
        if len(vals) < NCH:
            return
        stage = vals[index_of("sl_state")]
        if stage not in range(7):
            return
        if self._nfo_stage != stage:
            if self._nfo_stage in NFO_STAGES and stage not in NFO_STAGES:
                self._clear_enable()
            self._nfo_stage = int(stage)
            if stage in NFO_STAGES:
                self._nfo_start_until = 0.0
            self._show_fault()
        if stage == 4:
            if self._mode == NFO_CURRENT_MODE:
                iq = vals[index_of("Iq")]
                if math.isfinite(iq):
                    self.lbl_nfo_state.setText(f"NFO 电流闭环 · {iq:+.2f} A")
                return
            self.lbl_nfo_state.setText(NFO_STAGES[4])

    def _update_target_defs(self):
        self._target_defs[0] = ("目标电流 (A)", "torque", -self._cur_lim, self._cur_lim, 0.001)
        self._target_defs[1] = ("目标速度 (rps)", "velocity", -self._vel_lim, self._vel_lim, 0.001)
        if self._mode is not None:
            self._apply_target(self._mode, preserve=True)

    def _on_motor_profile(self, idx):
        prev = self._motor_profile if self._motor_profile is not None else -1
        # 切换会覆盖参数并作废标定, 必须二次确认
        ret = QMessageBox.question(
            self, "切换电机配置档",
            "切换电机配置档会覆盖当前电机参数，并作废标定 / 齿槽表。\n"
            "切换后必须重新跑「校准」(0x27)。\n\n"
            "确定切换到「%s」吗？" % self.cb_motor.currentText(),
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if ret != QMessageBox.Yes:
            self.cb_motor.setCurrentIndex(prev)  # 不触发 activated, 安全
            return
        if not self.send(CMD["motor_profile"], float(idx)):
            self.cb_motor.setCurrentIndex(prev)
            return
        self._motor_req = idx
        self._update_calibration_button()
        self.statusbar.flash(
            "已请求切换电机配置档 → %s，等待读回"
            % self.cb_motor.currentText())
        QTimer.singleShot(600, self.request_config)

    def _apply_wave_config(self, config):
        rate = config.get("VFS", 0.0)
        if rate <= 0 or not self.io.is_open():
            return
        self._device_wave_fs = rate
        if self.fs != rate:
            if self.recorder.is_active():
                self._stop_record(auto=True)
            # 配置回复和波形分开排队。切换时从新采样间隔重开时间轴。
            self.io.poll()
            self.fs = self.store.fs = rate
            self.clear_data()
            self._stat_frames = 0
        if config.get("VFAST", 0.0) > rate and not self._fast_wave_requested:
            self._fast_wave_requested = self.send(CMD["vofa_fast"], 1.0)

    def _apply_device_config(self, line):
        if not line.startswith("$FOCFG"):
            return
        body = line.split(",", 1)[1] if "," in line else ""
        kv = {}
        for part in body.split(","):
            if "=" in part:
                k, v = part.split("=", 1)
                try:
                    value = float(v)
                except ValueError:
                    continue
                if math.isfinite(value):
                    kv[k.strip().upper()] = value
        if not kv:
            return
        self._device_config = kv
        self._device_config_at = time.monotonic()
        self._apply_wave_config(kv)
        if self._motor_req is None or "PROF" in kv:
            self._cfg_wait_until = 0.0
        mapping = {"CURKP": "curkp", "CURKI": "curki", "CURBW": "curbw",
                   "VELKP": "velkp", "VELKI": "velki", "POSKP": "poskp",
                   "VRR": "vel_ramp", "CRR": "cur_ramp",
                   "UV": "uv", "OV": "ov"}
        mapping.update((field, key) for key, field in CURRENT_CONFIG_FIELDS.items())
        got = 0
        for k, sk in mapping.items():
            if k in kv and sk in self.left.steppers:
                self.left.steppers[sk].set_value(kv[k])
                got += 1
        if "CLIM" in kv:
            self._cur_lim = max(0.001, kv["CLIM"])
        if "VLIM" in kv:
            self._vel_lim = max(0.001, kv["VLIM"])
        if "CLIM" in kv or "VLIM" in kv:
            self._update_target_defs()
        if kv.get("PMODE", 0) > 0.5:
            self.left.set_param_mode(1)
        elif "PMODE" in kv and kv.get("CAL", 0) > 0.5:
            self.left.set_param_mode(0)
        sync_manual_boxes = (
            kv.get("PMODE", 0) > 0.5
            or kv.get("CAL", 0) > 0.5
            or self.left.current_param_mode() == 0
        )
        if sync_manual_boxes:
            ms = self.left.motor_steppers
            if kv.get("PP", 0) >= 1:
                ms["pole_pairs"].set_value(kv["PP"])
            if kv.get("R", 0) > 0:
                ms["phase_r"].set_value(kv["R"])
            if kv.get("L", 0) > 0:
                ms["phase_l_uh"].set_value(kv["L"] * 1e6)
            if kv.get("LAM", 0) > 0:
                ms["flux_mwb"].set_value(kv["LAM"] * 1e3)
            if kv.get("VLIM", 0) > 0:
                ms["vel_lim"].set_value(kv["VLIM"])
            if kv.get("CLIM", 0) > 0:
                ms["manual_clim"].set_value(kv["CLIM"])
            if kv.get("PHASEOC", 0) > 0:
                ms["manual_phase_oc"].set_value(kv["PHASEOC"])
            if kv.get("VELKP", 0) > 0:
                ms["manual_vel_kp"].set_value(kv["VELKP"])
            if kv.get("VELKI", 0) > 0:
                ms["manual_vel_ki"].set_value(kv["VELKI"])
            if kv.get("VRR", 0) > 0:
                ms["manual_vel_ramp"].set_value(kv["VRR"])
            if kv.get("CRR", 0) > 0:
                ms["manual_cur_ramp"].set_value(kv["CRR"])
        self._refresh_nfo_controls()
        self._save_cfg_later()
        # 标定得到的电机参数 / 齿槽表状态 (只在状态栏显示)
        extra = []
        if "PMODE" in kv:
            extra.append("模式=%s" % ("手动无感" if kv["PMODE"] > 0.5 else "自动校准"))
            if self.left.current_param_mode() == 1 and kv["PMODE"] <= 0.5 and kv.get("CAL", 0) <= 0.5:
                extra.append("板端尚未写入手动参数，请点「写入手动参数到驱动器」")
        if "R" in kv:
            extra.append("R=%.2fΩ" % kv["R"])
        if "L" in kv:
            extra.append("L=%.2fmH" % (kv["L"] * 1000.0))
        if "LAM" in kv:
            extra.append("λ=%.4fWb" % kv["LAM"])
        if "J" in kv and kv["J"] > 0:
            extra.append("J=%.2ge-5" % (kv["J"] * 1e5))
        if "FRIC" in kv and kv["FRIC"] > 0:
            extra.append("摩擦=%.0fmA" % (kv["FRIC"] * 1000.0))
        if "CAL" in kv:
            extra.append("标定%s" % ("有效" if kv["CAL"] > 0.5 else "无效"))
        if "PROF" in kv:
            profile = kv["PROF"]
            if profile.is_integer() and 0 <= profile < self.cb_motor.count():
                prof = int(profile)
                name = self.cb_motor.itemText(prof)
                if self._motor_req is not None and prof != self._motor_req:
                    extra.append(f"切换未确认，固件仍为 {name}")
                    self._motor_profile = None
                else:
                    extra.append(f"固件档位 {name}")
                    self._motor_profile = prof
            else:
                self._motor_profile = None
            self._motor_req = None
            self.cb_motor.setCurrentIndex(
                self._motor_profile if self._motor_profile is not None else -1
            )
            self._update_calibration_button()
        if "COG" in kv:
            extra.append("齿槽表%s" % ("有效" if kv["COG"] > 0.5 else "无效"))
        kvk = kv.get("CURKI")
        msg = "已读取设备参数: %d 项" % got
        if kvk is not None:
            msg += " (设备Ki=%g)" % kvk
        if extra:
            msg += " | " + " ".join(extra)
        self.statusbar.flash(msg)
        if self._last_fault and (self._last_fault & PHASE_OC_ISR):
            self._show_phase_trip(kv)

    def _apply_device_status(self, line):
        if not line.startswith("$FOCSW"):
            return
        fields = {}
        body = line.split(",", 1)[1] if "," in line else ""
        for part in body.split(","):
            if "=" not in part:
                continue
            key, value = part.split("=", 1)
            fields[key.strip().upper()] = value.strip()
        try:
            status = int(fields["STATUS"], 0)
            errors = int(fields["ERRORS"], 0)
            armed = int(fields["ARM"])
            switched_on = int(fields["ON"])
            reached = int(fields["REACH"])
        except (KeyError, ValueError):
            return
        self._device_status = {
            "status": status,
            "errors": errors,
            "armed": armed,
            "on": switched_on,
            "reached": reached,
        }
        self._device_status_at = time.monotonic()

    def _show_phase_trip(self, kv):
        keys = ("OCIA", "OCIB", "OCIC", "OCLIM", "OCPROF", "OCFR", "OCVR")
        if not all(key in kv for key in keys):
            return
        ia, ib, ic, limit, profile, frame, voltage = (kv[key] for key in keys)
        name = self.cb_motor.itemText(int(profile)) or str(int(profile))
        hint = (
            f"跳闸当拍三相 {ia:.2f} / {ib:.2f} / {ic:.2f} A"
            f"（阈值 {limit:.2f} A）\n"
            f"档位 {name}，使能后第 {int(frame)} 个有效 ADC 样本\n"
            f"电阻标定电压请求 {voltage:.3f} V"
        )
        if "OCVL" in kv:
            hint += f"，电感交流幅值 {kv['OCVL']:.3f} V"
        self.lbl_fault.setToolTip(hint)

    def _update_calibration_button(self):
        confirmed = self._motor_profile is not None and self._motor_req is None
        ready = (self.io.is_open() and not self.io.link_lost and confirmed
                 and self._last_fault in (None, 0) and not self._nfo_busy())
        self.btn_calib.setEnabled(ready)
        if not confirmed:
            tip = "等待读回固件的电机档位"
        elif self._last_fault not in (None, 0):
            tip = "清除设备故障后可开始校准"
        else:
            name = self.cb_motor.itemText(self._motor_profile)
            tip = f"开始校准 {name}，电机需可自由转动"
        self.btn_calib.setToolTip(tip)

    def _start_calibration(self):
        if self.btn_calib.isEnabled() and self.send(CMD["calib"]):
            self.statusbar.flash("已按固件读回档位发送校准请求")

    def enable(self):
        if self._nfo_busy():
            return
        if self._mode in NFO_OP_MODES:
            if not self.btn_enable.isEnabled():
                return
            self._nfo_enabled = True
            self.btn_enable.setChecked(True)
            self.btn_disable.setChecked(False)
            self._show_fault()
            target_name = "电流" if self._mode == NFO_CURRENT_MODE else "速度"
            self.statusbar.flash(f"NFO 已允许启动，松开{target_name}滑条或按回车发送目标")
            return
        if self.send(CMD["enable"]):
            self._set_enable_requested(True)
            if self._mode is not None:
                # 严格按 "先设模式 -> 再使能 -> 再给目标" 启动: 使能后清零残留目标
                self._apply_target(self._mode)
                if self._target_key in ("torque", "velocity"):
                    self.send(CMD[self._target_key], 0.0)
            self.statusbar.flash("已发送使能请求")
        else:
            self.btn_enable.setChecked(self._enable_requested)

    def disable(self):
        self._nfo_enabled = False
        self._nfo_start_request = None
        self._nfo_start_until = 0.0
        if self.send(CMD["disable"]):
            self._set_enable_requested(False)
            self.statusbar.flash("已发送失能请求")
            return True
        else:
            self.btn_disable.setChecked(False)
            self._show_fault()
            return False

    def clear_fault(self):
        if not self.disable():
            return
        if self.send(CMD["clear_fault"]):
            self.statusbar.flash("已请求清除故障，等待读回")

    def _set_enable_requested(self, on):
        self._enable_requested = on
        self.btn_enable.setChecked(on)
        self.btn_disable.setChecked(not on)
        self._show_fault()

    def _clear_enable(self):
        self._enable_requested = False
        self._nfo_enabled = False
        self._nfo_start_request = None
        self._nfo_start_until = 0.0
        self.btn_enable.setChecked(False)
        self.btn_disable.setChecked(False)

    # ================= 模式/目标 =================
    def _on_mode(self, idx):
        if self._nfo_busy() or (idx in NFO_OP_MODES and self._enable_requested):
            return
        self._mode = idx
        self.send(CMD["opmode"], float(NFO_OP_MODES.get(idx, idx)))
        self._apply_target(idx)
        self._show_fault()

    def _apply_target(self, mode, *, preserve=False):
        sensorless = mode in NFO_OP_MODES
        self.cb_nfo_if.setVisible(sensorless)
        if mode == NFO_CURRENT_MODE:
            send_label, tooltip = "发送电流", "q 轴电流给定，单位 A。正负号决定转矩方向。"
        elif sensorless:
            send_label, tooltip = "发送速度", "机械转速，单位 rps。8 rps = 480 rpm。"
        else:
            send_label, tooltip = "发送", ""
        self.btn_send_target.setText(send_label)
        self.btn_send_target.setFixedWidth(self.btn_send_target.sizeHint().width() + 6)
        self.ent_target.setToolTip(tooltip)
        if mode is None:
            self._target_key = None
            self.lbl_target.setText("目标值 (请先选择模式)")
            self.sld_target.blockSignals(True)
            self.sld_target.setMinimum(0)
            self.sld_target.setMaximum(1)
            self.sld_target.setValue(0)
            self.sld_target.blockSignals(False)
            self.ent_target.setText("0")
            self.sld_target.setEnabled(False)
            self.btn_target_lim.setText("±—")
            self.btn_target_lim.setEnabled(False)
            self.ent_target.setEnabled(False)
            self.btn_send_target.setEnabled(False)
            return
        label, key, lo, hi, step = self._target_defs[NFO_OP_MODES.get(mode, mode)]
        self._target_key = key
        self._target_step = step
        self.lbl_target.setText(label)
        if key == "velocity":
            self.btn_target_lim.setText(f"±{hi:g} rps")
            self.btn_target_lim.setEnabled(True)
        elif key == "torque":
            self.btn_target_lim.setText(f"±{hi:g} A")
            self.btn_target_lim.setEnabled(True)
        else:
            self.btn_target_lim.setText(f"±{hi:g} rad")
            self.btn_target_lim.setEnabled(False)
        self.sld_target.set_scale(step, 3)
        self.sld_target.blockSignals(True)
        self.sld_target.setMinimum(int(round(lo / step)))
        self.sld_target.setMaximum(int(round(hi / step)))
        if not preserve:
            self.sld_target.setValue(0)
        self.sld_target.blockSignals(False)
        if not preserve:
            self.ent_target.setText("0")
        if self._mode in NFO_OP_MODES:
            tip = (f"当前电流滑条范围 ±{self._cur_lim:g} A（同步自驱动器「电流限制 A」）"
                   if self._mode == NFO_CURRENT_MODE else
                   f"当前速度滑条范围 ±{self._vel_lim:g} rps（同步自驱动器「速度限值rps」；"
                   "若要调高，请先失能再到「参数配置 → 速度限值rps」修改）")
        elif self._target_key == "velocity":
            tip = f"当前速度滑条范围 ±{self._vel_lim:g} rps（同步自驱动器「速度限值rps」）"
        elif self._target_key == "torque":
            tip = f"当前电流滑条范围 ±{self._cur_lim:g} A（同步自驱动器「电流限制 A」）"
        else:
            tip = ""
        self.sld_target.setToolTip(tip)
        self.sld_target.setEnabled(True)
        self.ent_target.setEnabled(True)
        self.btn_send_target.setEnabled(True)

    def _on_target_slider(self, iv):
        if self._target_key is not None:
            self.ent_target.setText(num(iv * self._target_step, 3))

    def _edit_target_limit(self):
        if self._target_key not in ("velocity", "torque"):
            return
        if self._target_key == "velocity":
            if self.io.is_open() and not self.io.link_lost and (self._enable_requested or self._nfo_busy()):
                self.statusbar.flash("请先点「失能」，再修改速度上限")
                return
            val, ok = QInputDialog.getDouble(
                self, "修改速度滑条上限",
                "速度限值 VLIM (rps，会同步写入驱动器并解锁进度条)：",
                self._vel_lim, 1.0, 500.0, 1,
            )
            if not ok:
                return
            self._vel_lim = float(val)
            self.left.motor_steppers["vel_lim"].set_value(self._vel_lim)
            self._update_target_defs()
            self._save_cfg_later()
            if self.io.is_open() and not self.io.link_lost:
                if self.send(CMD["vel_lim"], self._vel_lim):
                    self.request_config()
                    self.statusbar.flash(f"已发送速度限值 VLIM = {self._vel_lim:g} rps")
            else:
                self.statusbar.flash(f"已将速度滑条上限设为 ±{self._vel_lim:g} rps")
            return
        max_clim = 14.4
        if "PHASEOC" in self._device_config:
            max_clim = min(14.4, self._device_config["PHASEOC"] * 0.9)
        val, ok = QInputDialog.getDouble(
            self, "修改电流滑条上限",
            f"电流限制 CLIM (A，当前上限 {max_clim:g} A)：",
            min(self._cur_lim, max_clim), 0.5, max(0.5, max_clim), 2,
        )
        if not ok:
            return
        self._cur_lim = float(val)
        self.left.steppers["clim"].set_value(self._cur_lim)
        self.left.motor_steppers["manual_clim"].set_value(self._cur_lim)
        self._update_target_defs()
        self._save_cfg_later()
        if self.io.is_open() and not self.io.link_lost:
            if self.send(CMD["clim"], self._cur_lim):
                self.request_config()

    def _send_target_now(self):
        if self._target_key is None:
            return
        try:
            v = float(self.ent_target.text() or 0)
        except ValueError:
            self.statusbar.flash("请输入有效目标值")
            return
        if not math.isfinite(v):
            self.statusbar.flash("请输入有限目标值")
            return
        step = self._target_step or 1.0
        lo = self.sld_target.minimum() * step
        hi = self.sld_target.maximum() * step
        if self._mode in NFO_OP_MODES and not lo <= v <= hi:
            if self._mode == NFO_CURRENT_MODE:
                self.statusbar.flash(f"电流范围为 {lo:g} 至 {hi:g} A，请按 A 输入")
            else:
                self.statusbar.flash(
                    f"速度范围为 {lo:g} 至 {hi:g} rps，请按 rps 输入（可在失能后到「参数配置 → 速度限值rps」调大上限）"
                )
            return
        v = min(max(v, lo), hi)
        iv = int(round(v / step))
        v = iv * step
        # 同步滑条位置 (不回触发发送)
        self.sld_target.blockSignals(True)
        self.sld_target.setValue(iv)
        self.sld_target.blockSignals(False)
        self.ent_target.setText(num(v, 3))
        self._send_target_value(v)

    def _send_target_value(self, value):
        if self._mode in NFO_OP_MODES:
            if self._last_fault not in (None, 0):
                self.statusbar.flash("驱动器有未清除故障，请先点击工具栏「清除故障」")
                return
            if not self._nfo_enabled:
                self.statusbar.flash("请先使能 NFO 无感模式")
                return
            if self._nfo_stage == 0 and not self._nfo_start_request and not self._nfo_start_until:
                if value == 0.0:
                    if self._mode == NFO_CURRENT_MODE:
                        self.statusbar.flash("请输入非零的目标电流 (A)")
                    else:
                        self.statusbar.flash("请输入非零的目标速度，例如 8 rps")
                else:
                    self._start_nfo(value)
                return
            if self._nfo_stage != 4:
                return
            if not self._nfo_target_valid(value):
                if self._mode == NFO_CURRENT_MODE:
                    self.statusbar.flash("目标电流超出设备限流范围")
                else:
                    self.statusbar.flash("目标速度超出无感运行范围，停机请点失能")
                return
        elif self._nfo_busy():
            return
        self.send(CMD.get(self._target_key, CMD["velocity"]), value)

    def _on_target_jump(self, iv):
        self._on_target_slider(iv)
        self._send_target_now()

    # ================= 显示控制 =================
    def clear_data(self):
        self.store.clear()
        self.plot_top.update()
        self.plot_main.update()
        self.overview.set_window(self.plot_main.t_left(), self.plot_main.t_span)

    def toggle_freeze(self):
        self._frozen = self.btn_freeze.isChecked()
        self.btn_freeze.setText("开启" if self._frozen else "关闭")
        self.btn_freeze.setStyleSheet(
            "QPushButton{background:%s;border:1px solid %s;color:#fff;border-radius:6px;}" %
            (theme.ACCENT_D, theme.ACCENT) if self._frozen else "")
        self.plot_top.set_frozen(self._frozen)
        self.plot_main.set_frozen(self._frozen)

    def autoscale_all(self):
        self.plot_top.autoscale()
        self.plot_main.autoscale()

    # ================= 波形记录 =================
    def toggle_record(self):
        if self.recorder.is_active():
            self._stop_record()
        else:
            self._start_record()

    def _start_record(self):
        self.recorder.start(self.fs)
        self.btn_record.setChecked(True)
        self.btn_record.setText("■ 录制中 0.0s (0点)")
        self.btn_record.setStyleSheet(
            "QPushButton{background:#7f2d2d;border:1px solid #b33a3a;"
            "color:#ffdede;border-radius:6px;}")

    def _stop_record(self, auto=False, notify=True):
        was = self.recorder.is_active()
        self.recorder.stop()
        self.btn_record.setChecked(False)
        self.btn_record.setText("● 记录波形")
        self.btn_record.setStyleSheet("")
        if not was:
            return None
        if self.recorder.count == 0:
            if notify:
                self.statusbar.flash("没有录到数据")
            return None
        return self._save_record(auto=auto, notify=notify)

    def _save_record(self, auto=False, notify=True):
        path = os.path.join(default_dir(), make_filename())
        try:
            write_csv(self.recorder, path, self._record_meta())
        except Exception as e:
            if notify:
                QMessageBox.critical(self, "保存失败", str(e))
            return None
        if notify:
            self.statusbar.flash("已保存: %s" % path)
        return path

    def _record_meta(self):
        vals = self.store.latest_values()

        def rd(name):
            i = index_of(name)
            if i is None or i >= len(vals) or vals[i] is None:
                return "-"
            return num(vals[i], 4)

        fault = self._last_fault

        def parameter_value(key):
            stepper = self.left.steppers.get(key)
            return "-" if stepper is None else stepper.value()

        port = "demo" if self.demo else (self.left.current_port() or "-")
        if self._mode is None:
            mode = "未选择"
        elif 0 <= self._mode < len(MODE_NAMES):
            mode = MODE_NAMES[self._mode]
        else:
            mode = str(self._mode)
        return {
            "生成": time.strftime("%Y-%m-%d %H:%M:%S"),
            "端口": port,
            "采样率": "%g Hz" % self.recorder.fs,
            "平均接收率": "%.1f Hz" % self.recorder.received_rate(),
            "样本数": "%d" % self.recorder.count,
            "时长": "%.3f s" % self.recorder.sample_duration(),
            "录制时长": "%.3f s" % self.recorder.duration(),
            "运行模式": mode,
            "故障": "未知" if fault is None else "/".join(fault_texts(fault)),
            "读数": "Iq=%s Iq_set=%s vel=%s vel_set=%s Vbus=%s" %
                    (rd("Iq"), rd("Iq_set"), rd("vel"), rd("vel_set"), rd("Vbus")),
            "参数": ("电流Kp=%s 电流Ki=%s 电流BW=%s "
                     "速度Kp=%s 速度Ki=%s 位置Kp=%s") % (
                parameter_value("curkp"), parameter_value("curki"),
                parameter_value("curbw"), parameter_value("velkp"),
                parameter_value("velki"), parameter_value("poskp"),
            ),
            **({"测试流程": self._record_context}
               if getattr(self, "_record_context", None) else {}),
        }

    def _on_vis_changed(self):
        self._sync_plots()
        self._save_cfg_later()

    def _on_overview_view(self, left, span):
        self.plot_main.set_view(left, span)
        self.overview.set_window(self.plot_main.t_left(), self.plot_main.t_span, force=True)

    def _reset_view(self):
        self.plot_top.reset_view()
        self.plot_main.reset_view()
        self.overview.set_window(self.plot_main.t_left(), self.plot_main.t_span, force=True)

    def _sync_plots(self):
        shown = self.model.shown_channels()
        self.plot_top.set_channels(list(self.model.TOP_CHANNELS))
        self.plot_main.set_channels(shown)
        self.overview.set_channels(shown)

    def open_settings(self):
        dlg = ChannelDialog(self.model, self.max_span, self.cache_span, self.fs, self)
        if self._device_wave_fs is not None:
            dlg.ent_fs.setReadOnly(True)
            dlg.ent_fs.setToolTip("采样率由已连接的固件回报")
        if dlg.exec():
            self._sync_plots()
            self.right.refresh_names()
            span, cache, fs = dlg.result_values()
            if span and span > 0:
                self.max_span = span
                self.store.max_span = span
                self.plot_top.max_span = span
                self.plot_main.max_span = span
            if cache and cache > 0:
                self.cache_span = cache
                self.store.cache_span = cache
                self.store.trim()
                self.overview.update()
            if self._device_wave_fs is None and fs and math.isfinite(fs) and fs > 0:
                self.fs = fs
                self.store.fs = fs
                if not self._replaying:
                    self._live_fs = fs
            self._save_cfg_later()

    # ================= 分析窗口 =================
    def open_spectrum(self):
        try:
            from .dialogs import SpectrumDialog
        except Exception as e:
            QMessageBox.critical(self, "频谱不可用", str(e))
            return
        d = getattr(self, "_spec_dlg", None)
        if d is not None:
            d.show()
            d.raise_()
            d.activateWindow()
            return
        self._spec_dlg = SpectrumDialog(self.store, self.model, self)
        self._spec_dlg.show()

    def open_vector(self):
        try:
            from .dialogs import VectorDialog
        except Exception as e:
            QMessageBox.critical(self, "矢量图不可用", str(e))
            return
        d = getattr(self, "_vec_dlg", None)
        if d is not None:
            d.show()
            d.raise_()
            d.activateWindow()
            return
        self._vec_dlg = VectorDialog(self.store, self.model, self)
        self._vec_dlg.show()

    def open_replay(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "打开波形记录", default_dir(), "CSV (*.csv);;所有文件 (*)")
        if not path:
            return
        try:
            from .analysis import load_csv
            fs, names, arr = load_csv(path)
        except Exception as e:
            QMessageBox.critical(self, "载入失败", str(e))
            return
        self.disconnect()
        self.demo = False
        self._replaying = True
        self.store.clear()
        for row in arr:
            self.store.append(self._with_derived_channels(row[1:1 + NCH]))
        if fs and fs > 0:
            self.fs = fs
            self.store.fs = fs
        dur = self.store.total / self.fs if self.fs > 0 else 0.0
        self.store.max_span = max(self.store.max_span, dur)
        self.store.cache_span = max(self.store.cache_span, dur)
        for p in (self.plot_top, self.plot_main):
            p.max_span = max(p.max_span, dur)
            p.t_span = min(max(dur, 0.1), p.max_span)
            p.follow = False
            p.t_right = dur
            p._auto_pending = True
        self._sync_plots()
        self.autoscale_all()
        self.statusbar.flash("已载入记录: %d 点 / %.2fs" % (self.store.total, dur))

    # ================= 主循环 =================
    def _tick(self):
        try:
            self._tick_impl()
        except Exception:
            import traceback
            traceback.print_exc()

    def _with_derived_channels(self, vals):
        """补齐上位机派生通道（旧 53 通道固件或旧录波自动算出 NFO+PLL 机械转速）."""
        if _NFO_VEL_IDX is None or _NFO_PHASE_VEL_IDX is None:
            return vals
        if len(vals) > _NFO_VEL_IDX and math.isfinite(vals[_NFO_VEL_IDX]):
            return vals
        if len(vals) <= _NFO_VEL_IDX:
            out = list(vals) + [math.nan] * (_NFO_VEL_IDX + 1 - len(vals))
        else:
            out = list(vals)
        pp = self._device_config.get("PP") or self.left.motor_steppers["pole_pairs"].value()
        raw = out[_NFO_PHASE_VEL_IDX] if _NFO_PHASE_VEL_IDX < len(out) else math.nan
        if pp and pp > 0 and math.isfinite(raw):
            out[_NFO_VEL_IDX] = raw / (math.tau * float(pp))
        else:
            out[_NFO_VEL_IDX] = math.nan
        return out

    def _tick_impl(self):
        if self.io.link_lost and self.io.is_open():
            self.io.close()
            self._set_conn_ui(False)
            self.title.set_connected(False, "已断开 · 可重连")
            self.statusbar.flash("串口通信中断，已停止发送心跳")
        for line in self.io.poll_config():
            self._apply_device_config(line)
        for line in self.io.poll_status():
            self._apply_device_status(line)
        if self._cfg_wait_until and time.monotonic() > self._cfg_wait_until:
            self._cfg_wait_until = 0.0
            if self._motor_req is not None:
                self._motor_req = None
                self._motor_profile = None
                self.cb_motor.setCurrentIndex(-1)
                self._update_calibration_button()
            self.statusbar.flash("未收到设备参数回应 (固件可能未烧录带读取命令的版本)")
        frames = [self._with_derived_channels(vals) for vals in self._collect()]
        # 录制独立于“曲线冻结”: 冻结只停绘图, 不影响记录
        if self.recorder.is_active():
            for vals in frames:
                self.recorder.append(vals)
        if not self._frozen:
            for vals in frames:
                self.store.append(vals)
        if frames:
            self._last_waveform_at = time.monotonic()
            self._update_fault(frames[-1])
            self._update_nfo_feedback(frames[-1])
            self.plot_top.update()
            self.plot_main.update()
        if self.recorder.is_active() and self.recorder.duration() >= self.record_max_sec:
            self._stop_record(auto=True)
        self._progress_nfo_start()
        self.overview.set_window(self.plot_main.t_left(), self.plot_main.t_span)

        vals = self.store.latest_values()
        self.right.update_values(vals)

        now = time.time()
        if now - self._stat_t >= 0.5:
            fps = (self.store.total - self._stat_frames) / (now - self._stat_t)
            self._stat_frames = self.store.total
            self._stat_t = now
            st = self.io.stats()
            self.statusbar.set_io(st["tx"], st["rx"])
            self.statusbar.set_stats(self.fs, fps, st["dropped"])
            if self.recorder.is_active():
                self.btn_record.setText("■ 录制中 %.1fs (%d点)" %
                                        (self.recorder.duration(), self.recorder.count))

    def _collect(self):
        if self.demo:
            out = []
            dt = 1.0 / self.fs
            n = max(1, int(self.fs * 0.033))
            for _ in range(n):
                t = self._demo_t
                self._demo_t += dt
                ia = 3.0 * math.sin(2 * math.pi * 8 * t)
                ib = 3.0 * math.sin(2 * math.pi * 8 * t - 2.094)
                ic = 3.0 * math.sin(2 * math.pi * 8 * t + 2.094)
                vel = 2.0 + 0.2 * math.sin(2 * math.pi * 0.5 * t)
                out.append((
                    ia, ib, ic,
                    0.15 * math.sin(2 * math.pi * 1.0 * t),      # Id
                    3.0 * math.cos(2 * math.pi * 1.0 * t),       # Iq
                    3.0,                                          # Iq_set
                    2.0,                                          # vel_set
                    vel,                                          # vel
                    0.06 * math.cos(2 * math.pi * 1.0 * t),      # torque
                    23.8,                                         # Vbus
                    12.0 * math.cos(2 * math.pi * 8 * t),        # Vmag
                    0.0,                                          # sat
                    0.2, 11.9,                                    # Vd, Vq
                    (t * 2 * math.pi) % (2 * math.pi),            # phase
                    2 * math.pi * 8,                              # phase_vel
                    0.02 * math.sin(2 * math.pi * 8 * t),         # isum
                    ia, ib, ic,                                   # Va,Vb,Vc
                    0.0,                                          # fault
                    3.2,                                          # Ibus
                ))
            self.io.frames += len(out)
            return out
        if not self.io.is_open():
            return []
        return self.io.poll()

    def _update_fault(self, vals):
        fi = self._fault_idx
        if fi is None or fi >= len(vals):
            return
        raw = vals[fi]
        if raw is None or not math.isfinite(raw) or raw < 0 or int(raw) != raw:
            return
        code = int(raw)
        if code == self._last_fault:
            return
        cleared = code == 0 and self._last_fault not in (None, 0)
        self._last_fault = code
        self.lbl_fault.setToolTip("")
        if code:
            self._clear_enable()
        self._show_fault()
        if (code & PHASE_OC_ISR) and self.io.is_open():
            self.request_config()
        if cleared:
            self.statusbar.flash("设备已清除故障")

    def _show_fault(self):
        code = self._last_fault
        active = code not in (None, 0)
        connected = self.io.is_open()
        can_enable = connected and not active and not self._nfo_busy()
        if self._mode in NFO_OP_MODES:
            can_enable = can_enable and not self.demo and self._nfo_stage == 0
        self.btn_enable.setEnabled(can_enable)
        self.btn_clear_fault.setEnabled(connected and active)
        self._update_calibration_button()
        self._refresh_nfo_controls()
        if code is None:
            self.lbl_fault.setText("—")
        elif code == 0:
            self.lbl_fault.setText("无故障")
        else:
            # 多故障并发: 展开成文本, 用 / 连接 (如 "母线过压/母线欠压")
            self.lbl_fault.setText("/".join(fault_texts(code)))
        if active:
            chip = ("color:%s;background:#fdecea;border:1px solid #f0b4ae;"
                    "border-radius:10px;padding:2px 9px;font-weight:600;" % theme.RED)
        elif code == 0:
            chip = ("color:%s;background:#eaf6ee;border:1px solid #c9e6d3;"
                    "border-radius:10px;padding:2px 9px;font-weight:600;" % theme.GREEN)
        else:
            chip = ("color:%s;background:transparent;border:1px solid transparent;"
                    "border-radius:10px;padding:2px 9px;font-weight:600;" % theme.FG_DIM)
        self.lbl_fault.setStyleSheet(chip)
        # 状态灯 (故障码来自固件解析, 位掩码用 & 判断)
        w = self.left.status_widgets
        self._set_dot(w["enabled"],
                      theme.GREEN if self._enable_requested or self._nfo_stage in NFO_STAGES
                      else theme.FG_FAINT)
        self._set_dot(w["ok"], theme.GREEN if code == 0 else theme.FG_FAINT)
        for key, _name, kind in STATUS_ITEMS:
            if isinstance(kind, int):
                self._set_dot(w[key], theme.RED if (code and (code & kind)) else theme.FG_FAINT)

    @staticmethod
    def _set_dot(lb, color):
        lb.setStyleSheet("background:%s;border-radius:5px;" % color)

    # ================= 配置 =================
    def _load_cfg(self):
        try:
            with open(CFG_PATH, "r", encoding="utf-8") as f:
                return json.load(f)
        except Exception:
            return {}

    def _save_cfg_later(self):
        if hasattr(self, "_save_job") and self._save_job:
            self._save_job.stop()
        self._save_job = QTimer(self)
        self._save_job.setSingleShot(True)
        self._save_job.timeout.connect(self.save_cfg)
        self._save_job.start(800)

    def save_cfg(self):
        g = self.geometry()
        if self._is_max and self._normal_geo is not None:
            g = self._normal_geo
        cfg = {
            "window": [g.x(), g.y(), g.width(), g.height()],
            "max_span": self.max_span,
            "cache_span": self.cache_span,
            "fs": self._live_fs,
            "cur_limit": self._cur_lim,
            "vel_limit": self._vel_lim,
            "param_mode": self.left.current_param_mode(),
            "active_preset": self._active_preset,
            "motor_presets": self._motor_presets,
            "record_max_sec": self.record_max_sec,
            "split": self.split.sizes(),
            "channels": self.model.to_cfg(),
            "steppers": self.left.stepper_cfg(),
            "view": {
                "top": {"t_span": self.plot_top.t_span,
                        "y": [self.plot_top.y_min, self.plot_top.y_max]},
                "main": {"t_span": self.plot_main.t_span,
                         "y": [self.plot_main.y_min, self.plot_main.y_max]},
            },
        }
        try:
            with open(CFG_PATH, "w", encoding="utf-8") as f:
                json.dump(cfg, f, ensure_ascii=False, indent=1)
        except Exception:
            pass

    def _apply_saved_view(self):
        """沿用上次保存的 X 轴缩放(显示时长)与 Y 轴缩放, 启动即生效."""
        v = self.cfg.get("view") or {}
        for key, plot in (("top", self.plot_top), ("main", self.plot_main)):
            d = v.get(key)
            if not isinstance(d, dict):
                continue
            try:
                ts = float(d.get("t_span"))
                if ts > 0:
                    plot.t_span = min(ts, plot.max_span)
            except (TypeError, ValueError):
                pass
            y = d.get("y")
            if isinstance(y, list) and len(y) == 2:
                try:
                    y0, y1 = float(y[0]), float(y[1])
                    if y1 > y0:
                        plot.y_min, plot.y_max = y0, y1
                except (TypeError, ValueError):
                    pass
            plot.follow = True
            plot._auto_pending = False
            plot.update()

    def _restore_geometry(self):
        w = self.cfg.get("window")
        if isinstance(w, list) and len(w) == 4:
            try:
                self.setGeometry(int(w[0]), int(w[1]), int(w[2]), int(w[3]))
                self._clamp_to_screen()
                return
            except Exception:
                pass
        self.resize(1360, 840)
        self._clamp_to_screen()

    def _clamp_to_screen(self):
        """把窗口限制在当前屏幕的工作区内 (不超出任务栏)."""
        g = self.geometry()
        scr = QGuiApplication.screenAt(g.center()) or QGuiApplication.primaryScreen()
        if scr is None:
            return
        a = scr.availableGeometry()
        w = min(g.width(), a.width())
        h = min(g.height(), a.height())
        x = min(max(g.x(), a.x()), a.x() + a.width() - w)
        y = min(max(g.y(), a.y()), a.y() + a.height() - h)
        if (x, y, w, h) != (g.x(), g.y(), g.width(), g.height()):
            self.setGeometry(x, y, w, h)

    # ================= 无边框缩放 =================
    def _toggle_max(self):
        if self._is_max:
            self.restore_from_max()
        else:
            self._normal_geo = self.geometry()
            self._is_max = True
            scr = self.screen()
            if scr is not None:
                self.setGeometry(scr.availableGeometry())   # 工作区, 不含任务栏
            self._outer.setContentsMargins(0, 0, 0, 0)
            self._set_root_max(True)

    def restore_from_max(self):
        if not self._is_max:
            return
        self._is_max = False
        self._outer.setContentsMargins(EDGE, EDGE, EDGE, EDGE)
        self._set_root_max(False)
        if self._normal_geo is not None:
            self.setGeometry(self._normal_geo)
        self._clamp_to_screen()

    def _set_root_max(self, on):
        """最大化时去掉外框圆角与描边, 还原时恢复 (走 QSS 属性选择器)."""
        self._root.setProperty("max", "1" if on else "0")
        self._root.style().unpolish(self._root)
        self._root.style().polish(self._root)

    def _edge_at(self, pos):
        r = self.rect()
        e = EDGE + 3
        left = pos.x() <= e
        right = pos.x() >= r.width() - e
        top = pos.y() <= e
        bottom = pos.y() >= r.height() - e
        return (left, right, top, bottom)

    def mousePressEvent(self, ev):
        if ev.button() == Qt.LeftButton:
            edges = self._edge_at(ev.position().toPoint())
            if any(edges):
                self._resize_edge = edges
                self._resize_geo = (ev.globalPosition().toPoint(), self.geometry())

    def mouseMoveEvent(self, ev):
        if self._resize_edge and self._resize_geo:
            start, geo = self._resize_geo
            dp = ev.globalPosition().toPoint() - start
            left, right, top, bottom = self._resize_edge
            x, y, w, h = geo.x(), geo.y(), geo.width(), geo.height()
            if left:
                x += dp.x(); w -= dp.x()
            if right:
                w += dp.x()
            if top:
                y += dp.y(); h -= dp.y()
            if bottom:
                h += dp.y()
            if w >= self.minimumWidth() and h >= self.minimumHeight():
                self.setGeometry(x, y, w, h)
            return
        c = Qt.ArrowCursor
        l, r, t, b = self._edge_at(ev.position().toPoint())
        if (l and t) or (r and b):
            c = Qt.SizeFDiagCursor
        elif (r and t) or (l and b):
            c = Qt.SizeBDiagCursor
        elif l or r:
            c = Qt.SizeHorCursor
        elif t or b:
            c = Qt.SizeVerCursor
        self.setCursor(c)

    def mouseReleaseEvent(self, ev):
        self._resize_edge = None
        self._resize_geo = None

    def closeEvent(self, ev):
        if self.recorder.is_active():
            self._stop_record(auto=True, notify=False)
        self.save_cfg()
        self.disconnect()
        super().closeEvent(ev)
