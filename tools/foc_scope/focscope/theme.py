# -*- coding: utf-8 -*-
"""浅色主题: 调色板 + 全局 QSS.

设计约定:
- 底色一律浅灰 (#eef1f5), 内容一律白色卡片, 靠 1px 描边 + 极淡投影分层;
- 强调色只用在「当前选中 / 主操作」上, 其余保持中性灰;
- 控件统一 6~8px 圆角, 同一类控件的 hover / pressed / disabled 语义一致.
"""

BG        = "#eef1f5"
PANEL     = "#ffffff"
PANEL2    = "#f5f7fa"
CARD      = "#ffffff"
BORDER    = "#dfe3e9"
BORDER_LT = "#c3cad4"
FG        = "#1f2328"
FG_DIM    = "#5b6470"
FG_FAINT  = "#9aa3ae"
ACCENT    = "#1a73e8"
ACCENT_D  = "#1558b0"
ACCENT_BG = "#e8f0fd"
ACCENT_BD = "#cfe0fb"
GREEN     = "#1a9d4b"
RED       = "#d93025"
AMBER     = "#e37400"
HOVER     = "#f1f4f9"
PRESSED   = "#e5e9ef"
TITLEBAR  = "#ffffff"
PLOT_BG   = "#ffffff"
PLOT_GRID = "#edf0f4"
PLOT_AXIS = "#c3cad4"

# 卡片投影 (r, g, b, a): 越靠上的层越淡, 只用来拉开层次, 不抢内容
SHADOW     = (31, 35, 40, 26)
SHADOW_LT  = (31, 35, 40, 18)

CURVE = ["#0072bd", "#d95319", "#edb120", "#7e2f8e", "#77ac30", "#4dbeee",
         "#a2142f", "#e377c2", "#17becf", "#8c564b", "#2ca02c", "#ff7f0e",
         "#1f77b4", "#9467bd", "#bcbd22", "#7f7f7f", "#c00000", "#00a0a0",
         "#b8860b", "#6a5acd", "#2e8b57", "#cd5c5c"]

FONT = "Microsoft YaHei UI"
MONO = "Consolas"

QSS = """
* {
    font-family: "Microsoft YaHei UI", "Segoe UI", sans-serif;
    font-size: 12px;
    color: #1f2328;
    outline: none;
}
QWidget { background: transparent; }
QLabel { background: transparent; }

/* ---------- 窗口骨架 ---------- */
QWidget#MainWindow { background: #eef1f5; }
QFrame#Root { background: #eef1f5; border: 1px solid #dfe3e9; border-radius: 10px; }
QFrame#Root[max="1"] { border: none; border-radius: 0; }
QFrame#Card {
    background: #ffffff;
    border: 1px solid #e3e7ed;
    border-radius: 10px;
}
QLabel#CardTitle {
    color: #1f2328; font-size: 13px; font-weight: 600;
    background: transparent; padding-bottom: 1px;
}
QLabel#Dim { color: #5b6470; background: transparent; }
QLabel#Accent { color: #1a73e8; background: transparent; }
QLabel#Hint { color: #9aa3ae; background: transparent; }

/* ---------- 标题栏 ---------- */
QFrame#TitleBar { background: #ffffff; border: none; border-bottom: 1px solid #e3e7ed; }
QLabel#TitleText { color: #1f2328; font-size: 13px; font-weight: 600; background: transparent; }
QToolButton#TitleBtn {
    background: transparent; border: 1px solid transparent; border-radius: 6px;
    color: #5b6470; padding: 2px 6px;
}
QToolButton#TitleBtn:hover { background: #f1f4f9; color: #1f2328; }
QToolButton#TitleBtn:pressed { background: #e5e9ef; }
QToolButton#WinBtn {
    background: transparent; border: none; border-radius: 6px; color: #5b6470;
}
QToolButton#WinBtn:hover { background: #f1f4f9; color: #1f2328; }
QToolButton#WinClose { background: transparent; border: none; border-radius: 6px; color: #5b6470; }
QToolButton#WinClose:hover { background: #e81123; color: #ffffff; }
QLabel#ConnPill {
    color: #5b6470; background: #f1f4f9;
    border: 1px solid #e3e7ed; border-radius: 10px;
    padding: 2px 10px;
}
QLabel#ConnPill[on="1"] { color: #1a9d4b; background: #eaf6ee; border-color: #c9e6d3; }

/* ---------- 工具栏 (整条白卡片) ---------- */
QFrame#Toolbar { background: #ffffff; border: 1px solid #e3e7ed; border-radius: 10px; }
QFrame#Toolbar QLabel { color: #5b6470; background: transparent; }
QFrame#Seg {
    background: #eef1f5; border: 1px solid #e3e7ed; border-radius: 8px;
}
QPushButton#SegItem {
    background: transparent; border: 1px solid transparent; border-radius: 6px;
    color: #5b6470; padding: 3px 10px; min-height: 22px;
}
QPushButton#SegItem:hover { color: #1f2328; background: #e5e9ef; }
QPushButton#SegItem:checked {
    background: #ffffff; border: 1px solid #cfe0fb; color: #1a73e8; font-weight: 600;
}
QPushButton#SegItem:checked:hover { background: #ffffff; }
QPushButton#SegItem:disabled { color: #a9b0ba; }

/* ---------- 窗口最左侧导航条 (波形控制 / 参数配置) ---------- */
QFrame#Rail { background: #ffffff; border: 1px solid #e3e7ed; border-radius: 10px; }
QToolButton#RailItem {
    background: transparent; border: 1px solid transparent; border-radius: 8px;
    color: #5b6470; font-size: 11px; padding: 4px 2px;
}
QToolButton#RailItem:hover { background: #f1f4f9; color: #1f2328; }
QToolButton#RailItem:checked {
    background: #e8f0fd; border: 1px solid #cfe0fb; color: #1a73e8; font-weight: 600;
}
QToolButton#RailItem:checked:hover { background: #e8f0fd; }

/* ---------- 按钮 ---------- */
QPushButton {
    background: #ffffff;
    border: 1px solid #d3d9e1;
    border-radius: 7px;
    padding: 4px 12px;
    min-height: 22px;
}
QPushButton:hover { background: #f3f6fa; border-color: #b6bfca; }
QPushButton:pressed { background: #e8ecf2; }
QPushButton:disabled { color: #a9b0ba; background: #f5f7fa; border-color: #e6e9ee; }
QPushButton#Accent { background: #1a73e8; border-color: #1a73e8; color: #ffffff; }
QPushButton#Accent:hover { background: #2b80ef; border-color: #2b80ef; }
QPushButton#Accent:pressed { background: #1558b0; border-color: #1558b0; }
QPushButton#Accent:disabled { color: #ffffff; background: #a9c4ec; border-color: #a9c4ec; }
QPushButton#Danger { background: #fdecea; border-color: #f0b4ae; color: #b3261e; }
QPushButton#Danger:hover { background: #f9d9d6; border-color: #ea9d95; }
QPushButton#Toggle { background: #ffffff; border: 1px solid #d3d9e1; color: #1f2328; }
QPushButton#Toggle:hover { background: #f3f6fa; border-color: #b6bfca; }
QPushButton#Toggle:checked {
    background: #e8f0fd; border: 1px solid #cfe0fb; color: #1a73e8; font-weight: 600;
}
QPushButton#Toggle:checked:hover { background: #dce8fc; }
QPushButton#Flat { background: transparent; border: none; padding: 2px 6px; min-height: 20px; }
QPushButton#Flat:hover { background: #eceff4; border-radius: 6px; }
QPushButton#Flat:pressed { background: #e0e4ea; }

QToolButton {
    background: transparent; border: none; border-radius: 6px; padding: 4px;
    color: #5b6470;
}
QToolButton:hover { background: #f1f4f9; }
QToolButton:pressed { background: #e5e9ef; }
QToolButton#SendBtn {
    background: #ffffff; border: 1px solid #d3d9e1; border-radius: 7px;
    color: #1a73e8; padding: 2px 8px;
}
QToolButton#SendBtn:hover { background: #f3f6fa; border-color: #b6bfca; }
QToolButton#SendBtn:pressed { background: #e8ecf2; }
QToolButton#SendBtn:disabled { color: #a9b0ba; background: #f5f7fa; border-color: #e6e9ee; }

/* ---------- 输入类 ---------- */
QComboBox, QLineEdit, QDoubleSpinBox, QSpinBox {
    background: #ffffff;
    border: 1px solid #d3d9e1;
    border-radius: 7px;
    padding: 3px 8px;
    min-height: 22px;
    selection-background-color: #1a73e8;
    selection-color: #ffffff;
}
QComboBox:hover, QLineEdit:hover, QDoubleSpinBox:hover, QSpinBox:hover { border-color: #b6bfca; }
QComboBox:focus, QLineEdit:focus, QDoubleSpinBox:focus, QSpinBox:focus { border-color: #1a73e8; }
QComboBox:disabled, QLineEdit:disabled { background: #f5f7fa; color: #a9b0ba; }
QComboBox::drop-down { border: none; width: 20px; }
QComboBox::down-arrow {
    image: none; width: 0; height: 0;
    border-left: 4px solid transparent; border-right: 4px solid transparent;
    border-top: 5px solid #5b6470; margin-right: 6px;
}
QComboBox QAbstractItemView {
    background: #ffffff; border: 1px solid #dfe3e9; border-radius: 8px;
    selection-background-color: #e8f0fd; selection-color: #1a73e8;
    padding: 4px; outline: none;
}

QCheckBox { background: transparent; spacing: 6px; }
QCheckBox::indicator {
    width: 15px; height: 15px; border-radius: 4px;
    border: 1px solid #b3bac4; background: #ffffff;
}
QCheckBox::indicator:hover { border-color: #1a73e8; }
QCheckBox::indicator:checked { background: #1a73e8; border-color: #1a73e8; }
QCheckBox::indicator:disabled { background: #f1f4f9; border-color: #d3d9e1; }

QSlider::groove:horizontal { height: 6px; background: #dfe3e8; border-radius: 3px; }
QSlider::sub-page:horizontal { background: #1a73e8; border-radius: 3px; }
QSlider::handle:horizontal {
    width: 14px; height: 14px; margin: -5px 0; border-radius: 7px;
    background: #ffffff; border: 2px solid #1a73e8;
}
QSlider::handle:horizontal:hover { border-color: #1558b0; }

/* ---------- 滚动条 / 分隔条 ---------- */
QScrollArea { border: none; background: transparent; }
QScrollBar:vertical { background: transparent; width: 9px; margin: 2px 0; }
QScrollBar::handle:vertical { background: #d3d9e1; border-radius: 4px; min-height: 30px; }
QScrollBar::handle:vertical:hover { background: #b6bfca; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical { background: transparent; }
QScrollBar:horizontal { background: transparent; height: 9px; margin: 0 2px; }
QScrollBar::handle:horizontal { background: #d3d9e1; border-radius: 4px; min-width: 30px; }
QScrollBar::handle:horizontal:hover { background: #b6bfca; }
QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal { width: 0; }
QScrollBar::add-page:horizontal, QScrollBar::sub-page:horizontal { background: transparent; }

QSplitter::handle { background: transparent; }
QSplitter::handle:vertical { height: 8px; }
QSplitter::handle:hover { background: #cfe0fb; }

/* ---------- 对话框 / 表格 / 提示 ---------- */
QDialog { background: #eef1f5; }
QHeaderView::section {
    background: #f5f7fa; color: #5b6470; border: none;
    border-bottom: 1px solid #e3e7ed; padding: 5px 4px;
}
QTableWidget {
    background: #ffffff; border: 1px solid #e3e7ed; border-radius: 8px;
    gridline-color: #eef1f5;
}
QTableWidget::item:selected { background: #e8f0fd; color: #1a73e8; }

QToolTip {
    background: #ffffff; color: #1f2328;
    border: 1px solid #c3cad4; border-radius: 6px; padding: 5px 7px;
}

/* ---------- 右侧数据面板: 灰白底 + 毛玻璃分组卡片 ---------- */
QWidget#DataPanel {
    background: #f2f4f7;
    border: 1px solid #e3e7ed;
    border-radius: 10px;
}
QWidget#GroupBlock {
    background: #D8FFFFFF;
    border: 1px solid #FFFFFFFF;
    border-radius: 10px;
}
QWidget#GroupBlock:hover {
    background: #F2FFFFFF;
    border: 1px solid #FFFFFFFF;
}

/* ---------- 状态栏 ---------- */
QFrame#StatusBar { background: #ffffff; border: none; border-top: 1px solid #e3e7ed; }
QFrame#StatusBar QLabel { color: #5b6470; background: transparent; }
QFrame#StatusSep { background: #dfe3e9; border: none; }
"""


def apply(app):
    """应用全局样式与字体."""
    from PySide6.QtGui import QFont
    app.setStyle("Fusion")
    app.setFont(QFont(FONT, 9))
    app.setStyleSheet(QSS)


def shadow(widget, strong=False):
    """给卡片类容器加一层极淡投影, 用来和底色拉开层次."""
    from PySide6.QtGui import QColor
    from PySide6.QtWidgets import QGraphicsDropShadowEffect
    r, g, b, a = SHADOW if strong else SHADOW_LT
    eff = QGraphicsDropShadowEffect(widget)
    eff.setBlurRadius(16 if strong else 12)
    eff.setOffset(0, 2)
    eff.setColor(QColor(r, g, b, a))
    widget.setGraphicsEffect(eff)
    return eff
