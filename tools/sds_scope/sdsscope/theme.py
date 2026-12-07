# -*- coding: utf-8 -*-
"""示波器上位机主题: 复用 FOC 上位机的浅色主题, 只补自己的控件样式."""

from focscope.theme import *  # noqa: F401,F403
from focscope import theme as _base

QSS = _base.QSS + """

QPushButton#Primary {
    background: #1a73e8;
    color: #ffffff;
    border: 1px solid #1558b0;
    border-radius: 7px;
    padding: 5px 14px;
    font-weight: 600;
}
QPushButton#Primary:hover { background: #2479e0; }
QPushButton#Primary:pressed { background: #1558b0; }

QPlainTextEdit#LogView {
    background: #fbfcfe;
    border: 1px solid #e3e7ed;
    border-radius: 7px;
    font-family: Consolas, 'Courier New', monospace;
    font-size: 9px;
    padding: 5px;
}
QLabel#ScreenPreview {
    background: #fbfcfe;
    border: 1px solid #e3e7ed;
    border-radius: 7px;
    color: #9aa3ae;
}
QWidget#WaveCanvas { background: #ffffff; }
"""


def apply(app):
    """应用主题; 先显式注册中文字体, 避免部分环境下显示成方框."""
    from pathlib import Path
    from PySide6.QtGui import QFontDatabase

    font = Path("C:/Windows/Fonts/msyh.ttc")
    if font.exists():
        QFontDatabase.addApplicationFont(str(font))
    _base.apply(app)
    app.setStyleSheet(QSS)
