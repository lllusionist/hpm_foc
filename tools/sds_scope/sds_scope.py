# -*- coding: utf-8 -*-
"""SDS800XHD 系列示波器独立上位机.

用法:
    python sds_scope.py                     # 连接默认 IP 169.254.134.73:5025
    python sds_scope.py --host 10.0.0.2     # 指定示波器 IP
    python sds_scope.py --demo              # 无硬件演示模式
"""

from __future__ import annotations

import argparse
import sys

from PySide6.QtWidgets import QApplication

from sdsscope import theme
from sdsscope.main_window import MainWindow
from sdsscope.scope_io import DEFAULT_HOST, DEFAULT_PORT


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="SDS800XHD 示波器上位机")
    p.add_argument("--host", default=DEFAULT_HOST, help="示波器 IP")
    p.add_argument("--port", type=int, default=DEFAULT_PORT, help="SCPI Socket 端口 (默认 5025)")
    p.add_argument("--demo", action="store_true", help="无硬件演示模式")
    p.add_argument("--points", type=int, default=4000, help="每通道读取点数 (默认 4000)")
    p.add_argument("--interval", type=int, default=500, help="刷新间隔 ms (默认 500)")
    args = p.parse_args(argv)

    app = QApplication.instance() or QApplication(sys.argv)
    theme.apply(app)
    w = MainWindow(host=args.host, port=args.port, demo=args.demo,
                   points=args.points, interval_ms=args.interval)
    w.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
