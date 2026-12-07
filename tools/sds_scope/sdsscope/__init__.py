# -*- coding: utf-8 -*-
"""独立示波器上位机包.

复用相邻目录里的两个现成模块:
  - tools/sds824_scope.py : SCPI over Socket 客户端与 WAVEDESC 解析
  - tools/foc_scope/focscope/theme.py : 统一的浅色主题
"""

import sys
from pathlib import Path

_TOOLS = Path(__file__).resolve().parents[2]
for _p in (_TOOLS, _TOOLS / "foc_scope"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from . import theme  # noqa: E402

__all__ = ["theme"]
