# -*- coding: utf-8 -*-
"""波形数据存储与抽点.

- 每个通道一个 array('f'), 绝对样本号 = 数组下标 + base
- 超出 max_span 的旧数据被裁剪
- 样本数远大于像素列数时, 用每列 min/max 包络抽点, 避免混叠
"""
import math
from array import array

from .channels import NCH, index_of

_CONTROL_PHASE = index_of("control_phase")
_NFO_PHASE = index_of("nfo_phase")
_SENSORLESS_STATE = index_of("sl_state")
_IF_DRIVE_STATES = (2, 3)  # SL_IF_RAMP, SL_HANDOVER

try:                       # numpy 只用于加速抽点, 缺失时自动走纯 Python
    import numpy as _np
except Exception:
    _np = None


class DataStore:
    def __init__(self, fs=1000.0, max_span=10.0, cache_span=None):
        self.fs = float(fs)
        self.max_span = float(max_span)
        # 缓存时长: 实际保留多少秒数据 (默认等于最大显示时长)
        self.cache_span = float(cache_span) if cache_span else float(max_span)
        self.bufs = [array('f') for _ in range(NCH)]
        self.base = 0
        self.total = 0
        self.nch = 0
        # 运行统计 (自上次 reset 起): min / max / sum / 样本数
        self.reset_stats()

    # ---------- 写入 ----------
    def append(self, vals):
        n = min(len(vals), NCH)
        # I/f 曲线只画强拖时送给电流环的角度。录制仍使用原始帧。
        if _CONTROL_PHASE is not None and _CONTROL_PHASE < n:
            if (_SENSORLESS_STATE is None or _SENSORLESS_STATE >= n
                    or vals[_SENSORLESS_STATE] not in _IF_DRIVE_STATES):
                vals = list(vals)
                vals[_CONTROL_PHASE] = math.nan
        if n > self.nch:
            # 帧新增通道时，前面的样本仍占用同一条时间轴。
            missing = array('f', [math.nan]) * self.count()
            for c in range(self.nch, n):
                self.bufs[c].extend(missing)
            self.nch = n
        for c in range(self.nch):
            val = vals[c] if c < n else math.nan
            if not math.isfinite(val):
                self.bufs[c].append(math.nan)
                continue
            # 固件 NFO 内部角范围为 [-π, π), 波形显示统一折算到 [0, 2π) 与电角度对齐
            if c == _NFO_PHASE:
                val %= math.tau
            self.bufs[c].append(val)
            if val < self.st_min[c]:
                self.st_min[c] = val
            if val > self.st_max[c]:
                self.st_max[c] = val
            self.st_sum[c] += val
            self.st_n[c] += 1
        self.total += 1
        self.trim()

    def reset_stats(self):
        self.st_min = [float("inf")] * NCH
        self.st_max = [float("-inf")] * NCH
        self.st_sum = [0.0] * NCH
        self.st_n = [0] * NCH

    def stats(self, c):
        """返回 (min, max, mean) 原始值; 无样本返回 None."""
        if not self.st_n[c]:
            return None
        return (self.st_min[c], self.st_max[c], self.st_sum[c] / self.st_n[c])

    def clear(self):
        for b in self.bufs:
            del b[:]
        self.base = 0
        self.total = 0
        self.nch = 0
        self.reset_stats()

    def trim(self):
        if not self.bufs[0]:
            return
        keep = max(100, int(self.cache_span * self.fs))
        chunk = max(64, keep // 8)
        if len(self.bufs[0]) > keep + chunk:
            n = len(self.bufs[0]) - keep
            for b in self.bufs:
                del b[:n]
            self.base += n

    # ---------- 查询 ----------
    def count(self):
        return len(self.bufs[0])

    def t_left(self):
        return self.base / self.fs

    def t_right(self):
        return self.total / self.fs

    def latest(self, c):
        b = self.bufs[c]
        return b[-1] if b and math.isfinite(b[-1]) else None

    def latest_values(self):
        return [self.latest(c) for c in range(NCH)]

    def sample_at(self, c, k):
        j = k - self.base
        b = self.bufs[c]
        if 0 <= j < len(b) and math.isfinite(b[j]):
            return b[j]
        return None

    def k_range(self, tL, tR):
        k0 = max(self.base, int(tL * self.fs))
        k1 = min(int(self.total), int(tR * self.fs) + 1)
        if k1 <= k0 and self.total > 0:
            k0 = max(self.base, min(k0, self.total - 1))
            k1 = k0 + 1
        return k0, k1

    # ---------- 抽点 ----------
    def raw(self, c, k0, k1):
        """返回 (k0, [v0, v1, ...]) 绝对起始号与原始值列表."""
        b = self.base
        bbuf = self.bufs[c]
        s = max(0, k0 - b)
        e = min(len(bbuf), k1 - b)
        if e <= s:
            return k0, []
        return b + s, list(bbuf[s:e])

    def envelope(self, c, k0, k1, ncol):
        """每像素列取 min/max，无有效值的列用 NaN 保留波形断点.

        返回 [(样本号, min, 样本号, max), ...]。样本号取该列第一个有效样本,
        只用于确定画在哪一列, 不保证是极值所在的样本。
        numpy 可用且每列样本数 >= 2 时走向量化路径 (单列 ~50 倍提速)。
        """
        if ncol < 1 or k1 <= k0:
            return []
        b = self.base
        bbuf = self.bufs[c]
        n = k1 - k0
        if _np is not None and n >= 2 * ncol:
            out = self._envelope_np(bbuf, b, k0, k1, ncol)
            if out is not None:
                return out
        col_w = n / float(ncol)
        inner = max(1, int(n / (4.0 * ncol)))
        out = []
        for col in range(ncol):
            s = k0 + int(col * col_w)
            e = k0 + int((col + 1) * col_w)
            if e <= s:
                e = s + 1
            if e > k1:
                e = k1
            si = s - b
            ei = e - b
            if si < 0:
                si = 0
            if ei > len(bbuf):
                ei = len(bbuf)
            if ei <= si:
                continue
            mn, mx = math.inf, -math.inf
            imn = imx = b + si
            j = si
            while j < ei:
                vv = bbuf[j]
                if vv < mn:
                    mn = vv
                    imn = b + j
                if vv > mx:
                    mx = vv
                    imx = b + j
                j += inner
            kl = ei - 1
            vv = bbuf[kl]
            if vv < mn:
                mn = vv
                imn = b + kl
            if vv > mx:
                mx = vv
                imx = b + kl
            if mn == math.inf:
                mn = mx = math.nan
            out.append((imn, mn, imx, mx))
        return out

    def _envelope_np(self, bbuf, b, k0, k1, ncol):
        """envelope 的向量化实现; 数据不足时返回 None 让调用方走慢路径."""
        lo = max(0, k0 - b)
        hi = min(len(bbuf), k1 - b)
        if hi - lo < 1:
            return None
        arr = _np.frombuffer(bbuf, dtype=_np.float32)[lo:hi]
        m = arr.size
        if m < 2:
            return None
        col_w = (k1 - k0) / float(ncol)
        starts = (_np.arange(ncol, dtype=_np.float64) * col_w).astype(_np.int64)
        _np.clip(starts, 0, m - 1, out=starts)

        # fmin/fmax 会跳过 NaN, 与逐点比较的语义一致
        mn = _np.fmin.reduceat(arr, starts)
        mx = _np.fmax.reduceat(arr, starts)

        # 每列第一个有效样本的绝对样本号; 整列无有效值时置 -1
        idx = _np.where(_np.isfinite(arr), _np.arange(m, dtype=_np.int64), m)
        ff = _np.minimum.reduceat(idx, starts)
        base_k = b + lo
        imn = _np.where(ff < m, base_k + ff, -1)

        return list(zip(imn.tolist(), mn.tolist(), imn.tolist(), mx.tolist()))
