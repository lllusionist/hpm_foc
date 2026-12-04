# -*- coding: utf-8 -*-
"""相电压 RC 时间常数 τ 台架标定 (USB 0x67 / 0x68, 无需重烧).

为什么要标定
------------
VA 分压网络的 RC 是 R_eq(952Ω) × C75(1µF), 标称 τ=0.952ms / fc=167Hz。
但电容容差常见 ±10~20%, 实际 τ 可能差 0.1~0.2ms。观测器的正交补偿
    v_true = v·(1 + jωτ)
用的 τ 不准, 残差就是
    Δφ = atan(ω·τ_comp) - atan(ω·τ_real)
8 rps(112Hz) 下 τ 差 20% 就剩 6.3° —— 直接吃掉 5° 验收线。

标定原理 (不需要额外硬件)
------------------------
令 v_meas 过补偿后的 αβ 电压为 Vc, 占空比重建电压为 Vr:
    Vc = V_true·(1+jωτ_c)/(1+jωτ_r),   Vr ≈ V_true + 死区/压降误差
所以固件遥测的
    vsrc_err = |Vc - Vr|
在 τ_c = τ_r 时取最小 (残差只剩死区/压降, 约 0.2~0.4V)。
扫 τ_c 找 vsrc_err 极小点 = 标定 τ。同时看 nfo_phase_error(与编码器
真值) 是否同一点最小, 两个判据互相验证。

安全性
------
全程"有感模式": 控制角来自编码器, 0x67 只切换**观测器输入**, 不参与
控制。τ 扫错最多让 NFO 观测器失锁 (nfo_valid→0), 电机仍正常转。
电流/速度环、PWM、死区都不动。

用法
----
    python foc_tau_calib.py COM23                 # 默认 8 rps, 0.60~1.40ms
    python foc_tau_calib.py COM23 --rps 5 --step 0.02
    python foc_tau_calib.py COM23 --dry           # 只读不扫 (看当前状态)
"""

import argparse
import json
import os
import struct
import sys
import threading
import time

import numpy as np

try:
    import serial
except ImportError:
    print("缺少 pyserial/numpy。请用装了它们的解释器, 例如:")
    print(r'  C:\Python314\python.exe tools\foc_tau_calib.py COM23')
    print("或 pip install pyserial numpy")
    raise SystemExit(2)

CMD = {
    "opmode": 0x20,
    "enable": 0x21,
    "disable": 0x22,
    "velocity": 0x24,
    "clear_fault": 0x26,
    "heartbeat": 0x29,
    "get_status": 0x62,
    "vofa_lo": 0x64,
    "vofa_hi": 0x65,
    "vsrc": 0x67,
    "vsrc_tau": 0x68,
}

# 只上传标定需要的 7 个通道 (200Hz x 7 x 4B = 5.6kB/s)
SEL = [4, 7, 20, 27, 28, 29, 49]
CH_IQ, CH_VEL, CH_FAULT, CH_NERR, CH_FLUX, CH_VALID, CH_VERR = range(len(SEL))
NCH = len(SEL)

MASK_LO = sum(1 << c for c in SEL if c < 32)
MASK_HI = sum(1 << (c - 32) for c in SEL if c >= 32)

TAU_MIN, TAU_MAX, TAU_STEP, TAU0 = 0.60, 1.40, 0.05, 0.952


def pack(cid, val=None):
    b = bytearray(5)
    b[0] = cid & 0xFF
    if val is not None:
        b[1:5] = struct.pack("<f", float(val))
    return bytes(b)


def pack_u32(cid, val):
    b = bytearray(5)
    b[0] = cid & 0xFF
    b[1:5] = struct.pack("<I", int(val) & 0xFFFFFFFF)
    return bytes(b)


class Link:
    def __init__(self, dev):
        self.ser = serial.Serial(dev, 115200, timeout=0.1,
                                 write_timeout=0.05)
        self.ser.reset_input_buffer()
        self.buf = bytearray()
        self.frames = []
        self.fault = False
        self.status = None
        self.stop = False
        self.lock = threading.Lock()
        self.th = threading.Thread(target=self._reader, daemon=True)
        self.th.start()

    def _reader(self):
        tail = b"\x00\x00\x80\x7f"
        while not self.stop:
            try:
                d = self.ser.read(4096)
            except Exception:
                break
            if not d:
                continue
            self.buf += d
            while b"\n" in self.buf:
                i = self.buf.index(b"\n")
                line = bytes(self.buf[:i]).decode("ascii", "ignore").strip()
                del self.buf[:i + 1]
                if line.startswith("$FOC"):
                    self.status = line
            while tail in self.buf:
                i = self.buf.index(tail)
                payload = bytes(self.buf[:i])
                del self.buf[:i + 4]
                if payload and len(payload) % 4 == 0:
                    v = struct.unpack("<%df" % (len(payload) // 4), payload)
                    if len(v) == NCH:
                        with self.lock:
                            self.frames.append(v)
                        if v[CH_FAULT] != 0:
                            self.fault = True

    def send(self, cid, val=None):
        try:
            self.ser.write(pack(cid, val))
            return True
        except Exception:
            return False

    def send_u32(self, cid, val):
        try:
            self.ser.write(pack_u32(cid, val))
            return True
        except Exception:
            return False

    def clear(self):
        with self.lock:
            self.frames = []
        self.fault = False

    def grab(self):
        with self.lock:
            return list(self.frames)

    def wait(self, seconds, hb=0.1):
        t_end = time.time() + seconds
        last = 0.0
        while time.time() < t_end:
            now = time.time()
            if now - last >= hb:
                self.send(CMD["heartbeat"])
                last = now
            time.sleep(0.005)

    def close(self):
        self.stop = True
        self.th.join(timeout=1.0)
        try:
            self.ser.close()
        except Exception:
            pass


def measure(link, settle_s=0.6, rec_s=1.4):
    link.wait(settle_s)
    link.clear()
    link.wait(rec_s)
    fr = np.array(link.grab())
    if len(fr) < 80:
        return None
    verr = fr[:, CH_VERR]
    verr = verr[np.isfinite(verr)]
    nerr = fr[:, CH_NERR]
    nerr = nerr[np.isfinite(nerr)]
    flux = fr[:, CH_FLUX]
    flux = flux[np.isfinite(flux)]
    vel = fr[:, CH_VEL]
    return {
        "n": int(len(fr)),
        "vsrc_err": float(np.mean(verr)) if len(verr) else float("nan"),
        "vsrc_err_p95": float(np.percentile(verr, 95)) if len(verr) else float("nan"),
        "nfo_err": float(np.mean(np.abs(nerr))) if len(nerr) else float("nan"),
        "flux_mwb": float(np.median(flux) * 1e3) if len(flux) else float("nan"),
        "valid_pct": float(100.0 * np.mean(fr[:, CH_VALID] > 0.5)),
        "vel_mean": float(np.mean(vel)),
        "iq_mean": float(np.mean(fr[:, CH_IQ])),
        "fault": bool(link.fault),
    }


def parabola_vertex(xs, ys):
    """取 ys 最小点及其左右邻点做等间距抛物线拟合, 返回细化后的极小点。"""
    i = int(np.argmin(ys))
    if i <= 0 or i >= len(ys) - 1:
        return xs[i]
    h = xs[i] - xs[i - 1]
    y0, y1, y2 = ys[i - 1], ys[i], ys[i + 1]
    den = y0 - 2.0 * y1 + y2
    if abs(den) < 1e-15:
        return xs[i]
    xv = xs[i] + h * (y0 - y2) / (2.0 * den)
    # 顶点必须落在最小点两侧一个步长内, 否则判据不可信, 退回扫描点
    if abs(xv - xs[i]) > abs(h):
        return xs[i]
    return xv


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default="COM23")
    ap.add_argument("--rps", type=float, default=8.0,
                    help="标定转速; 越高对 τ 越敏感 (默认 8)")
    ap.add_argument("--tau-min", type=float, default=TAU_MIN)
    ap.add_argument("--tau-max", type=float, default=TAU_MAX)
    ap.add_argument("--step", type=float, default=TAU_STEP)
    ap.add_argument("--dry", action="store_true", help="只读状态, 不扫")
    args = ap.parse_args()

    taus = []
    x = args.tau_min
    while x <= args.tau_max + 1e-9:
        taus.append(round(x, 3))
        x += args.step
    if len(taus) < 3:
        print("扫描点太少, 检查 --tau-min/--tau-max/--step")
        return 1

    print("τ 标定: 转速 %.1f rps, τ %.2f~%.2f ms / %.2f, 共 %d 点"
          % (args.rps, args.tau_min, args.tau_max, args.step, len(taus)))
    print("判据: vsrc_err 最小 (同时看 nfo_err 是否同点最小)")

    link = Link(args.port)
    results = []
    best_tau = TAU0
    try:
        link.send(CMD["disable"])
        time.sleep(0.3)
        link.send(CMD["clear_fault"])
        time.sleep(0.2)
        link.send(CMD["opmode"], 1.0)
        time.sleep(0.2)

        if args.dry:
            link.send(CMD["get_status"])
            link.wait(0.5, hb=10.0)
            print("状态:", link.status)
            return 0

        link.send_u32(CMD["vofa_lo"], MASK_LO)
        link.send_u32(CMD["vofa_hi"], MASK_HI)
        time.sleep(0.3)
        link.clear()  # 丢掉掩码切换瞬间的错位帧

        link.send(CMD["opmode"], 1.0)
        time.sleep(0.2)
        link.send(CMD["enable"])
        time.sleep(0.1)
        link.send(CMD["velocity"], args.rps)
        link.wait(2.5)
        link.send(CMD["vsrc"], 1.0)   # 切入实测电压 (100ms 混合)
        link.wait(0.8)

        st = measure(link)
        if st is None:
            print("!! 收不到遥测帧; 检查 VOFA 掩码/串口/是否使能")
            return 1
        print("就绪: vel=%.2f rps, Iq=%.2f A, 当前 vsrc_err=%.3f V, "
              "nfo_err=%.1f°"
              % (st["vel_mean"], st["iq_mean"], st["vsrc_err"],
                 np.degrees(st["nfo_err"])))

        for tau in taus:
            link.send(CMD["vsrc_tau"], tau)
            r = measure(link)
            if r is None:
                print("  τ=%.3f ms -> 数据不足" % tau)
                continue
            r["tau_ms"] = tau
            results.append(r)
            print("  τ=%.3f ms | vsrc_err=%.4f V (95%% %.3f) | "
                  "nfo_err=%5.1f° | flux=%.3f mWb | valid=%5.1f%% %s"
                  % (tau, r["vsrc_err"], r["vsrc_err_p95"],
                     np.degrees(r["nfo_err"]), r["flux_mwb"],
                     r["valid_pct"], "故障!" if r["fault"] else ""))

        if not results:
            print("没有有效数据")
            return 1

        xs = [r["tau_ms"] for r in results]
        ys = [r["vsrc_err"] for r in results]
        best_tau = parabola_vertex(xs, ys)
        i = int(np.argmin(ys))
        print("\n最优 τ (vsrc_err 最小) = %.3f ms  (扫描点 %.3f, %.4f V)"
              % (best_tau, xs[i], ys[i]))
        ey = [r["nfo_err"] for r in results]
        j = int(np.argmin(ey))
        print("nfo_err 最小在 τ = %.3f ms (%.1f°)"
              % (xs[j], np.degrees(ey[j])))
        if abs(xs[j] - xs[i]) <= args.step * 1.01:
            print("两个判据一致 -> 标定可信")
        else:
            print("!! 两个判据不一致, 可能死区/零偏占主导, 建议换转速复测")

    finally:
        link.send(CMD["vsrc_tau"], TAU0)  # 恢复标称值, 避免留在错误参数上
        link.send(CMD["vsrc"], 0.0)
        link.send(CMD["velocity"], 0.0)
        link.wait(0.4, hb=10.0)
        link.send(CMD["disable"])
        link.wait(0.3, hb=10.0)
        link.close()

    out_dir = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        "bench_results")
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir,
                        "tau_calib_%s.json" % time.strftime("%Y%m%d_%H%M%S"))
    with open(path, "w", encoding="utf-8") as f:
        json.dump({"rps": args.rps, "best_tau_ms": best_tau,
                   "results": results}, f, indent=2, ensure_ascii=False)
    print("结果已保存:", path)
    print("\n把 %.3f ms 写进 foc.h 的 FOC_VSRC_TAU_S (%.6fe-3f) 即固化。"
          % (best_tau, best_tau))
    return 0


if __name__ == "__main__":
    sys.exit(main())
