# -*- coding: utf-8 -*-
"""实测相电压的幅值/相序自检 (定位实测电压路径为什么不可用).

背景: 8 rps 下 0x67=1 切入实测电压后, NFO 角差 93°、磁链 5.5mWb、valid=0,
而 vsrc_err 对 τ 不敏感 —— 说明不是 RC 补偿问题, 而是相电压本身的
幅值/相序/极性不对。

做法: 低速 (默认 1 rps = 14Hz 电频率, 200Hz 遥测不混叠) 录 Va/Vb/Vc,
用已知电频率做正弦拟合, 直接给出:
  - 每相幅值 (V) 与 重建电压 |vαβ| 的比值 (应 ≈1; 偏离说明分压比错)
  - 三相相位差 (应互差 120°; 错序会差 -120° 或 120°)
  - 与重建电压的相位差 (应 ≈0; ≈±90° 说明 Clarke/极性错)

用法: C:\\Python314\\python.exe tools\\foc_vphase_check.py COM23 --rps 1
"""

import argparse
import struct
import sys
import threading
import time

import numpy as np

try:
    import serial
except ImportError:
    print("缺少 pyserial。请用 C:\\Python314\\python.exe 运行")
    raise SystemExit(2)

CMD = {"opmode": 0x20, "enable": 0x21, "disable": 0x22, "velocity": 0x24,
       "clear_fault": 0x26, "heartbeat": 0x29, "vofa_lo": 0x64,
       "vofa_hi": 0x65}
SEL = [7, 17, 18, 19, 31, 32, 20]
CH_VEL, CH_VA, CH_VB, CH_VC, CH_VAL, CH_VBE, CH_FAULT = range(len(SEL))
TAIL = b"\x00\x00\x80\x7f"
MASK_LO = sum(1 << c for c in SEL if c < 32)
MASK_HI = sum(1 << (c - 32) for c in SEL if c >= 32)
POLE_PAIRS = 14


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
        self.ser = serial.Serial(dev, 115200, timeout=0.1, write_timeout=0.05)
        self.ser.reset_input_buffer()
        self.buf = bytearray()
        self.frames = []
        self.config = ""
        self.stop = False
        self.lock = threading.Lock()
        self.th = threading.Thread(target=self._reader, daemon=True)
        self.th.start()

    def _reader(self):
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
                if line.startswith("$FOCFG"):
                    self.config = line
            while TAIL in self.buf:
                i = self.buf.index(TAIL)
                payload = bytes(self.buf[:i])
                del self.buf[:i + 4]
                if payload and len(payload) % 4 == 0:
                    v = struct.unpack("<%df" % (len(payload) // 4), payload)
                    if len(v) == len(SEL):
                        with self.lock:
                            self.frames.append(v)

    def send(self, cid, val=None):
        self.ser.write(pack(cid, val))

    def send_u32(self, cid, val):
        self.ser.write(pack_u32(cid, val))

    def clear(self):
        with self.lock:
            self.frames = []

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


def fit(x, fs, f):
    """已知频率 f 的最小二乘拟合, 返回 (幅值, 相位 rad)。"""
    n = np.arange(len(x))
    w = 2 * np.pi * f / fs
    A = np.column_stack([np.cos(w * n), np.sin(w * n), np.ones_like(n)])
    coef, *_ = np.linalg.lstsq(A, x, rcond=None)
    amp = float(np.hypot(coef[0], coef[1]))
    ph = float(np.arctan2(-coef[1], coef[0]))
    return amp, ph


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default="COM23")
    ap.add_argument("--rps", type=float, default=1.0)
    ap.add_argument("--seconds", type=float, default=4.0)
    args = ap.parse_args()

    link = Link(args.port)
    cfg = ""
    try:
        link.send(CMD["disable"])
        time.sleep(0.3)
        link.send(CMD["clear_fault"])
        time.sleep(0.2)
        link.send_u32(CMD["vofa_lo"], MASK_LO)
        link.send_u32(CMD["vofa_hi"], MASK_HI)
        time.sleep(0.3)
        link.clear()
        link.send(CMD["opmode"], 1.0)
        time.sleep(0.2)
        link.send(CMD["enable"])
        time.sleep(0.1)
        link.send(CMD["velocity"], args.rps)
        link.wait(2.0)
        link.clear()
        link.wait(args.seconds)
        fr = np.array(link.grab())
        # 录制结束后、失能前读一次原始码值/零点
        link.send(0x3E)
        link.wait(0.4)
        cfg = link.config
    finally:
        link.send(CMD["velocity"], 0.0)
        link.wait(0.4, hb=10.0)
        link.send(CMD["disable"])
        link.wait(0.3, hb=10.0)
        link.close()

    if len(fr) < 100:
        print("数据不足:", len(fr))
        return 1

    fs = len(fr) / args.seconds
    fe = abs(float(np.mean(fr[:, CH_VEL]))) * POLE_PAIRS
    print("样本 %d @ %.0f fps, 实测转速 %.3f rps -> 电频率 %.1f Hz"
          % (len(fr), fs, np.mean(fr[:, CH_VEL]), fe))
    if fe < 5:
        print("转速太低, 无法拟合")
        return 1

    if cfg:
        tail = cfg.split(",VAR=")[-1] if ",VAR=" in cfg else ""
        print("  原始码值/零点: VAR=%s" % (tail or "(字段缺失, 固件未更新)"))

    amps = []
    phs = []
    for name, ch in (("Va", CH_VA), ("Vb", CH_VB), ("Vc", CH_VC)):
        a, p = fit(fr[:, ch] - np.mean(fr[:, ch]), fs, fe)
        amps.append(a)
        phs.append(np.degrees(p))
        print("  %s: 幅值 %.2f V  相位 %+7.1f°  std %.3f V  均值 %+.3f V"
              % (name, a, phs[-1], np.std(fr[:, ch]), np.mean(fr[:, ch])))

    # 重建电压 αβ 的幅值/相位
    a_alpha, p_alpha = fit(fr[:, CH_VAL] - np.mean(fr[:, CH_VAL]), fs, fe)
    a_beta, p_beta = fit(fr[:, CH_VBE] - np.mean(fr[:, CH_VBE]), fs, fe)
    v_recon = float(np.hypot(fr[:, CH_VAL], fr[:, CH_VBE]).mean())
    v_meas = float(np.sqrt(np.mean(np.array(amps) ** 2)))
    print("\n  重建 |vαβ| = %.2f V, 实测三相 RMS = %.2f V" % (v_recon, v_meas))
    print("  幅值比 实测/重建 = %.3f  (应≈1.00; 0.76 说明分压比仍按 16 算)"
          % (v_meas / v_recon if v_recon > 0.1 else float("nan")))

    d12 = (phs[1] - phs[0] + 180) % 360 - 180
    d23 = (phs[2] - phs[1] + 180) % 360 - 180
    print("  相位差 Vb-Va = %+.1f°, Vc-Vb = %+.1f° (应 ≈ -120°, -120°)"
          % (d12, d23))

    phase_recon = np.degrees(np.arctan2(a_beta * np.sin(np.radians(p_beta)),
                                        a_alpha * np.cos(np.radians(p_alpha))))
    print("  重建 αβ 相位 %.1f° (仅参考)" % phase_recon)

    ok = True
    if v_recon > 0.5:
        ratio = v_meas / v_recon
        good = 0.85 <= ratio <= 1.15
        print("  %s 幅值比 %.2f (0.85~1.15)" % ("[PASS]" if good else "[FAIL]", ratio))
        ok &= good
    good = abs(abs(d12) - 120) < 25 and abs(abs(d23) - 120) < 25
    print("  %s 三相相位差接近 120°" % ("[PASS]" if good else "[FAIL]"))
    ok &= good
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
