# -*- coding: utf-8 -*-
"""有感基线回归 (清单第 2 步): 低速空载, 验证改动没弄坏原有功能.

做三件事:
  1. 有感模式起转到指定转速 (默认 3 rps), 看能否平稳转动;
  2. 记录速度误差 / Iq / NFO 与编码器的角差 / 磁链 / valid;
  3. 任何故障立即失能, 最后无条件失能.

注意: 会真实驱动电机。确认台架固定、空载、周围无人后再跑.

用法:
    C:\\Python314\\python.exe tools\\foc_sense_baseline.py COM23
    ... --rps 3 --seconds 3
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

CMD = {
    "opmode": 0x20, "enable": 0x21, "disable": 0x22, "velocity": 0x24,
    "clear_fault": 0x26, "heartbeat": 0x29, "status": 0x62,
    "vofa_lo": 0x64, "vofa_hi": 0x65,
}
SEL = [4, 5, 6, 7, 20, 27, 28, 29, 49, 50]
CH_IQ, CH_IQS, CH_VSET, CH_VEL, CH_FAULT, CH_NERR, CH_FLUX, CH_VALID, \
    CH_VERR, CH_VSRC = range(len(SEL))
TAIL = b"\x00\x00\x80\x7f"
MASK_LO = sum(1 << c for c in SEL if c < 32)
MASK_HI = sum(1 << (c - 32) for c in SEL if c >= 32)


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
        self.fault = False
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
                del self.buf[:i + 1]
            while TAIL in self.buf:
                i = self.buf.index(TAIL)
                payload = bytes(self.buf[:i])
                del self.buf[:i + 4]
                if payload and len(payload) % 4 == 0:
                    v = struct.unpack("<%df" % (len(payload) // 4), payload)
                    if len(v) == len(SEL):
                        with self.lock:
                            self.frames.append(v)
                        if v[CH_FAULT] != 0:
                            self.fault = True

    def send(self, cid, val=None):
        self.ser.write(pack(cid, val))

    def send_u32(self, cid, val):
        self.ser.write(pack_u32(cid, val))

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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default="COM23")
    ap.add_argument("--rps", type=float, default=3.0)
    ap.add_argument("--seconds", type=float, default=3.0)
    args = ap.parse_args()

    link = Link(args.port)
    print("=== 有感基线 %.1f rps ===" % args.rps)
    ok = True
    try:
        link.send(CMD["disable"])
        time.sleep(0.3)
        link.send(CMD["clear_fault"])
        time.sleep(0.2)
        link.send_u32(CMD["vofa_lo"], MASK_LO)
        link.send_u32(CMD["vofa_hi"], MASK_HI)
        time.sleep(0.3)
        link.clear()

        link.send(CMD["opmode"], 1.0)   # 速度模式
        time.sleep(0.2)
        link.send(CMD["enable"])
        time.sleep(0.1)
        link.send(CMD["velocity"], args.rps)
        link.wait(2.0)                  # 起转 + 稳定
        link.clear()
        link.wait(args.seconds)         # 稳态录制

        fr = np.array(link.grab())
        if len(fr) < 100:
            print("[FAIL] 数据不足 (%d 帧), 检查使能/心跳" % len(fr))
            ok = False
        else:
            vel = fr[:, CH_VEL]
            iq = fr[:, CH_IQ]
            nerr = np.abs(fr[:, CH_NERR])
            nerr = nerr[np.isfinite(nerr)]
            flux = fr[:, CH_FLUX]
            flux = flux[np.isfinite(flux)]
            verr = fr[:, CH_VERR]
            verr = verr[np.isfinite(verr)]

            vel_mean = float(np.mean(vel))
            err_pct = 100.0 * (vel_mean - args.rps) / args.rps
            print("帧数 %d (%.0f fps)" % (len(fr), len(fr) / args.seconds))
            print("  转速      %.3f rps (目标 %.1f, 误差 %+.1f%%)"
                  % (vel_mean, args.rps, err_pct))
            print("  Iq        %.2f A 均值, 峰峰 %.2f A"
                  % (float(np.mean(iq)), float(np.ptp(iq))))
            if len(nerr):
                print("  NFO-编码器角差  中位 %.1f°, 95%% %.1f°"
                      % (np.degrees(np.median(nerr)),
                         np.degrees(np.percentile(nerr, 95))))
            if len(flux):
                print("  磁链      %.3f mWb (配置 0.836)"
                      % (np.median(flux) * 1e3))
            print("  valid     %.1f%%" % (100.0 * np.mean(fr[:, CH_VALID] > 0.5)))
            print("  vsrc_err  %.3f V (未切实测电压时应为 0)"
                  % (float(np.median(verr)) if len(verr) else 0.0))

            checks = [
                (abs(err_pct) < 8.0, "转速误差 <8%"),
                (float(np.ptp(iq)) < 6.0, "Iq 峰峰 <6A"),
                (len(nerr) > 0 and np.degrees(np.median(nerr)) < 15.0,
                 "NFO 角差 <15° (低速基线)"),
                (not link.fault, "无故障"),
            ]
            for good, name in checks:
                print("  %s %s" % ("[PASS]" if good else "[FAIL]", name))
                ok &= good
    finally:
        link.send(CMD["velocity"], 0.0)
        link.wait(0.4, hb=10.0)
        link.send(CMD["disable"])
        link.wait(0.3, hb=10.0)
        link.close()

    print("\n结论:", "通过" if ok else "有项未通过")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
