# -*- coding: utf-8 -*-
"""速度环增益在线扫描 (USB 0x42/0x43, 无需重新烧录)

背景: 2026-11-25 台架发现 3 rps 稳态下 vel/Iq 存在 70.8 Hz 持续振荡,
幅值 vel 0.147 rps(rms)、Iq 0.455 A。由 Iq_set = Kp * v_err 精确吻合确认
振荡源自速度环 P 项, 且交越频率 Kp*Kt/J 与实测频率一致 -> 判定速度环增益
相对实际惯量偏大约 7 倍。

本脚本按固定比例 (Ki/Kp = 31.45) 缩放增益, 逐一测量:
  - 70.8 Hz 附近的振荡幅值 (主判据)
  - 稳态速度误差 / 速度标准差
  - Iq 峰值 (安全性)
  - fault 标志

只改 PI 增益, 不动 PWM / 占空比 / 死区 -> 无过流、过压、直通风险。
最坏情况是响应变慢或低频游走, 电流仍在既有 ±8A 限幅与 12A 保护之内。

用法: python foc_vel_gain_sweep.py [COM口]
"""
import json
import os
import struct
import sys
import threading
import time

import numpy as np
import serial

DEV = sys.argv[1] if len(sys.argv) > 1 else "COM23"
TAIL = b"\x00\x00\x80\x7f"
NCH = 39
FS = 5000.0

CMD = {"velkp": 0x42, "velki": 0x43, "opmode": 0x20, "enable": 0x21,
       "disable": 0x22, "velocity": 0x24, "clear_fault": 0x26,
       "heartbeat": 0x29, "get_status": 0x62}

# 通道索引 (与 vofa.c 顺序一致)
CH_VEL_SET, CH_VEL, CH_IQ, CH_IQ_SET, CH_FAULT = 6, 7, 4, 5, 20
CH_NFO_ERR, CH_NFO_FLUX, CH_NFO_VALID = 27, 28, 29

# 原始增益 (5210 档) 与保持不变的零极点比
KP0, KI0 = 3.31, 104.1
RATIO = KI0 / KP0

# 扫描系数 (按比例同时缩放 kp/ki)
SCALES = [1.0, 0.6, 0.35, 0.2, 0.12]

TARGET_RPS = 3.0


def pack(cid, val=None):
    b = bytearray(5)
    b[0] = cid & 0xFF
    if val is not None:
        b[1:5] = struct.pack("<f", float(val))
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
                if line.startswith("$FOCSW"):
                    self.status = line
            while TAIL in self.buf:
                i = self.buf.index(TAIL)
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


def osc_amplitude(x, fs=FS, fmin=30.0, fmax=250.0):
    """返回 (主导频率 Hz, 该频率的峰值幅值)。"""
    n = len(x)
    if n < 64:
        return 0.0, 0.0
    xc = (x - x.mean()) * np.hanning(n)
    spec = np.abs(np.fft.rfft(xc)) / (n * 0.5)
    f = np.fft.rfftfreq(n, 1.0 / fs)
    band = (f >= fmin) & (f <= fmax)
    if not band.any():
        return 0.0, 0.0
    idx = np.argmax(spec[band])
    return float(f[band][idx]), float(spec[band][idx])


def measure(link, settle_s=1.2, rec_s=3.0):
    """先跑到稳态, 再清空缓冲只录稳态段。

    关键: 不能把加速/减速段算进来, 否则标准差和频谱都被斜坡污染
    (2026-11-25 首次扫参即栽在这里)。
    """
    link.clear()
    link.send(CMD["velocity"], TARGET_RPS)
    link.wait(settle_s)
    link.clear()
    link.wait(rec_s)
    fr = np.array(link.grab())
    if len(fr) < 200:
        return None
    vel = fr[:, CH_VEL]
    iq = fr[:, CH_IQ]
    iqs = fr[:, CH_IQ_SET]
    f_vel, a_vel = osc_amplitude(vel)
    f_iq, a_iq = osc_amplitude(iq)
    flux = fr[:, CH_NFO_FLUX]
    flux = flux[np.isfinite(flux)]
    nerr = fr[:, CH_NFO_ERR]
    nerr = nerr[np.isfinite(nerr)]
    return {
        "n": int(len(fr)),
        "vel_mean": float(np.mean(vel)),
        "vel_std": float(np.std(vel)),
        "vel_pp": float(np.ptp(vel)),
        "err_pct": float(100.0 * (np.mean(vel) - TARGET_RPS) / TARGET_RPS),
        "osc_hz": f_vel,
        "osc_vel_amp": a_vel,
        "osc_iq_amp": a_iq,
        "iq_pp": float(np.ptp(iq)),
        "iq_set_pp": float(np.ptp(iqs)),
        "nfo_flux_med": float(np.median(flux) * 1e3) if len(flux) else float("nan"),
        "nfo_valid_pct": float(100.0 * np.mean(fr[:, CH_NFO_VALID] > 0.5)),
        "nfo_err_med": float(np.median(np.abs(nerr))) if len(nerr) else float("nan"),
        "nfo_err_95": float(np.percentile(np.abs(nerr), 95)) if len(nerr) else float("nan"),
        "fault": bool(link.fault),
    }


def main():
    link = Link(DEV)
    results = []
    try:
        link.send(CMD["disable"])
        time.sleep(0.3)
        link.send(CMD["clear_fault"])
        time.sleep(0.2)
        link.send(CMD["opmode"], 1.0)
        time.sleep(0.2)
        link.send(CMD["get_status"])
        link.wait(0.4, hb=10.0)
        print("起始状态:", link.status)

        for sc in SCALES:
            kp, ki = KP0 * sc, KI0 * sc
            link.send(CMD["velkp"], kp)
            link.send(CMD["velki"], ki)
            time.sleep(0.2)
            link.send(CMD["disable"])
            time.sleep(0.25)
            link.send(CMD["velocity"], 0.0)
            time.sleep(0.2)
            link.send(CMD["enable"])
            link.wait(1.2)
            r = measure(link)
            link.send(CMD["disable"])
            link.wait(0.4, hb=10.0)
            if r is None:
                print(f"  kp={kp:6.3f} ki={ki:7.2f} -> 数据不足")
                results.append({"scale": sc, "kp": kp, "ki": ki,
                                "ok": False})
                continue
            r.update({"scale": sc, "kp": kp, "ki": ki, "ok": True})
            results.append(r)
            flag = "故障!" if r["fault"] else "ok"
            print(f"  kp={kp:6.3f} ki={ki:7.2f} | vel={r['vel_mean']:5.2f} "
                  f"err={r['err_pct']:+5.1f}% std={r['vel_std']:.4f} "
                  f"Iq_pp={r['iq_pp']:5.2f} | NFO flux={r['nfo_flux_med']:.3f}mWb "
                  f"valid={r['nfo_valid_pct']:5.1f}% err={r['nfo_err_med']:.3f} "
                  f"95%={r['nfo_err_95']:.3f} {flag}")
    finally:
        link.send(CMD["velocity"], 0.0)
        link.wait(0.3, hb=10.0)
        link.send(CMD["disable"])
        link.wait(0.3, hb=10.0)
        link.send(CMD["velkp"], KP0)
        link.send(CMD["velki"], KI0)
        link.close()

    out_dir = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        "bench_results")
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir,
                        f"vel_gain_sweep_{time.strftime('%Y%m%d_%H%M%S')}.json")
    with open(path, "w", encoding="utf-8") as f:
        json.dump({"orig": {"kp": KP0, "ki": KI0},
                   "target_rps": TARGET_RPS,
                   "results": results}, f, indent=2, ensure_ascii=False)
    print("\n结果已保存:", path)

    ok = [r for r in results if r.get("ok")]
    if ok:
        best = max(ok, key=lambda r: (r["nfo_valid_pct"], -r["iq_pp"]))
        print(f"\nNFO 有效率最高的增益: kp={best['kp']:.3f} ki={best['ki']:.1f} "
              f"(x{best['scale']}) -> valid={best['nfo_valid_pct']:.1f}% "
              f"flux={best['nfo_flux_med']:.3f}mWb Iq_pp={best['iq_pp']:.2f}A")


if __name__ == "__main__":
    main()
