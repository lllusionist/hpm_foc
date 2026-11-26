# -*- coding: utf-8 -*-
"""无感启动参数在线扫参 (USB 0x32~0x39, 无需重新烧录)

针对 I-f 强拖失步问题: 逐组改变 I-f 电流/升频速率, 观察转子是否能同步到
接管频率。判据是"IF 末段实测转速 vs 期望转速 if_hz/pole_pairs"。

用法: python foc_sl_tune.py [COM口]
"""
import struct
import sys
import threading
import time

import numpy as np
import serial

from foc_scope_mask import SEL, MASK_LO, MASK_HI, expand, FULL_NCH

DEV = sys.argv[1] if len(sys.argv) > 1 else "COM23"
TAIL = b"\x00\x00\x80\x7f"
NCH = 49
POLE_PAIRS = 14
TARGET_RPS = 8.0

CMD = {"opmode": 0x20, "enable": 0x21, "disable": 0x22, "clear_fault": 0x26,
       "velocity": 0x24, "heartbeat": 0x29, "sl_start": 0x30,
       "sl_abort": 0x31, "velkp": 0x42, "velki": 0x43,
       "align_i": 0x32, "if_i": 0x33, "if_start": 0x34, "if_ramp": 0x35,
       "hand_hz": 0x36, "hand_ang": 0x37, "timeout": 0x38, "align_t": 0x39}

SL_NAME = {0: "IDLE", 1: "ALIGN", 2: "IF_RAMP", 3: "HANDOVER",
           4: "NFO", 5: "FAILED", 6: "ABORTED"}

# (I-f 电流 A, 升频 Hz/s, 起始 Hz)
CASES = [
    (4.5, 15.0, 5.0),
    (6.0, 15.0, 5.0),
    (6.0, 8.0, 5.0),
    (6.0, 8.0, 2.0),
]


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
        self.stop = False
        self.lock = threading.Lock()
        threading.Thread(target=self._rd, daemon=True).start()

    def _rd(self):
        while not self.stop:
            try:
                d = self.ser.read(4096)
            except Exception:
                break
            if not d:
                continue
            self.buf += d
            while TAIL in self.buf:
                i = self.buf.index(TAIL)
                p = bytes(self.buf[:i])
                del self.buf[:i + 4]
                if p and len(p) % 4 == 0:
                    v = struct.unpack("<%df" % (len(p) // 4), p)
                    if len(v) == len(SEL):
                        v = expand(v)
                        with self.lock:
                            self.frames.append(v)

    def send(self, cid, val=None):
        try:
            self.ser.write(pack(cid, val))
        except Exception:
            pass

    def latest(self):
        with self.lock:
            return self.frames[-1] if self.frames else None

    def close(self):
        self.stop = True
        try:
            self.ser.close()
        except Exception:
            pass


def run_case(link, if_i, ramp, start_hz):
    link.send(CMD['sl_abort'])
    time.sleep(0.2)
    link.send(CMD['disable'])
    time.sleep(0.3)
    link.send(CMD['clear_fault'])
    time.sleep(0.2)

    # 参数: 电流/升频/起始/接管/超时
    link.send(CMD['align_i'], 1.5)
    link.send(CMD['align_t'], 0.6)
    link.send(CMD['if_i'], if_i)
    link.send(CMD['if_start'], start_hz)
    link.send(CMD['if_ramp'], ramp)
    link.send(CMD['hand_hz'], 80.0)
    link.send(CMD['hand_ang'], 31.4159)  # 接管转速容差 rad/s (2π*5Hz)
    link.send(CMD['timeout'], 600000.0)
    time.sleep(0.2)

    link.send(CMD['velkp'], 0.662)
    link.send(CMD['velki'], 20.82)
    link.send(CMD['opmode'], 1.0)
    time.sleep(0.15)
    link.send(CMD['velocity'], TARGET_RPS)
    time.sleep(0.15)

    link.send(CMD['sl_start'])
    t0 = time.time()
    samples = []          # (t, state, vel, if_hz, iq, fault)
    nfo_since = None
    verdict = "超时"
    while time.time() - t0 < 40.0:
        link.send(CMD['heartbeat'])
        v = link.latest()
        if v is not None:
            st = int(round(v[39]))
            samples.append((time.time() - t0, st, v[7], v[41], v[4], v[20]))
            if v[20] != 0:
                verdict = f"fault={v[20]:.0f}"
                break
            if abs(v[4]) > 7.5:
                verdict = "过流中止"
                break
            if st in (5, 6):
                verdict = f"状态机{SL_NAME[st]}"
                break
            if st == 4:
                if nfo_since is None:
                    nfo_since = time.time()
                elif time.time() - nfo_since > 2.0:
                    verdict = "接管成功"
                    break
            else:
                nfo_since = None
        time.sleep(0.02)

    link.send(CMD['sl_abort'])
    time.sleep(0.2)
    link.send(CMD['disable'])
    time.sleep(0.3)

    a = np.array(samples) if samples else np.zeros((0, 6))
    if len(a) == 0:
        return {"if_i": if_i, "ramp": ramp, "start": start_hz,
                "verdict": "无数据", "reached": -1}
    states = a[:, 1]
    reached = int(max(states))
    if_m = np.abs(states - 2) < 0.5
    if_tail = a[if_m][-300:] if if_m.sum() > 300 else a[if_m]
    nfo_m = np.abs(states - 4) < 0.5
    return {
        "if_i": if_i, "ramp": ramp, "start": start_hz,
        "reached": reached, "verdict": verdict,
        "if_tail_vel": float(np.mean(if_tail[:, 2])) if len(if_tail) else float('nan'),
        "if_tail_hz": float(np.median(if_tail[:, 3])) if len(if_tail) else float('nan'),
        "if_tail_iq": float(np.median(np.abs(if_tail[:, 4]))) if len(if_tail) else float('nan'),
        "nfo_frames": int(nfo_m.sum()),
        "vel_all_std": float(np.std(a[:, 2])),
    }


def main():
    link = Link(DEV)
    set_vofa_mask(link.ser)
    print(f"{'If(A)':>6}{'ramp':>6}{'start':>7}{'状态':>8}{'IF末转速':>10}"
          f"{'期望':>7}{'Iq':>6}  判定")
    results = []
    try:
        for if_i, ramp, start in CASES:
            r = run_case(link, if_i, ramp, start)
            results.append(r)
            exp = (r.get("if_tail_hz", float('nan')) / POLE_PAIRS
                   if r.get("if_tail_hz") == r.get("if_tail_hz") else float('nan'))
            print(f"{if_i:6.1f}{ramp:6.1f}{start:7.1f}"
                  f"{SL_NAME.get(r['reached'], r['reached']):>8}"
                  f"{r.get('if_tail_vel', float('nan')):10.2f}"
                  f"{exp:7.2f}{r.get('if_tail_iq', float('nan')):6.2f}  "
                  f"{r['verdict']}")
            time.sleep(0.8)
    finally:
        link.send(CMD['sl_abort'])
        link.send(CMD['disable'])
        link.close()

    ok = [r for r in results if r["verdict"] == "接管成功"]
    print("\n可接管的组合:", [(r["if_i"], r["ramp"], r["start"]) for r in ok]
          or "无")


if __name__ == "__main__":
    main()
