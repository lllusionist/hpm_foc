# -*- coding: utf-8 -*-
"""无感启动台架验证 (预定位 -> I-f -> NFO 接管)

安全监测 (任一触发即中止):
  - fault 标志非 0
  - |Iq| 超过硬限
  - 状态机进入 FAILED(5) / ABORTED(6)

真值比对: 遥测 ch14=phase 直接取编码器 (与控制路径独立), 因此编码器仍连接时
可以用 ch25 nfo_phase 减 ch14 得到 NFO 角的真实误差。

用法: python foc_sensorless_run.py [COM口] [目标转速rps]
"""
import csv
import os
import struct
import sys
import threading
import time

import numpy as np
import serial

from foc_scope_mask import SEL, MASK_LO, MASK_HI, expand, FULL_NCH

DEV = sys.argv[1] if len(sys.argv) > 1 else "COM23"
TARGET = float(sys.argv[2]) if len(sys.argv) > 2 else 8.0
RUN_SECONDS = float(sys.argv[3]) if len(sys.argv) > 3 else 25.0
# 可选第 4/5 参数: 速度环增益 (缺省用下面的基线值)。接管后振荡排查时
# 需要临时降增益, 但脚本里写死的 VEL_KP/VEL_KI 会把上位机的设置覆盖掉。
VEL_KP_ARG = float(sys.argv[4]) if len(sys.argv) > 4 else None
VEL_KI_ARG = float(sys.argv[5]) if len(sys.argv) > 5 else None

TAIL = b"\x00\x00\x80\x7f"
NCH = FULL_NCH

CMD = {"opmode": 0x20, "enable": 0x21, "disable": 0x22, "clear_fault": 0x26,
       "velocity": 0x24, "heartbeat": 0x29, "sl_start": 0x30,
       "sl_abort": 0x31, "get_status": 0x62,
       "velkp": 0x42, "velki": 0x43}

# 状态机名字
SL_NAME = {0: "IDLE", 1: "ALIGN", 2: "IF_RAMP", 3: "HANDOVER",
           4: "NFO", 5: "FAILED", 6: "ABORTED"}

# kp=0.66/ki=20.8: 第4轮扫参在 3 rps 上抑制 70 Hz 振荡的最优组
VEL_KP, VEL_KI = 0.662, 20.82
if VEL_KP_ARG is not None:
    VEL_KP = VEL_KP_ARG
if VEL_KI_ARG is not None:
    VEL_KI = VEL_KI_ARG

IQ_HARD_LIMIT = 9.5


def pack(cid, val=None):
    b = bytearray(5)
    b[0] = cid & 0xFF
    if val is not None:
        b[1:5] = struct.pack("<f", float(val))
    return bytes(b)


def pack_u32(cid, bits):
    """按 4 字节原样发送一个 uint32 (掩码用; 不能走 float)."""
    b = bytearray(5)
    b[0] = cid & 0xFF
    b[1:5] = struct.pack("<I", bits & 0xFFFFFFFF)
    return bytes(b)


def set_vofa_mask(ser):
    ser.write(pack_u32(0x64, MASK_LO))
    ser.write(pack_u32(0x65, MASK_HI))


def wrap_pi(x):
    return (x + np.pi) % (2.0 * np.pi) - np.pi


class Link:
    def __init__(self, dev):
        self.ser = serial.Serial(dev, 115200, timeout=0.1,
                                 write_timeout=0.05)
        self.ser.reset_input_buffer()
        self.buf = bytearray()
        self.frames = []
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
                p = bytes(self.buf[:i])
                del self.buf[:i + 4]
                if p and len(p) % 4 == 0:
                    v = struct.unpack("<%df" % (len(p) // 4), p)
                    if len(v) == len(SEL):
                        v = expand(v)
                        with self.lock:
                            self.frames.append((time.time(), v))

    def send(self, cid, val=None):
        try:
            self.ser.write(pack(cid, val))
            return True
        except Exception:
            return False

    def clear(self):
        with self.lock:
            self.frames = []

    def grab(self):
        with self.lock:
            return list(self.frames)

    def close(self):
        self.stop = True
        self.th.join(timeout=1.0)
        try:
            self.ser.close()
        except Exception:
            pass


def main():
    link = Link(DEV)
    set_vofa_mask(link.ser)
    events = []
    aborted = None
    try:
        link.send(CMD['disable'])
        time.sleep(0.3)
        link.send(CMD['clear_fault'])
        time.sleep(0.2)
        link.send(CMD['get_status'])
        time.sleep(0.4)
        print("起手状态:", link.status)

        link.send(CMD['velkp'], VEL_KP)
        link.send(CMD['velki'], VEL_KI)
        link.send(CMD['opmode'], 1.0)   # 速度模式
        time.sleep(0.2)
        link.send(CMD['velocity'], TARGET)
        time.sleep(0.2)

        print(f"启动无感链: 目标 {TARGET} rps, velPI kp={VEL_KP} ki={VEL_KI}")
        link.clear()
        t0 = time.time()
        link.send(CMD['sl_start'])
        events.append((0.0, "sl_start"))

        last_print = -1.0
        nfo_since = None
        last_hb = 0.0
        while time.time() - t0 < RUN_SECONDS:
            # 心跳 10 Hz 足够 (固件超时 500ms); 高频写会挤占 CDC 带宽
            if time.time() - last_hb >= 0.1:
                link.send(CMD['heartbeat'])
                last_hb = time.time()
            fr = link.grab()
            if fr:
                _, v = fr[-1]
                sl_state = int(round(v[39]))
                iq = v[4]
                fault = v[20]
                if time.time() - t0 - last_print >= 0.25:
                    last_print = time.time() - t0
                    err_enc = wrap_pi(v[25] - v[14]) if sl_state == 4 else float('nan')
                    print(f"[{last_print:5.2f}s] {SL_NAME.get(sl_state, sl_state):8s} "
                          f"vel={v[7]:6.2f} Iq={iq:6.2f} ifhz={v[41]:6.1f} "
                          f"dV={v[42]:+7.1f} hold={v[43]:4.0f} "
                          f"angdiff={v[40]:.3f} flux={v[28]*1e3:.3f} "
                          f"valid={v[29]:.0f} fault={fault:.0f} st={v[44]:.0f} "
                          f"nfoerr={np.degrees(v[27]):+6.1f}° "
                          f"Id={v[3]:+5.2f} Vd={v[12]:+5.2f} Vq={v[13]:+5.2f}")
                if fault != 0:
                    aborted = f"fault={fault:.0f}"
                    break
                if abs(iq) > IQ_HARD_LIMIT:
                    aborted = f"|Iq|={iq:.2f}A 超硬限"
                    break
                if sl_state in (5, 6):
                    aborted = f"状态机 {SL_NAME[sl_state]}"
                    break
                if sl_state == 4:
                    if nfo_since is None:
                        nfo_since = time.time()
                    elif time.time() - nfo_since > 3.0:
                        break
                else:
                    nfo_since = None
            time.sleep(0.01)

        link.send(CMD['sl_abort'])
        time.sleep(0.2)
        link.send(CMD['disable'])
        time.sleep(0.4)
        link.send(CMD['get_status'])
        time.sleep(0.3)
        print("结束状态:", link.status)

        fr = link.grab()
        arr = np.array([v for _, v in fr]) if fr else np.zeros((0, NCH))
        ts = np.array([t for t, _ in fr]) if fr else np.array([])
        print(f"\n样本 {len(arr)}")
        if len(arr):
            states = arr[:, 39]
            for code in sorted(set(int(round(s)) for s in states)):
                mask = np.abs(states - code) < 0.5
                print(f"  状态 {SL_NAME.get(code, code):9s}: {mask.sum():6d} 帧 "
                      f"({100*mask.mean():5.1f}%)")
            nfo = np.abs(states - 4) < 0.5
            if nfo.sum() > 50:
                e = np.abs(wrap_pi(arr[nfo, 25] - arr[nfo, 14]))
                flux = arr[nfo, 28]
                print(f"\nNFO 段 (编码器为真值): 角差中位 {np.median(e):.3f} rad "
                      f"({np.degrees(np.median(e)):.1f}°), 95% "
                      f"{np.percentile(e, 95):.3f} rad, "
                      f"flux {np.median(flux)*1e3:.3f} mWb, "
                      f"vel {np.median(arr[nfo, 7]):.2f} rps")
            out = os.path.join(
                os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                "bench_results")
            os.makedirs(out, exist_ok=True)
            path = os.path.join(out, f"sensorless_{time.strftime('%Y%m%d_%H%M%S')}.csv")
            names = [f"ch{i}" for i in range(NCH)]
            with open(path, "w", newline="", encoding="utf-8-sig") as f:
                w = csv.writer(f)
                w.writerow(["t_s"] + names)
                for i in range(len(arr)):
                    w.writerow([f"{ts[i]-ts[0]:.4f}"] +
                               [f"{x:.6g}" for x in arr[i]])
            print("录波:", path)
        print("\n中止原因:", aborted or "正常完成")
    finally:
        try:
            link.send(CMD['sl_abort'])
            link.send(CMD['disable'])
        except Exception:
            pass
        link.close()


if __name__ == "__main__":
    main()
