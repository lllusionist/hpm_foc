# -*- coding: utf-8 -*-
"""在线标定死区补偿 (0x6A), 用观测器角度误差当过零判据.

原理
----
观测器吃的是"补偿前 duty 反算的参考电压"; 物理端电压 = 参考 + 补偿 - 真实死区。
补偿量恰好抵消真实死区时, 两者一致, 观测器角度误差的**均值**趋于 0;
补偿偏多/偏少都会留下一个与电流符号同相的方波误差, 在观测器里积成
固定角度偏差。

离线标定 (tools/foc_nfo_noise_sweep.py) 给出的定量关系:
    每 0.04V 残余死区误差 -> 约 +6.5° 观测器角度偏差
    台架 I-f 实测 nfoerr 均值 +9.5°  =>  残余误差约 0.055V
固件当前 dead_comp = PWM_DEAD_TIME_NS(0) + 140 = 140ns, 对应 0.067V。

做法
----
锁死接管判据 (handover_vel_tol=1.0) -> 状态机在 HANDOVER 停留 5s, 期间
转子稳定同步、**永远不进 NFO、零过流风险**。在这个窗口里每 0.5s 改一次
dead_comp_ns, 采 nfoerr 均值, 找过零点。

用法:
    python tools/foc_dead_calib.py                 # 默认扫 8 个点
    python tools/foc_dead_calib.py --ramp 30       # 更快升频(升频段更短)
"""

import argparse
import struct
import sys
import time

try:
    import serial
    import numpy as np
except ImportError:
    print("缺少 pyserial/numpy。请用 C:\\Python314\\python.exe 运行")
    raise SystemExit(2)

from foc_scope_mask import SEL, MASK_LO, MASK_HI, expand

TAIL = b"\x00\x00\x80\x7f"

CMD = {
    "sl_start": 0x30, "sl_abort": 0x31, "heartbeat": 0x29,
    "disable": 0x22, "clear_fault": 0x26, "get_status": 0x62,
    "dead_ns": 0x6A, "opmode": 0x20,
}
CMD_SL_TOL = 0x37      # id 5 handover_vel_tol
CMD_SL_RAMP = 0x35     # id 3 if_ramp_hz_per_s
DEAD_DEFAULT = 140.0


def pack(cid, val=None):
    b = bytearray(5)
    b[0] = cid & 0xFF
    if val is not None:
        b[1:5] = struct.pack("<f", float(val))
    return bytes(b)


def pack_u32(cid, bits):
    b = bytearray(5)
    b[0] = cid & 0xFF
    b[1:5] = struct.pack("<I", bits & 0xFFFFFFFF)
    return bytes(b)


class Link:
    def __init__(self, dev):
        self.ser = serial.Serial(dev, 115200, timeout=0.1,
                                 write_timeout=0.05)
        self.ser.reset_input_buffer()
        self.buf = bytearray()
        self.frames = []
        self.status = None

    def send(self, cid, val=None):
        try:
            self.ser.write(pack(cid, val))
        except Exception:
            pass

    def send_u32(self, cid, bits):
        try:
            self.ser.write(pack_u32(cid, bits))
        except Exception:
            pass

    def poll(self):
        """非阻塞读, 把新帧追加到 self.frames."""
        try:
            d = self.ser.read(8192)
        except Exception:
            return
        if not d:
            return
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
                    self.frames.append(expand(v))


def std_stats(rows, ch):
    a = np.array([r[ch] for r in rows], dtype=float)
    a = a[np.isfinite(a)]
    if len(a) == 0:
        return float("nan"), float("nan")
    return float(a.mean()), float(a.std())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM23")
    ap.add_argument("--ramp", type=float, default=25.0)
    ap.add_argument("--dwell", type=float, default=1.15,
                    help="每个死区点的停留时间 s (HANDOVER 窗口共 5.5s)")
    ap.add_argument("--points", type=str,
                    default="0,100,200,350",
                    help="逗号分隔的死区补偿点 (ns)")
    args = ap.parse_args()

    points = [float(x) for x in args.points.split(",") if x.strip()]

    link = Link(args.port)
    results = []
    try:
        link.send_u32(0x64, MASK_LO)
        link.send_u32(0x65, MASK_HI)
        link.send(CMD["sl_abort"])
        time.sleep(0.15)
        link.send(CMD["disable"])
        time.sleep(0.25)
        link.send(CMD["clear_fault"])
        time.sleep(0.15)
        # 锁死接管判据 + 加快升频
        link.send(CMD_SL_TOL, 1.0)
        link.send(CMD_SL_RAMP, args.ramp)
        link.send(CMD["opmode"], 1.0)
        time.sleep(0.2)
        link.send(CMD["get_status"])
        time.sleep(0.3)

        print("锁死接管 (tol=1.0), 升频 %.0f Hz/s, 每点 %.2fs, %d 个死区点"
              % (args.ramp, args.dwell, len(points)))
        link.frames = []
        t0 = time.time()
        link.send(CMD["sl_start"])
        last_hb = 0.0
        waited = 0.0

        # 等进入 HANDOVER (state==3)
        while time.time() - t0 < 30.0:
            if time.time() - last_hb > 0.1:
                link.send(CMD["heartbeat"])
                last_hb = time.time()
            link.poll()
            if link.frames:
                st = int(round(link.frames[-1][39]))
                if st == 3:
                    break
                if st in (5, 6) or link.frames[-1][20] != 0:
                    print("!! 状态机异常提前结束: state=%d fault=%.0f"
                          % (st, link.frames[-1][20]))
                    return 1
            time.sleep(0.02)
        else:
            print("!! 30s 内没进入 HANDOVER")
            return 1
        print("已进入 HANDOVER, 开始扫死区 (%d 点 x %.2fs)"
              % (len(points), args.dwell))

        for ns in points:
            link.send(CMD["dead_ns"], ns)
            time.sleep(0.12)            # 让新补偿生效
            seg = []
            t_seg = time.time()
            while time.time() - t_seg < args.dwell:
                if time.time() - last_hb > 0.1:
                    link.send(CMD["heartbeat"])
                    last_hb = time.time()
                link.poll()
                if link.frames:
                    # 必须收下缓冲区里**所有**帧: 原实现只取最后一帧就清空,
                    # 而 poll() 的 read(8192) 一带就是一批, 结果 1.15s 只留下
                    # 不到 3 帧 (实测), 统计毫无意义.
                    for f in link.frames:
                        if abs(f[39] - 3) < 0.5:
                            seg.append(f)
                    link.frames = []
                time.sleep(0.004)
            # 丢掉前 30% (补偿切换的过渡), 只用后半段
            n0 = int(len(seg) * 0.3)
            use = seg[n0:]
            if len(use) < 3:
                results.append((ns, float("nan"), float("nan"),
                                float("nan"), float("nan"), len(use)))
                continue
            e = np.degrees(np.array([r[27] for r in use]))
            fl = np.array([r[28] for r in use]) * 1e3
            iq = np.array([r[4] for r in use])
            results.append((ns, e.mean(), e.std(), fl.mean(), fl.std(),
                            float(iq.mean())))
            print("  dead=%6.0fns  nfoerr %+6.2f° ±%5.2f  flux %.3f±%.3f  "
                  "Iq %.2f  (n=%d)" % (ns, e.mean(), e.std(), fl.mean(),
                                       fl.std(), iq.mean(), len(use)))

        link.send(CMD["sl_abort"])
        time.sleep(0.15)
        link.send(CMD["disable"])
        time.sleep(0.2)
        link.send(CMD["dead_ns"], DEAD_DEFAULT)

        print("\n=== 汇总 ===")
        print("%10s %11s %11s %10s" % ("dead_ns", "nfoerr均值°", "nfoerr std°",
                                       "flux均值"))
        ok = [r for r in results if np.isfinite(r[1])]
        for ns, m, e, fm, fs, iq in results:
            print("%10.0f %11s %11s %10s" % (
                ns, "%.2f" % m if np.isfinite(m) else "-",
                "%.2f" % e if np.isfinite(e) else "-",
                "%.3f" % fm if np.isfinite(fm) else "-"))
        if len(ok) >= 2:
            # 线性插值找过零点
            ok.sort(key=lambda r: r[0])
            z = None
            for i in range(len(ok) - 1):
                a, b = ok[i], ok[i + 1]
                if a[1] == 0.0:
                    z = a[0]
                    break
                if (a[1] > 0) != (b[1] > 0):
                    z = a[0] + (b[0] - a[0]) * (0 - a[1]) / (b[1] - a[1])
                    break
            best = min(ok, key=lambda r: abs(r[1]))
            print("\n最接近零点: dead=%.0fns -> nfoerr %+.2f°" %
                  (best[0], best[1]))
            if z is not None:
                print("线性插值过零点: dead≈%.0f ns  <- 建议写入这个值"
                      % z)
            print("当前固件默认 140ns")
        return 0
    finally:
        try:
            link.send(CMD["sl_abort"])
            link.send(CMD["disable"])
            link.send(CMD["dead_ns"], DEAD_DEFAULT)
            link.send(CMD_SL_TOL, 31.4159)
            link.send(CMD_SL_RAMP, 8.0)
        except Exception:
            pass
        try:
            link.ser.close()
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main())
