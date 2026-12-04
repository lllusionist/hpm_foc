# -*- coding: utf-8 -*-
"""取回 20kHz 环形录波并做逐拍分析.

固件侧 (见 foc.h FOC_TRACE_*):
    进 SL_NFO 时自动 arm，循环保存最近 1500 拍 (75 ms)，关断时冻结。
    也可先发 0x6C 手动 arm (抓 I-f 等非接管场景)。
    0x6D 触发上传，头部 NCH 给出通道数，后接原始 float。

通道依次为:
    0 控制角 sl_angle (rad)      1 NFO 相位 (rad)
    2 编码器相位 (rad)           3 i_alpha (A)
    4 i_beta (A)                 5 观测器输入 v_alpha (V)
    6 观测器输入 v_beta (V)      7 nfo_phase_vel (rad/s)
    8 速度反馈滤波 (rad/s)       9 失锁判定转速 (rad/s)
   10 估计磁链幅值 (Wb)         11 连续失效拍数

为什么需要它: 200Hz 遥测在接管后 145ms 只有 29 个点, 而观测器自激的时间
尺度是几拍。台架已知"编码器稳在 8rps 而 nfo_phase_vel 在 409~1081 振荡",
但看不到哪一拍开始发散 —— 本工具就是把那一拍找出来。

用法:
    python tools/foc_trace_dump.py                # 取回 + 摘要
    python tools/foc_trace_dump.py --csv          # 另存 CSV
    python tools/foc_trace_dump.py --phase-csv phase.csv  # 导出三相电流供上位机回放
    python tools/foc_trace_dump.py --arm          # 先手动 arm 再等 N 秒取回
"""

import argparse
import math
import os
import struct
import sys
import time

try:
    import serial
    import numpy as np
except ImportError:
    print("缺少 pyserial/numpy。请用 C:\\Python314\\python.exe 运行")
    raise SystemExit(2)

CMD_TRACE_ARM = 0x6C
CMD_TRACE_DUMP = 0x6D

CH_NAME = ["控制角", "NFO相位", "编码器相位", "iα", "iβ", "vα", "vβ",
           "NFO电角速度", "NFO速度反馈滤波", "NFO失锁判定转速",
           "NFO磁链幅值", "NFO连续失效"]
CH_UNIT = ["rad", "rad", "rad", "A", "A", "V", "V", "rad/s", "rad/s",
           "rad/s", "Wb", "ticks"]


def pack(cid, val=None):
    b = bytearray(5)
    b[0] = cid & 0xFF
    if val is not None:
        b[1:5] = struct.pack("<f", float(val))
    return bytes(b)


def wrap(x):
    return (x + math.pi) % (2.0 * math.pi) - math.pi


def fetch(ser, timeout=8.0):
    """请求一帧录波，返回采样率和按时间排序的数据。"""
    ser.reset_input_buffer()
    ser.write(pack(CMD_TRACE_DUMP))
    buf = bytearray()
    t_end = time.time() + timeout
    # 1) 找到 ASCII 头
    hdr_start = -1
    hdr_end = -1
    while time.time() < t_end:
        d = ser.read(4096)
        if d:
            buf += d
            if hdr_start < 0:
                hdr_start = buf.find(b"$TRACE,FS=")
            if hdr_start >= 0:
                hdr_end = buf.find(b"\n", hdr_start)
            if hdr_end >= 0:
                break
    if hdr_start < 0 or hdr_end < 0:
        print("没收到 $TRACE 头")
        return None
    hdr = bytes(buf[hdr_start:hdr_end]).decode("ascii", "ignore").strip()
    if not hdr.startswith("$TRACE"):
        print("头部异常:", hdr[:80])
        return None
    kv = {}
    for item in hdr.split(",")[1:]:
        if "=" in item:
            k, _, v = item.partition("=")
            try:
                kv[k] = int(float(v))
            except ValueError:
                kv[k] = 0
    n = kv.get("N", 0)
    nch = kv.get("NCH", 8)
    fs = kv.get("FS", 20000)
    start = kv.get("START", 0)
    need = n * nch * 4
    print("头: %s  -> %d 拍 x %d 通道, %.1f ms @ %d Hz"
          % (hdr, n, nch, 1000.0 * n / fs, fs))
    if n == 0:
        print("!! 缓冲区是空的: 是不是还没进 NFO / 没发 0x6C arm?")
        return None

    # 2) 收二进制
    data = bytearray(buf[hdr_end + 1:])
    while len(data) < need and time.time() < t_end:
        d = ser.read(min(8192, need - len(data)))
        if d:
            data += d
    if len(data) < need:
        print("数据不全: %d / %d 字节" % (len(data), need))
        return None
    arr = np.frombuffer(bytes(data[:need]), dtype="<f4").reshape(n, nch)
    # 缓冲区是环形的: START 指向"最旧样本", roll 回来才是时间顺序
    if start:
        arr = np.roll(arr, -start, axis=0)
        print("环形缓冲: 起点 %d, 已 roll 回时间顺序" % start)
    return fs, arr


def analyse(fs, arr, csv_path=None):
    n = len(arr)
    dt = 1.0 / fs
    t = np.arange(n) / fs * 1e3   # ms
    ctrl, nfo, enc = arr[:, 0], arr[:, 1], arr[:, 2]
    ia, ib = arr[:, 3], arr[:, 4]
    va, vb = arr[:, 5], arr[:, 6]
    nvel = arr[:, 7]

    eps = np.degrees(wrap(ctrl - enc))     # 控制角 - 转子真值
    nerr = np.degrees(wrap(nfo - enc))     # 观测器 - 转子真值
    imag = np.hypot(ia, ib)
    vmag = np.hypot(va, vb)

    # 控制角每拍增量 (去掉卷绕)
    dctrl = np.degrees(wrap(np.diff(ctrl)))
    dnfo = np.degrees(wrap(np.diff(nfo)))

    print("\n--- 摘要 (%d 拍, %.1f ms) ---" % (n, n * dt * 1e3))
    print("控制角-编码器 : %+7.1f°  范围 %+7.1f ~ %+7.1f  每拍最大跳变 %.2f°"
          % (eps.mean(), eps.min(), eps.max(), np.abs(dctrl).max()))
    print("NFO-编码器    : %+7.1f°  范围 %+7.1f ~ %+7.1f  每拍最大跳变 %.2f°"
          % (nerr.mean(), nerr.min(), nerr.max(), np.abs(dnfo).max()))
    print("电流幅值      : %.2f A  范围 %.2f ~ %.2f" %
          (imag.mean(), imag.min(), imag.max()))
    print("电压幅值      : %.3f V  范围 %.3f ~ %.3f" %
          (vmag.mean(), vmag.min(), vmag.max()))
    print("NFO 电角速度  : %.0f rad/s (%.2f rps)  范围 %.0f ~ %.0f  std %.0f"
          % (nvel.mean(), nvel.mean() / (2 * math.pi * 14),
             nvel.min(), nvel.max(), nvel.std()))
    if arr.shape[1] > 8:
        filtered_speed = arr[:, 8]
        print("控制用滤波速度: %.0f rad/s 范围 %.0f ~ %.0f  std %.0f"
              % (filtered_speed.mean(), filtered_speed.min(),
                 filtered_speed.max(), filtered_speed.std()))
    if arr.shape[1] > 11:
        print("失锁判定转速: %.1f ~ %.1f Hz，磁链 %.3f ~ %.3f mWb，连续失效 %d 拍"
              % (arr[:, 9].min() / math.tau, arr[:, 9].max() / math.tau,
                 1e3 * arr[:, 10].min(), 1e3 * arr[:, 10].max(), arr[:, 11].max()))

    # 找"最大跳变"那一拍 —— 发散起点通常就是它
    if len(dctrl):
        k = int(np.argmax(np.abs(dctrl)))
        print("\n控制角最大跳变发生在第 %d 拍 (t=%.2f ms): %.2f°"
              % (k + 1, t[k + 1], dctrl[k]))
        lo = max(0, k - 3)
        hi = min(n, k + 4)
        print("  前后逐拍:")
        print("  %6s %10s %10s %10s %9s %9s %9s %10s"
              % ("拍", "控制角°", "NFO°", "编码器°", "eps°", "nfoerr°", "|i|A",
                 "nvel"))
        for j in range(lo, hi):
            print("  %6d %10.2f %10.2f %10.2f %9.1f %9.1f %9.2f %10.0f"
                  % (j, math.degrees(ctrl[j]), math.degrees(nfo[j]),
                     math.degrees(enc[j]), eps[j], nerr[j], imag[j],
                     nvel[j]))

    if csv_path:
        hdr = "t_ms," + ",".join(
            "%s_%s" % (CH_NAME[i], CH_UNIT[i].replace("/", "per"))
            for i in range(arr.shape[1]))
        np.savetxt(csv_path, np.column_stack([t, arr]), delimiter=",",
                   header=hdr, comments="", fmt="%.6g")
        print("\nCSV:", csv_path)
    return dict(eps=eps, nerr=nerr, imag=imag, nvel=nvel, dctrl=dctrl, t=t)


def export_phase_csv(path, fs, samples):
    """按 FOC Scope 的前三个波形通道导出板内原速率录波。"""
    time_s = np.arange(len(samples)) / fs
    ia = samples[:, 3]
    beta_component = (math.sqrt(3.0) / 2.0) * samples[:, 4]
    ib = -0.5 * ia + beta_component
    ic = -0.5 * ia - beta_component
    with open(path, 'w', encoding='utf-8', newline='') as stream:
        stream.write(f'# 采样率: {fs:g} Hz\n')
        stream.write('# Ia 为板内采样；Ib、Ic 按固件的 Clarke 变换和三相电流和为零重建\n')
        np.savetxt(stream, np.column_stack((time_s, ia, ib, ic)),
                   delimiter=',', header='t_s,Ia,Ib,Ic', comments='', fmt='%.9g')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM23")
    ap.add_argument("--csv", action="store_true")
    ap.add_argument("--phase-csv", metavar="PATH",
                    help="导出板内高速电流波形，可在 FOC Scope 中回放")
    ap.add_argument("--arm", action="store_true",
                    help="先发 0x6C 手动 arm, 等 --wait 秒后再取")
    ap.add_argument("--wait", type=float, default=2.0)
    args = ap.parse_args()

    try:
        ser = serial.Serial(args.port, 115200, timeout=0.1,
                            write_timeout=0.05)
    except Exception as e:
        print("打开串口失败:", e)
        return 1
    try:
        if args.arm:
            ser.write(pack(CMD_TRACE_ARM))
            print("已 arm, 等 %.1fs ..." % args.wait)
            time.sleep(args.wait)

        got = fetch(ser)
        if got is None:
            return 1
        fs, arr = got
        if args.phase_csv:
            export_phase_csv(args.phase_csv, fs, arr)
            print("三相电流回放 CSV:", args.phase_csv)
        out = None
        if args.csv:
            d = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                             "bench_results")
            os.makedirs(d, exist_ok=True)
            out = os.path.join(
                d, "trace_%s.csv" % time.strftime("%Y%m%d_%H%M%S"))
        analyse(fs, arr, out)
        return 0
    finally:
        ser.close()


if __name__ == "__main__":
    sys.exit(main())
