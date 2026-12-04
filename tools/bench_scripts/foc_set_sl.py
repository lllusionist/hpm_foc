# -*- coding: utf-8 -*-
"""设置无感状态机单个参数 (对应固件 foc_sensorless_set_param 的 id 0~9).

用途: 调试时把某个判据临时收紧/放宽, 不必重新烧录。
最常用的是 `--no-handover`: 把接管速度容差压到 1.0 rad/s, 使判据永远
不满足 -> 状态机跑满 10 个窗口(5s)后 SL_FAILED, **根本不进 NFO**。
这样可以在零过流风险下采集 I-f 阶段的观测器行为。

固件侧约束: 状态机处于活动态 (ALIGN/I-F/HANDOVER/NFO) 时拒绝改参数,
所以本工具会先发 0x31 中止。

用法:
    python tools/foc_set_sl.py --no-handover        # 锁死接管
    python tools/foc_set_sl.py --restore            # 恢复 31.4159
    python tools/foc_set_sl.py --set 5 31.4159      # 按 id 直接设
    python tools/foc_set_sl.py --read               # 回读关键字段
"""

import argparse
import struct
import sys
import time

try:
    import serial
except ImportError:
    print("缺少 pyserial。请用 C:\\Python314\\python.exe 运行")
    raise SystemExit(2)

# foc_sensorless_set_param 的 id -> USB 命令
ID_CMD = {
    0: 0x32,  # align_current_a
    1: 0x33,  # if_current_a
    2: 0x34,  # if_start_hz
    3: 0x35,  # if_ramp_hz_per_s
    4: 0x36,  # handover_hz
    5: 0x37,  # handover_vel_tol
    6: 0x38,  # if_timeout_ticks
    7: 0x39,  # align_time_s
    8: 0x3C,  # handover_current_a
    9: 0x3D,  # handover_taper_hz
}

CMD_ABORT = 0x31
CMD_DISABLE = 0x22
CMD_STATUS = 0x62

TOL_NORMAL = 31.4159
TOL_BLOCK = 1.0


def pack(cid, val=None):
    b = bytearray(5)
    b[0] = cid & 0xFF
    if val is not None:
        b[1:5] = struct.pack("<f", float(val))
    return bytes(b)


def read_status(ser, seconds=1.0):
    buf = bytearray()
    end = time.time() + seconds
    last = ""
    while time.time() < end:
        d = ser.read(4096)
        if not d:
            continue
        buf += d
        while b"\n" in buf:
            i = buf.index(b"\n")
            line = bytes(buf[:i]).decode("ascii", "ignore").strip()
            del buf[:i + 1]
            if line.startswith("$FOCSW"):
                last = line
    return last


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM23")
    ap.add_argument("--no-handover", action="store_true")
    ap.add_argument("--restore", action="store_true")
    ap.add_argument("--set", nargs=2, action="append",
                    metavar=("ID", "VALUE"),
                    help="可重复: --set 4 40 --set 8 1.0")
    ap.add_argument("--read", action="store_true")
    args = ap.parse_args()

    try:
        ser = serial.Serial(args.port, 115200, timeout=0.05,
                            write_timeout=0.05)
    except Exception as e:
        print("打开串口失败:", e)
        return 1

    try:
        ser.reset_input_buffer()
        ser.write(pack(CMD_ABORT))
        time.sleep(0.15)
        ser.write(pack(CMD_DISABLE))
        time.sleep(0.25)
        ser.write(pack(CMD_STATUS))
        print("状态:", read_status(ser, 0.8))

        if args.read:
            return 0

        jobs = []
        if args.no_handover:
            jobs.append((5, TOL_BLOCK))
        if args.restore:
            jobs.append((5, TOL_NORMAL))
        if args.set:
            for pid, val in args.set:
                jobs.append((int(pid), float(val)))
        if not jobs:
            print("没指定动作, 用 --no-handover / --restore / --set")
            return 0

        for pid, val in jobs:
            if pid not in ID_CMD:
                print("id 必须在 0~9")
                return 1
            ser.write(pack(ID_CMD[pid], val))
            print("id=%d -> %.6g (cmd 0x%02X)" % (pid, val, ID_CMD[pid]))
        time.sleep(0.3)
        print("已下发 (未写 Flash, 掉电恢复默认)")
        return 0
    finally:
        ser.close()


if __name__ == "__main__":
    sys.exit(main())
