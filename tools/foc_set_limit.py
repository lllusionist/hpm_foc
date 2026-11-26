# -*- coding: utf-8 -*-
"""在线设置 dq 软件限流 (0x6B), 用于无感接管调试时把风险压到最低.

背景
----
2026-11-25 离线仿真结论: 接管后唯一的过流通道是"控制角偏差 60~90°";
偏差 <30° 只损失转矩不过流。台架撞 12A 说明偏差已达 60~90°。

因此实测第一步先不动控制逻辑, 只把电流基数压下来:
    current_limit 8A -> 2.5A
这样即使角度跑偏, dq 给定被夹在 2.5A, 相电流峰值约 2.9A, 离 12A 硬门限
还有 4 倍余量, 不会伤板子也不会伤电机。

0x6B 不写 Flash, 掉电或重新上电自动恢复默认 8A。要恢复: `--reset`。

用法:
    python tools/foc_set_limit.py 2.5          # 设为 2.5A
    python tools/foc_set_limit.py --read       # 只回读
    python tools/foc_set_limit.py --reset      # 恢复 8A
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

CMD_SET_CURRENT_LIMIT = 0x6B
CMD_CFG = 0x3E
CMD_STATUS = 0x62
CMD_DISABLE = 0x22

DEFAULT_LIMIT = 8.0


def pack(cid, val=None):
    b = bytearray(5)
    b[0] = cid & 0xFF
    if val is not None:
        b[1:5] = struct.pack("<f", float(val))
    return bytes(b)


def read_lines(ser, seconds=1.0):
    buf = bytearray()
    out = {}
    t_end = time.time() + seconds
    while time.time() < t_end:
        d = ser.read(4096)
        if not d:
            continue
        buf += d
        while b"\n" in buf:
            i = buf.index(b"\n")
            line = bytes(buf[:i]).decode("ascii", "ignore").strip()
            del buf[:i + 1]
            if line.startswith("$FOCSW"):
                out["sw"] = line
            elif line.startswith("$FOCFG"):
                out["cfg"] = line
    return out


def parse_cfg(line):
    kv = {}
    if not line or not line.startswith("$FOCFG"):
        return kv
    for item in line.split(",")[1:]:
        if "=" in item:
            k, _, v = item.partition("=")
            kv[k.strip()] = v.strip()
    return kv


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("value", nargs="?", type=float, default=None,
                    help="目标限流 (A), 0.5 ~ 0.9*protect_over_current")
    ap.add_argument("--port", default="COM23")
    ap.add_argument("--read", action="store_true")
    ap.add_argument("--reset", action="store_true")
    args = ap.parse_args()

    try:
        ser = serial.Serial(args.port, 115200, timeout=0.05,
                            write_timeout=0.05)
    except Exception as e:
        print("打开串口失败:", e)
        print("-> 先关闭 VOFA / foc_scope 等占用该串口的程序")
        return 1

    try:
        ser.reset_input_buffer()
        ser.write(pack(CMD_STATUS))
        ser.write(pack(CMD_CFG))
        got = read_lines(ser, 1.2)
        sw = got.get("sw", "")
        kv = parse_cfg(got.get("cfg", ""))
        if not sw:
            print("没收到状态字, 检查串口/供电")
            return 1
        print("状态:", sw)
        print("当前 CLIM=%s A  (VLIM=%s, OV=%s)" %
              (kv.get("CLIM"), kv.get("VLIM"), kv.get("OV")))

        if args.read or (args.value is None and not args.reset):
            return 0

        if "ARM=1" in sw:
            print("!! 电机使能中, 先失能")
            ser.write(pack(CMD_DISABLE))
            time.sleep(0.3)
            ser.write(pack(CMD_STATUS))
            sw = read_lines(ser, 0.8).get("sw", "")
            if "ARM=1" in sw:
                print("!! 失能失败, 中止")
                return 1

        target = DEFAULT_LIMIT if args.reset else args.value
        ser.write(pack(CMD_SET_CURRENT_LIMIT, target))
        time.sleep(0.3)

        ser.reset_input_buffer()
        ser.write(pack(CMD_CFG))
        kv2 = parse_cfg(read_lines(ser, 1.5).get("cfg", ""))
        newv = kv2.get("CLIM")
        print("写入 %.2f A -> 回读 CLIM=%s A" % (target, newv))
        try:
            ok = abs(float(newv) - min(target, 0.9 * float(kv2.get("OV", 28))))
        except (TypeError, ValueError):
            ok = 1.0
        if ok > 0.05:
            print("!! 回读不一致, 检查固件是否含 0x6B (USB_CMD_SET_CURRENT_LIMIT)")
            return 1
        print("OK: 限流已生效, 未写 Flash (掉电恢复 %.1fA)" % DEFAULT_LIMIT)
        return 0
    finally:
        ser.close()


if __name__ == "__main__":
    sys.exit(main())
