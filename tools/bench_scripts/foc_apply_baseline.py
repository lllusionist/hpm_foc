# -*- coding: utf-8 -*-
"""烧录后一次性写入基线参数并保存到 Flash (免重烧).

为什么需要这一步
----------------
固件里改的默认值只在 **Flash 无有效配置时** 才生效。板子的 Flash 里存着
早期配置 (CRC 有效), 新固件启动会直接加载它 —— 台架实测:
    $FOCFG 里 VELKP=3.31 / VELKI=104.1, 而固件默认已是 0.66 / 20.8。
同时磁链仍是被证明偏低的 0.68635 mWb (实测 0.836)。

不要用 0x3B (RESET_ALL_CONFIG): 它会把标定好的 R/L/λ 一起清掉。
本脚本用在线命令逐项改, 再 0x3F 保存, 标定值不受影响。

写入内容
--------
    0x42 VELKP     0.66      (5210 按 J≈2e-5 整定, 原 3.31 会 70Hz 自激)
    0x43 VELKI     20.8      (保持 Ki/Kp = 31.45)
    0x69 LAM       0.836     mWb (离线反算的实测磁链; 原 0.686 让 valid 恒 0)

用法:
    C:\\Python314\\python.exe tools\\foc_apply_baseline.py COM23
    ... --dry      # 只回读当前值, 不写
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

CMD_VELKP = 0x42
CMD_VELKI = 0x43
CMD_LAM = 0x69
CMD_SAVE = 0x3F
CMD_CFG = 0x3E
CMD_STATUS = 0x62
CMD_DISABLE = 0x22

TARGET = {"VELKP": 0.66, "VELKI": 20.8, "LAM": 0.836e-3}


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
    ap.add_argument("port", nargs="?", default="COM23")
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args()

    try:
        ser = serial.Serial(args.port, 115200, timeout=0.05, write_timeout=0.05)
    except Exception as e:
        print("打开串口失败:", e)
        print("-> 先关闭 VOFA / foc_scope 等占用该串口的程序")
        return 1

    try:
        ser.reset_input_buffer()
        ser.write(pack(CMD_STATUS))
        ser.write(pack(CMD_CFG))
        got = read_lines(ser, 1.0)
        sw = got.get("sw", "")
        kv = parse_cfg(got.get("cfg", ""))

        if "ERRORS=0x0000" not in sw and "ERRORS=0x" not in sw:
            print("没收到有效状态字:", sw)
            return 1
        arm = "ARM=1" in sw
        print("状态:", sw)
        print("当前: VELKP=%s VELKI=%s LAM=%s VSRC=%s" %
              (kv.get("VELKP"), kv.get("VELKI"), kv.get("LAM"), kv.get("VSRC")))

        if "VSRC" not in kv:
            print("!! 仍是旧固件 (无 VSRC 字段), 先烧 10:41 的产物")
            return 1

        if args.dry:
            print("(--dry) 不写入")
            return 0

        if arm:
            print("!! 电机处于使能状态, 拒绝改参数。先发 0x22 失能")
            return 1

        print("写入基线参数 ...")
        ser.write(pack(CMD_DISABLE))
        time.sleep(0.2)
        ser.write(pack(CMD_VELKP, TARGET["VELKP"]))
        ser.write(pack(CMD_VELKI, TARGET["VELKI"]))
        ser.write(pack(CMD_LAM, TARGET["LAM"] * 1e3))  # 0x69 单位 mWb
        time.sleep(0.3)
        ser.write(pack(CMD_SAVE))
        # Flash 擦写要几百 ms, 期间固件不响应 ASCII 查询; 太短会回读不到
        time.sleep(1.5)

        ser.write(pack(CMD_CFG))
        kv2 = parse_cfg(read_lines(ser, 2.0).get("cfg", ""))
        print("回读: VELKP=%s VELKI=%s LAM=%s" %
              (kv2.get("VELKP"), kv2.get("VELKI"), kv2.get("LAM")))

        ok = True
        for key, want in (("VELKP", TARGET["VELKP"]),
                          ("VELKI", TARGET["VELKI"]),
                          ("LAM", TARGET["LAM"])):
            got_v = kv2.get(key)
            if got_v is None:
                ok = False
                print("  [FAIL] %s 读不到" % key)
                continue
            err = abs(float(got_v) - want) / max(abs(want), 1e-12)
            tag = "[PASS]" if err < 0.02 else "[FAIL]"
            if err >= 0.02:
                ok = False
            print("  %s %-6s 目标 %.6g 实际 %s (误差 %.1f%%)"
                  % (tag, key, want, got_v, err * 100))

        if ok:
            print("\n基线已写入并保存。下一步: 有感 3 rps 基线回归")
            print("  注意 Vbus 应读 ~24.3V (16:1)。若仍显示 31.9V, 固件没烧对。")
            return 0
        print("\n写入未完全生效, 检查是否被 Flash 旧配置覆盖")
        return 1
    finally:
        ser.close()


if __name__ == "__main__":
    sys.exit(main())
