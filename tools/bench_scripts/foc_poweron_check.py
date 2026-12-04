# -*- coding: utf-8 -*-
"""上电自检 (清单第 1 步): 不使能, 只读状态, 判断固件/ADC 链路是否就绪.

检查项
------
1. 能否收到 $FOCSW / $FOCFG  -> 串口与固件活着
2. $FOCFG 是否含 VSRC/VERR   -> 是否烧了新固件 (含实测电压路径)
3. 母线电压读数              -> 分压比是否已修正 (24V 系统应读 23~25V,
                                仍读 ~18.3V 说明还是 16:1 的旧固件)
4. 故障码                    -> 应为 0 (FOC_FAULT_ADC 说明上电标定失败)
5. 静止时 Va/Vb/Vc           -> 应接近 0 (PWM 输出关闭)
6. 遥测帧率                  -> 应 ~200fps, 太低说明 USB 或掩码有问题

注意: 运行前请关闭 VOFA / foc_scope 等占用同一串口的程序。

用法:
    C:\\Python314\\python.exe tools\\foc_poweron_check.py
    C:\\Python314\\python.exe tools\\foc_poweron_check.py COM23 --vbus 24
"""

import argparse
import struct
import sys
import time

import numpy as np

try:
    import serial
    import serial.tools.list_ports as list_ports
except ImportError:
    print("缺少 pyserial。请用 C:\\Python314\\python.exe 运行, 或 pip install pyserial")
    raise SystemExit(2)

CMD_STATUS = 0x62
CMD_CONFIG = 0x3E
CMD_VOFA_LO = 0x64
CMD_VOFA_HI = 0x65

# 自检只需要这几路: Vbus, Va/Vb/Vc, 故障码, NFO 诊断, vsrc
SEL = [9, 17, 18, 19, 20, 27, 28, 29, 49, 50]
FULL_NCH = 53
CH_VBUS, CH_VA, CH_VB, CH_VC, CH_FAULT = 9, 17, 18, 19, 20
CH_VERR, CH_VSRC = 49, 50

MASK_LO = sum(1 << c for c in SEL if c < 32)
MASK_HI = sum(1 << (c - 32) for c in SEL if c >= 32)
TAIL = b"\x00\x00\x80\x7f"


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


def pick_port(name):
    if name:
        return name
    cands = [p.device for p in list_ports.comports()
             if "USB" in (p.description or "") and "JLink" not in (p.description or "")]
    if len(cands) == 1:
        return cands[0]
    if cands:
        print("检测到多个候选串口:", ", ".join(cands))
        print("请用参数指定, 例如: foc_poweron_check.py", cands[0])
        raise SystemExit(2)
    print("没找到 USB 串口。可用端口:")
    for p in list_ports.comports():
        print("  ", p.device, "|", p.description)
    raise SystemExit(2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default=None)
    ap.add_argument("--vbus", type=float, default=24.0,
                    help="母线标称电压 (V), 用于判定分压比 (默认 24)")
    ap.add_argument("--seconds", type=float, default=2.0)
    args = ap.parse_args()

    port = pick_port(args.port)
    print("=== 上电自检 ===")
    print("串口:", port)
    try:
        ser = serial.Serial(port, 115200, timeout=0.05, write_timeout=0.05)
    except Exception as e:
        print("打开串口失败:", e)
        print("-> 请先关闭 VOFA / foc_scope 等占用该串口的程序")
        return 1

    ser.reset_input_buffer()
    results = []

    def add(ok, name, detail):
        results.append((ok, name, detail))
        tag = {True: "[PASS]", False: "[FAIL]", None: "[WARN]"}[ok]
        print("%-6s %-16s %s" % (tag, name, detail))

    buf = bytearray()
    lines = {}
    frames = []
    n_payload = {}

    try:
        ser.write(pack(CMD_STATUS))
        ser.write(pack(CMD_CONFIG))
        t_end = time.time() + 1.2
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
                    lines["sw"] = line
                elif line.startswith("$FOCFG"):
                    lines["cfg"] = line

        add("sw" in lines, "固件应答", lines.get("sw", "没收到 $FOCSW"))

        cfg = lines.get("cfg", "")
        kv = {}
        if cfg.startswith("$FOCFG"):
            for item in cfg.split(",")[1:]:
                if "=" in item:
                    k, _, v = item.partition("=")
                    kv[k.strip()] = v.strip()
        if cfg:
            print("       $FOCFG:", cfg[:220])
        has_vsrc = "VSRC" in kv
        add(has_vsrc, "固件版本",
            ("含 VSRC/VERR (新固件)" if has_vsrc
             else "缺 VSRC 字段 -> 仍是旧固件, 需要烧 10:41 的 SES 产物"))
        if has_vsrc:
            print("       LAM=%s VSRC=%s VERR=%s PROF=%s" %
                  (kv.get("LAM"), kv.get("VSRC"), kv.get("VERR"), kv.get("PROF")))

        # 设掩码后清掉切换瞬间的错位帧
        ser.write(pack_u32(CMD_VOFA_LO, MASK_LO))
        ser.write(pack_u32(CMD_VOFA_HI, MASK_HI))
        time.sleep(0.25)
        buf.clear()
        ser.reset_input_buffer()

        t_end = time.time() + args.seconds
        while time.time() < t_end:
            d = ser.read(4096)
            if not d:
                continue
            buf += d
            while TAIL in buf:
                i = buf.index(TAIL)
                payload = bytes(buf[:i])
                del buf[:i + 4]
                if not payload or len(payload) % 4:
                    continue
                v = struct.unpack("<%df" % (len(payload) // 4), payload)
                if len(v) == len(SEL):
                    full = [float("nan")] * FULL_NCH
                    for k, ch in enumerate(SEL):
                        full[ch] = v[k]
                    frames.append(tuple(full))
                elif len(v) >= 8:
                    # 整帧: 新固件 51, 旧固件 39/46/49。通道是追加式的,
                    # 前面的索引一致, 所以 Vbus/Va/fault 这些都能直接取。
                    n_payload[len(v)] = n_payload.get(len(v), 0) + 1
                    frames.append(v)

        fps = len(frames) / args.seconds if args.seconds else 0.0
        add(fps >= 100, "遥测帧率", "%.1f fps (%d 帧 / %.1fs)" %
            (fps, len(frames), args.seconds))

        if n_payload:
            print("       帧长分布:", ", ".join("%d 通道 x%d" % (k, v)
                                              for k, v in sorted(n_payload.items())))
        if not frames:
            add(False, "母线电压", "没有遥测帧, 无法判断")
        else:
            # 只保留众数长度的帧, 避免不同固件/错位帧混在一起
            mode_len = max(n_payload, key=n_payload.get) if n_payload else len(frames[0])
            frames = [f for f in frames if len(f) == mode_len]
            arr = np.array(frames)
            # 新布局 ch9 = Vbus; 旧固件 (<= 8 通道) 的 ch0 才是母线
            vch = CH_VBUS if mode_len > CH_VBUS else 0
            vbus = np.nanmedian(arr[:, vch])
            lo, hi = args.vbus * 0.95, args.vbus * 1.06
            if lo <= vbus <= hi:
                add(True, "母线电压", "%.2f V (ch%d, 标称 %.1f)" %
                    (vbus, vch, args.vbus))
            elif args.vbus * 0.72 <= vbus <= args.vbus * 0.82:
                add(False, "母线电压", "%.2f V (ch%d) <- 偏低约 24%%, 分压比仍是 16" %
                    (vbus, vch))
            else:
                add(None, "母线电压", "%.2f V (ch%d, 标称 %.1f, 检查实际母线/分压)" %
                    (vbus, vch, args.vbus))

            if mode_len > CH_FAULT:
                fault = int(np.nanmax(arr[:, CH_FAULT]))
                hint = ""
                if fault & 0x01:
                    hint += " 相过流(5kHz)"
                if fault & 0x08:
                    hint += " ADC/上电标定"
                if fault & 0x20:
                    hint += " 相过流(ISR)"
                if fault & 0x80:
                    hint += " 无感失锁"
                add(fault == 0, "故障码", "0x%04X%s" % (fault, hint))
            else:
                add(None, "故障码", "旧固件无该通道")

            if mode_len > CH_VC:
                va = np.nanmedian(arr[:, CH_VA])
                vb = np.nanmedian(arr[:, CH_VB])
                vc = np.nanmedian(arr[:, CH_VC])
                ok = max(abs(va), abs(vb), abs(vc)) < 2.0
                add(ok, "静止相电压",
                    "Va=%.2f Vb=%.2f Vc=%.2f V (应≈0)" % (va, vb, vc))
            else:
                add(None, "静止相电压", "旧固件无相电压通道 (仅 %d ch)" % mode_len)

            if has_vsrc:
                vsrc = int(np.nanmax(arr[:, CH_VSRC]))
                add(vsrc == 0, "观测器电压源",
                    "%d (%s)" % (vsrc, "占空比重建, 符合默认" if vsrc == 0
                                  else "实测相电压, 非默认状态"))

    finally:
        ser.close()

    n_fail = sum(1 for ok, _, _ in results if ok is False)
    print()
    if n_fail == 0:
        print("结论: 自检通过, 可以进入第 2 步 (有感 3 rps 基线回归)")
        return 0
    print("结论: %d 项未通过, 先按上面的提示排查, 不要急着跑 NFO" % n_fail)
    return 1


if __name__ == "__main__":
    sys.exit(main())
