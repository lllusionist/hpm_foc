"""无感闭环长时浸泡测试 (soak test).

与 foc_sensorless_run.py 的区别: 不做逐帧打印/录波, 只定期读状态字,
把 CPU 和 USB 带宽都让给数据流, 用来确认"能连续跑多久不跳闸"。

用法: python foc_sl_soak.py [COM23] [目标rps] [时长s]
"""

import struct
import sys
import threading
import time

import numpy as np
import serial

from foc_scope_mask import SEL, MASK_LO, MASK_HI, expand

DEV = sys.argv[1] if len(sys.argv) > 1 else "COM23"
TARGET = float(sys.argv[2]) if len(sys.argv) > 2 else 8.0
DURATION = float(sys.argv[3]) if len(sys.argv) > 3 else 60.0

TAIL = b"\x00\x00\x80\x7f"
CMD = {"opmode": 0x20, "enable": 0x21, "disable": 0x22,
       "clear_fault": 0x26, "velocity": 0x24, "heartbeat": 0x29,
       "sl_start": 0x30, "sl_abort": 0x31, "get_status": 0x62,
       "velkp": 0x42, "velki": 0x43}


def pack(cid, val=None):
    b = bytearray(5)
    b[0] = cid & 0xFF
    if val is not None:
        b[1:5] = struct.pack("<f", float(val))
    return bytes(b)


def main():
    ser = serial.Serial(DEV, 115200, timeout=0.02, write_timeout=0.02)
    time.sleep(0.3)
    ser.write(struct.pack("<B", 0x64) + struct.pack("<I", MASK_LO))
    ser.write(struct.pack("<B", 0x65) + struct.pack("<I", MASK_HI))
    time.sleep(0.2)
    ser.reset_input_buffer()

    buf = bytearray()
    rows = []
    stop = [False]
    lock = threading.Lock()

    def reader():
        nonlocal buf
        while not stop[0]:
            try:
                d = ser.read(8192)
            except Exception:
                break
            if not d:
                continue
            buf.extend(d)
            while TAIL in buf:
                i = buf.index(TAIL)
                payload = bytes(buf[:i])
                del buf[:i + 4]
                if payload and len(payload) % 4 == 0 and \
                        len(payload) // 4 == len(SEL):
                    v = struct.unpack("<%df" % len(SEL), payload)
                    with lock:
                        rows.append((time.time(), expand(v)))

    threading.Thread(target=reader, daemon=True).start()

    def send(cid, val=None):
        try:
            ser.write(pack(cid, val))
        except Exception:
            pass

    for _ in range(3):
        send(0x31)
        send(0x22)
        send(0x26)
        time.sleep(0.2)
    send(0x20, 1.0)
    time.sleep(0.2)
    send(0x24, TARGET)
    time.sleep(0.2)
    send(0x42, 0.662)
    send(0x43, 20.82)

    with lock:
        rows.clear()
    t0 = time.time()
    send(0x30)

    last_hb = 0.0
    next_report = 2.0
    fault_seen = 0
    while time.time() - t0 < DURATION:
        now = time.time() - t0
        if now - last_hb > 0.1:
            send(0x29)
            last_hb = now
        if now >= next_report:
            next_report += 2.0
            with lock:
                n = len(rows)
                tail = rows[-max(1, min(n, 200)):]
            if not tail:
                print(f"[{now:5.1f}s] 无数据")
                continue
            arr = np.array([r[1] for r in tail])
            st = int(np.median(arr[:, 39]))
            fl = int(np.max(arr[:, 20]))
            fault_seen |= fl
            print(f"[{now:5.1f}s] 总帧{n:5d} st={st} vel={np.median(arr[:, 7]):5.2f}"
                  f" vset={np.median(arr[:, 6]):5.2f} Iq={np.median(arr[:, 4]):5.2f}"
                  f" nfoflux={np.median(arr[:, 28]) * 1e3:5.2f}"
                  f" angErr={np.median(np.abs(arr[:, 27])):5.3f} fault={fl}")
            if fl:
                print("  !! 出现故障, 提前结束")
                break
        time.sleep(0.02)

    send(0x31)
    send(0x22)
    time.sleep(0.3)
    stop[0] = True
    time.sleep(0.1)
    ser.write(bytes([0x66, 0, 0, 0, 0]))
    ser.close()

    with lock:
        arr = np.array([r[1] for r in rows]) if rows else np.zeros((0, 49))
    print(f"\n总样本 {len(arr)}  时长 {time.time() - t0:.1f}s")
    if len(arr):
        nfo = arr[np.abs(arr[:, 39] - 4) < 0.5]
        print(f"NFO 帧 {len(nfo)}  ({100 * len(nfo) / len(arr):.0f}%)")
        if len(nfo) > 10:
            print(f"  vel   中位 {np.median(nfo[:, 7]):.2f} rps "
                  f"范围 [{np.min(nfo[:, 7]):.2f}, {np.max(nfo[:, 7]):.2f}]")
            print(f"  Iq    中位 {np.median(nfo[:, 4]):.2f} A "
                  f"峰峰 {np.ptp(nfo[:, 4]):.2f}")
            print(f"  角差  中位 {np.median(np.abs(nfo[:, 27])):.3f} rad "
                  f"95% {np.percentile(np.abs(nfo[:, 27]), 95):.3f}")
            print(f"  磁链  中位 {np.median(nfo[:, 28]) * 1e3:.3f} mWb")
        print(f"故障码出现: {fault_seen}")


if __name__ == "__main__":
    main()
