"""跳闸瞬间的现场快照读取工具.

背景: 无感 I-f 升到 80Hz 附近会稳定撞相过流 (fault=0x21), 而 200Hz 遥测
只能看到"跳闸之后"。固件在 40kHz ISR 里把越限那一拍的三相电流、dq 电流、
输出电压、PI 积分都锁存到 phase_trip, 通过 0x62 状态字 (OCIA/OCIB/OCIC...)
和任务层打印 (abc= / loop:) 输出。

用法: python foc_oc_snapshot.py [COM23] [目标rps]
"""

import struct
import sys
import threading
import time

import serial

DEV = sys.argv[1] if len(sys.argv) > 1 else "COM23"
TARGET = float(sys.argv[2]) if len(sys.argv) > 2 else 8.0
TAIL = b"\x00\x00\x80\x7f"
# 只上传跳闸判定需要的几路 (掩码)。全 51 通道会撑爆 CDC, 一帧都收不到。
SEL = [3, 4, 5, 7, 20]          # Id, Iq, Iq_set, vel, fault
NCH = len(SEL)
CH_FAULT = SEL.index(20)
MASK_LO = sum(1 << c for c in SEL if c < 32)
MASK_HI = sum(1 << (c - 32) for c in SEL if c >= 32)


def pack(cmd, value=None):
    b = bytearray(5)
    b[0] = cmd & 0xFF
    if value is not None:
        b[1:5] = struct.pack("<f", float(value))
    return bytes(b)


def main():
    ser = serial.Serial(DEV, 115200, timeout=0.05, write_timeout=0.05)
    time.sleep(0.3)
    ser.reset_input_buffer()

    buf = bytearray()
    frames = []
    stop = [False]

    def reader():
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
                if payload and len(payload) % 4 == 0:
                    vals = struct.unpack("<%df" % (len(payload) // 4), payload)
                    if len(vals) == NCH:
                        frames.append(vals)

    threading.Thread(target=reader, daemon=True).start()

    def send(cmd, value=None):
        try:
            ser.write(pack(cmd, value))
        except Exception:
            pass

    def send_u32(cmd, value):
        try:
            b = bytearray(5)
            b[0] = cmd & 0xFF
            b[1:5] = struct.pack("<I", int(value) & 0xFFFFFFFF)
            ser.write(bytes(b))
        except Exception:
            pass

    send_u32(0x64, MASK_LO)
    send_u32(0x65, MASK_HI)
    time.sleep(0.3)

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

    frames.clear()
    t0 = time.time()
    send(0x30)

    tripped = False
    while time.time() - t0 < 25.0:
        send(0x29)
        time.sleep(0.05)
        if frames and frames[-1][CH_FAULT] != 0.0:
            tripped = True
            break

    print("trip=%s  t=%.2fs" % (tripped, time.time() - t0))
    if tripped:
        # 必须先停读线程, 否则状态字会被并发读走
        stop[0] = True
        time.sleep(0.15)
        ser.reset_input_buffer()
        send(0x3E)  # 配置行: 含过流快照 OCIA/OCIB/OCIC
        time.sleep(0.5)
        raw = ser.read(16384)
        text = raw.decode("ascii", errors="replace")
        for line in text.splitlines():
            s = line.strip()
            if s.startswith("$FOCFG") or s.startswith("$FOCSW") or s.startswith("loop:") or \
                    s.startswith("abc="):
                print(s)
    send(0x31)
    send(0x22)
    time.sleep(0.3)
    stop[0] = True
    time.sleep(0.1)
    ser.close()


if __name__ == "__main__":
    main()
