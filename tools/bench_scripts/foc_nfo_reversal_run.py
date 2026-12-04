# -*- coding: utf-8 -*-
"""在 3 A 软件限流下验证无感闭环 +2 -> -2 -> +2 rps 换向。"""

import argparse
import csv
import math
import os
import struct
import subprocess
import sys
import threading
import time

import serial

from foc_scope_mask import FULL_NCH


CMD = {
    "disable": 0x22,
    "velocity": 0x24,
    "heartbeat": 0x29,
    "sl_start": 0x30,
    "sl_abort": 0x31,
    "trace_arm": 0x6C,
    "clear_fault": 0x26,
    "sl_param": [0x32, 0x33, 0x34, 0x35, 0x36,
                 0x37, 0x38, 0x39, 0x3C, 0x3D],
    "opmode": 0x20,
    "status": 0x62,
    "config": 0x3E,
    "velkp": 0x42,
    "velki": 0x43,
}

TAIL = b"\x00\x00\x80\x7f"
SL_NAME = {0: "IDLE", 1: "ALIGN", 2: "IF_RAMP", 3: "HANDOVER",
           4: "NFO", 5: "FAILED", 6: "ABORTED"}

# Capture the NFO quality and I-f handover evidence as well as safety channels.
REVERSAL_CHANNELS = [
    0, 1, 2, 3, 4, 5, 6, 7, 13, 14, 20, 25, 26, 27, 28, 29, 30,
    39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 51, 52,
]
REVERSAL_MASK_LO = sum(1 << ch for ch in REVERSAL_CHANNELS if ch < 32)
REVERSAL_MASK_HI = sum(1 << (ch - 32) for ch in REVERSAL_CHANNELS if ch >= 32)

CURRENT_LIMIT_A = 3.0
PHASE_CURRENT_ABORT_A = 3.5
SPEED_ABORT_RPS = 4.0
ANGLE_ABORT_DEG = 45.0
HANDOVER_ANGLE_GRACE_FRAMES = 20  # telemetry ~= 200 Hz, allow first 100 ms
START_RPS = 2.0
REVERSE_RPS = -2.0
VELOCITY_KP = 0.662
VELOCITY_KI = 20.82

# 启动阶段使用 2 A I-f 电流，运行限流为 3 A。多轮波形显示转子在约 1.4~1.7 rps
# 开始跟不上继续升高的 I/f 频率。降低升频斜率，并在 25 Hz 电频率
# 尝试交给 NFO，再由速度环拉到 +2 rps，避免继续用开环强拖到 65 Hz。
# 25 Hz 高于 NFO 的 10 Hz 有效速度下限，150 s 启动超时足够覆盖本曲线。
SL_PARAMETERS = (
    (0, 1.5),       # 定位电流 A
    (1, 2.0),       # I-f 电流 A
    (2, 0.5),       # I-f 起始电频率 Hz
    (3, 0.4),       # I-f 升频 Hz/s，减轻 2 A 限流下的同步负担
    (4, 25.0),      # 25 Hz 提前接管，目标速度由 NFO 闭环提升到 2 rps
    (5, 31.4159),   # 接管速度差容差 rad/s
    (6, 3_000_000), # 启动总超时 ticks，150 s @ 20 kHz
    (7, 0.6),       # 定位时间 s
    (8, 2.0),       # 接管保持 I-f 电流, 避免转矩骤降, 仍受 2 A 限流
    (9, 20.0),      # 接管前降流带宽 Hz
)


def pack_float(command, value=None):
    frame = bytearray(5)
    frame[0] = command & 0xFF
    if value is not None:
        frame[1:5] = struct.pack("<f", float(value))
    return bytes(frame)


def pack_u32(command, value):
    frame = bytearray(5)
    frame[0] = command & 0xFF
    frame[1:5] = struct.pack("<I", value & 0xFFFFFFFF)
    return bytes(frame)


def wrap_pi(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def parse_status(line):
    values = {}
    for item in (line or "").split(",")[1:]:
        key, separator, value = item.partition("=")
        if separator:
            values[key.strip()] = value.strip()
    return values


def wait_for_status(link, after_timestamp, timeout=1.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        line, timestamp = link.status_snapshot()
        if line and timestamp > after_timestamp:
            return line, timestamp
        time.sleep(0.02)
    return link.status_snapshot()


class Link:
    def __init__(self, port):
        self.serial = serial.Serial(port, 115200, timeout=0.1,
                                    write_timeout=0.1)
        self.serial.reset_input_buffer()
        self.buffer = bytearray()
        self.frames = []
        self.lines = {}
        self.line_timestamps = {}
        self.reader_error = None
        self.bytes_received = 0
        self.lock = threading.Lock()
        self.buffer_lock = threading.Lock()
        self.write_lock = threading.Lock()
        self.stopping = False
        self.reader = threading.Thread(target=self._read_loop, daemon=True)
        self.reader.start()

    def _read_loop(self):
        while not self.stopping:
            try:
                with self.buffer_lock:
                    data = self.serial.read(4096)
                    if not data:
                        continue
                    self.bytes_received += len(data)

                    self.buffer.extend(data)
                    while True:
                        status_start = self.buffer.find(b"$FOCSW,")
                        config_start = self.buffer.find(b"$FOCFG,")
                        starts = [index for index in
                                  (status_start, config_start) if index >= 0]
                        if not starts:
                            break
                        start = min(starts)
                        end = self.buffer.find(b"\n", start)
                        if end < 0:
                            break
                        line = bytes(self.buffer[start:end]).decode(
                            "ascii", "ignore").strip()
                        del self.buffer[start:end + 1]
                        key = ("status" if line.startswith("$FOCSW,")
                               else "config")
                        with self.lock:
                            self.lines[key] = line
                            self.line_timestamps[key] = time.monotonic()

                    while TAIL in self.buffer:
                        end = self.buffer.index(TAIL)
                        payload = bytes(self.buffer[:end])
                        del self.buffer[:end + len(TAIL)]
                        if not payload or len(payload) % 4:
                            continue
                        raw = struct.unpack(
                            "<%df" % (len(payload) // 4), payload)
                        if len(raw) == len(REVERSAL_CHANNELS):
                            values = [float("nan")] * FULL_NCH
                            for channel, value in zip(REVERSAL_CHANNELS, raw):
                                values[channel] = value
                        elif len(raw) == FULL_NCH:
                            values = raw
                        else:
                            continue
                        with self.lock:
                            self.frames.append((time.monotonic(), values))
            except Exception as error:
                self.reader_error = repr(error)
                return

    def send(self, command, value=None):
        with self.write_lock:
            self.serial.write(pack_float(command, value))

    def set_waveform_mask(self):
        with self.write_lock:
            self.serial.write(pack_u32(0x64, REVERSAL_MASK_LO))
            self.serial.write(pack_u32(0x65, REVERSAL_MASK_HI))

    def snapshot(self, first=0):
        with self.lock:
            return list(self.frames[first:]), len(self.frames)

    def clear_frames(self):
        with self.lock:
            self.frames.clear()

    def status_lines(self):
        with self.lock:
            return dict(self.lines)

    def status_snapshot(self):
        with self.lock:
            return (self.lines.get("status", ""),
                    self.line_timestamps.get("status", 0.0))

    def close(self):
        self.stopping = True
        self.reader.join(timeout=1.0)
        self.serial.close()


def parse_config(line):
    return parse_status(line)


def preflight(link):
    link.set_waveform_mask()
    time.sleep(0.25)
    link.send(CMD["sl_abort"])
    link.send(CMD["disable"])
    time.sleep(0.3)
    link.send(CMD["clear_fault"])
    time.sleep(0.3)
    link.send(CMD["status"])
    link.send(CMD["config"])
    deadline = time.monotonic() + 1.5
    while time.monotonic() < deadline:
        lines = link.status_lines()
        if "status" in lines and "config" in lines:
            break
        time.sleep(0.02)

    lines = link.status_lines()
    status = parse_status(lines.get("status"))
    config = parse_config(lines.get("config"))
    if not status:
        raise RuntimeError("没有收到固件状态，未启动电机")
    if status.get("ARM") != "0" or status.get("ON") != "0":
        raise RuntimeError("失能状态未确认，未启动电机")
    if int(status.get("ERRORS", "0"), 16) != 0:
        raise RuntimeError("当前仍有故障，未启动电机")
    try:
        stage = int(status["STAGE"])
        adc_ready = int(status["ADC"])
        adc_frames = int(status["ADCFR"])
    except (KeyError, ValueError):
        raise RuntimeError("固件没有提供 STAGE/ADC 诊断，未启动电机")
    if stage != 1:
        raise RuntimeError("FSM 阶段为 %d，不是 IDLE，未启动电机" % stage)
    if adc_ready != 1 or adc_frames == 0:
        raise RuntimeError(
            "ADC 未就绪 (ADC=%d, ADCFR=%d)，未启动电机" %
            (adc_ready, adc_frames))

    try:
        current_limit = float(config["CLIM"])
    except (KeyError, ValueError):
        raise RuntimeError("无法读取 CLIM，未启动电机")
    if abs(current_limit - CURRENT_LIMIT_A) > 0.05:
        raise RuntimeError(
            "CLIM=%.2f A，不等于 %.1f A，未启动电机" %
            (current_limit, CURRENT_LIMIT_A))

    time.sleep(0.2)
    frames, _ = link.snapshot()
    if len(frames) < 5:
        raise RuntimeError("预检没有收到稳定遥测帧，未启动电机")

    previous_status_time = link.status_snapshot()[1]
    link.send(CMD["status"])
    current_status_line, current_status_time = wait_for_status(
        link, previous_status_time)
    if current_status_line and current_status_time > previous_status_time:
        status = parse_status(current_status_line)

    print("预检通过: STAGE=IDLE ADC=1 ADCFR=%d ARM=0 ON=0 "
          "SL=%s START=%s CLIM=%.1f A，遥测=%d 帧" %
          (adc_frames, status.get("SL", "?"), status.get("START", "?"),
           current_limit, len(frames)))
    print("遥测基线: VQ=%s VDROP=%s VTXOK=%s VTXFAIL=%s "
          "VLOOP=%s VSEND=%s TREQ=%s" %
          (status.get("VQ", "?"), status.get("VDROP", "?"),
           status.get("VTXOK", "?"), status.get("VTXFAIL", "?"),
           status.get("VLOOP", "?"), status.get("VSEND", "?"),
           status.get("TREQ", "?")))


def set_safe_start_profile(link):
    for parameter_id, value in SL_PARAMETERS:
        link.send(CMD["sl_param"][parameter_id], value)
        time.sleep(0.02)
    link.send(CMD["velkp"], VELOCITY_KP)
    link.send(CMD["velki"], VELOCITY_KI)
    link.send(CMD["opmode"], 1.0)
    time.sleep(0.15)
    link.send(CMD["velocity"], START_RPS)
    time.sleep(0.15)


def write_waveform(frames, start_time):
    output_dir = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        "bench_results")
    os.makedirs(output_dir, exist_ok=True)
    path = os.path.join(
        output_dir, "nfo_reversal_%s.csv" % time.strftime("%Y%m%d_%H%M%S"))
    with open(path, "w", newline="", encoding="utf-8-sig") as file:
        writer = csv.writer(file)
        writer.writerow(["t_s"] + ["ch%d" % i for i in range(FULL_NCH)])
        for timestamp, values in frames:
            writer.writerow(["%.4f" % (timestamp - start_time)] +
                            ["%.7g" % value for value in values])
    return path


def run_test(link, args):
    set_safe_start_profile(link)
    started_at = time.monotonic()
    _, frame_index = link.snapshot()
    bytes_at_start = link.bytes_received
    link.send(CMD["trace_arm"])
    time.sleep(0.05)
    link.send(CMD["sl_start"])
    last_status_request = started_at
    last_status_update = link.status_snapshot()[1]
    deadline = started_at + args.timeout
    print("启动 NFO: +2.0 rps -> -2.0 rps -> +2.0 rps")
    if_ramp_hz_per_s = SL_PARAMETERS[3][1]
    print("I-f=2.0 A, 换向期间速度 PI 持续闭环, 速度斜率上限=5 rps/s, "
          "起始频率=0.5 Hz, 升频=%.1f Hz/s, 接管=25 Hz, CLIM=3.0 A" %
          if_ramp_hz_per_s)

    phase = 0
    nfo_entered_at = None
    nfo_frame_count = 0
    stable_since = None
    leg_reached_since = None
    leg_hold_since = None
    target_changed_at = None
    nfo_invalid_since = None
    last_frame_at = started_at
    last_heartbeat = started_at
    last_print = -1.0
    last_values = None
    reason = None
    completed = False

    while time.monotonic() < deadline:
        now = time.monotonic()
        if now - last_heartbeat >= 0.1:
            link.send(CMD["heartbeat"])
            last_heartbeat = now
        if now - last_status_request >= 1.0:
            link.send(CMD["status"])
            last_status_request = now
        if link.reader_error:
            reason = "串口读取异常: %s" % link.reader_error
            break

        status_line, status_time = link.status_snapshot()
        if status_line and status_time > last_status_update:
            status = parse_status(status_line)
            print("状态回读: STAGE=%s SL=%s START=%s ARM=%s "
                  "HBCNT=%s HBAGE=%sms VQ=%s/%s VDROP=%s "
              "VTXOK=%s VTXFAIL=%s VLOOP=%s VSEND=%s TREQ=%s" %
                  (status.get("STAGE", "?"), status.get("SL", "?"),
                   status.get("START", "?"), status.get("ARM", "?"),
                   status.get("HBCNT", "?"), status.get("HBAGE", "?"),
                   status.get("VQ", "?"), status.get("VQMAX", "?"),
                   status.get("VDROP", "?"), status.get("VTXOK", "?"),
               status.get("VTXFAIL", "?"), status.get("VLOOP", "?"),
               status.get("VSEND", "?"), status.get("TREQ", "?")))
            last_status_update = status_time

        frames, frame_index = link.snapshot(frame_index)
        if frames:
            last_frame_at = now

        for timestamp, values in frames:
            last_values = values
            state = int(round(values[39]))
            fault = int(round(values[20]))
            speed = values[7]
            frame_time = timestamp - started_at

            if not all(math.isfinite(values[ch]) for ch in (0, 1, 2, 7)):
                reason = "相电流或转速遥测包含非有限值"
                break
            phase_current = max(abs(values[0]), abs(values[1]), abs(values[2]))

            if fault:
                reason = "固件故障 0x%04X" % fault
                break
            if phase_current > PHASE_CURRENT_ABORT_A:
                reason = "相电流峰值 %.2f A 超过 %.1f A 停机线" % (
                    phase_current, PHASE_CURRENT_ABORT_A)
                break
            if abs(speed) > SPEED_ABORT_RPS:
                reason = "转速 %.2f rps 超过 %.1f rps 停机线" % (
                    speed, SPEED_ABORT_RPS)
                break
            if state in (5, 6):
                reason = "无感状态机进入 %s" % SL_NAME.get(state, str(state))
                break

            if state == 4:
                if nfo_entered_at is None:
                    nfo_entered_at = timestamp
                    nfo_frame_count = 0
                nfo_frame_count += 1
                if not all(math.isfinite(values[ch])
                           for ch in (14, 27, 29, 51, 52)):
                    reason = "控制角/NFO 角差或有效标志遥测缺失"
                    break
                if values[29] < 0.5:
                    if nfo_invalid_since is None:
                        nfo_invalid_since = timestamp
                    reversal_bridge = values[52] > 0.5
                    invalid_limit = (0.25 if phase == 0 else
                                     5.0 if reversal_bridge else 1.0)
                    if timestamp - nfo_invalid_since > invalid_limit:
                        reason = "NFO 有效标志连续清零 %.2f s" % (
                            timestamp - nfo_invalid_since)
                        break
                else:
                    nfo_invalid_since = None
                angle_error = abs(wrap_pi(values[51] - values[14]))
                if (nfo_frame_count > HANDOVER_ANGLE_GRACE_FRAMES and
                        angle_error > math.radians(args.angle_abort_deg)):
                    reason = "控制角/编码器角差 %.1f° 超过 %.0f° 停机线" % (
                        math.degrees(angle_error), args.angle_abort_deg)
                    break
            elif nfo_entered_at is not None:
                reason = "NFO 接管后离开闭环状态 (%s)" % SL_NAME.get(
                    state, str(state))
                break

            if phase == 0 and state == 4:
                if (timestamp - nfo_entered_at >= args.nfo_settle and
                        abs(speed - START_RPS) <= args.speed_tolerance):
                    if stable_since is None:
                        stable_since = timestamp
                    elif timestamp - stable_since >= args.stable_seconds:
                        link.send(CMD["velocity"], REVERSE_RPS)
                        phase = 1
                        target_changed_at = timestamp
                        leg_reached_since = None
                        leg_hold_since = None
                        print("[%.2fs] +2.0 rps 稳定，切到 -2.0 rps" % frame_time)
                else:
                    stable_since = None

            elif phase in (1, 2) and state == 4:
                target = REVERSE_RPS if phase == 1 else START_RPS
                reached = speed <= -1.5 if phase == 1 else speed >= 1.5
                if reached:
                    if leg_reached_since is None:
                        leg_reached_since = timestamp
                    elif timestamp - leg_reached_since >= 1.0:
                        if leg_hold_since is None:
                            leg_hold_since = timestamp
                        elif timestamp - leg_hold_since >= args.hold_seconds:
                            if phase == 1:
                                link.send(CMD["velocity"], START_RPS)
                                phase = 2
                                target_changed_at = timestamp
                                leg_reached_since = None
                                leg_hold_since = None
                                print("[%.2fs] -2.0 rps 稳定，切到 +2.0 rps" %
                                      frame_time)
                            else:
                                completed = True
                                print("[%.2fs] +2.0 rps 再次稳定，换向通过" %
                                      frame_time)
                                break
                else:
                    leg_reached_since = None
                    leg_hold_since = None

                if (target_changed_at is not None and
                        timestamp - target_changed_at > args.target_timeout):
                    reason = "目标 %.1f rps 未在 %.0f s 内稳定" % (
                        target, args.target_timeout)
                    break

            if now - last_print >= 0.25:
                last_print = now
                angle_deg = float("nan")
                if state == 4:
                    angle_deg = math.degrees(wrap_pi(
                        values[51] - values[14]))
                flux_mwb = values[28] * 1e3 if math.isfinite(values[28]) else float("nan")
                iq_text = ("%+5.2f" % values[4]
                           if math.isfinite(values[4]) else "  n/a")
                nfo_hz = values[26] / (2.0 * math.pi)
                encoder_phase_deg = math.degrees(values[14])
                print("[%6.2fs] %-8s vel=%+5.2f enc=%6.1f° Iq=%s "
                      "Iphase=%4.2f if=%5.1fHz NFO=%+5.1fHz "
                      "dv=%+6.1f flux=%5.3fmWb ctrl=%+5.1f° bridge=%.0f "
                      "fault=0x%04X" % (
                          frame_time, SL_NAME.get(state, str(state)), speed,
                          encoder_phase_deg,
                          iq_text, phase_current, values[41],
                          nfo_hz, values[42], flux_mwb, angle_deg,
                          values[52], fault))

        if reason or completed:
            break
        if now - last_frame_at > 2.0:
            reason = "遥测中断超过 2 s"
            break
        time.sleep(0.01)

    if not reason and not completed:
        reason = "测试总时限 %.0f s 到期" % args.timeout

    frames, _ = link.snapshot()
    waveform_path = write_waveform(frames, started_at) if frames else None
    print("采样帧: %d" % len(frames))
    print("启动后串口接收: %d bytes" %
          (link.bytes_received - bytes_at_start))
    if waveform_path:
        print("波形: %s" % waveform_path)
    if reason:
        print("换向未通过: %s" % reason)
    return completed, reason, waveform_path, last_values


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?", default="COM23")
    parser.add_argument("--timeout", type=float, default=130.0,
                        help="总测试时限秒数")
    parser.add_argument("--stable-seconds", type=float, default=2.0,
                        help="正向初始速度稳定时间")
    parser.add_argument("--nfo-settle", type=float, default=3.0,
                        help="进入 NFO 后的最短稳定等待时间")
    parser.add_argument("--hold-seconds", type=float, default=8.0,
                        help="每个方向达到目标后的保持时间")
    parser.add_argument("--speed-tolerance", type=float, default=0.5,
                        help="初始正向稳定速度容差 rps")
    parser.add_argument("--target-timeout", type=float, default=20.0,
                        help="每次换向的目标速度稳定时限")
    parser.add_argument("--angle-abort-deg", type=float,
                        default=ANGLE_ABORT_DEG,
                        help="NFO/编码器角差停机阈值，默认 45 度")
    parser.add_argument("--preflight-only", action="store_true",
                        help="只验证禁能状态和 CLIM，不启动电机")
    parser.add_argument("--trace-on-failure", action="store_true",
                        help="失败后自动取回冻结的 20 kHz 录波")
    args = parser.parse_args()
    if not 0.0 < args.angle_abort_deg <= 90.0:
        parser.error("角差停机阈值必须在 0 到 90 度之间")

    link = None
    result = None
    try:
        link = Link(args.port)
        preflight(link)
        if args.preflight_only:
            print("预检完成，未启动电机")
            result = (True, None, None, None)
        else:
            result = run_test(link, args)
    except Exception as error:
        print("测试中止: %s" % error)
        result = (False, str(error), None, None)
    finally:
        if link is not None:
            try:
                previous_status_time = link.status_snapshot()[1]
                link.send(CMD["status"])
                before_cleanup, reply_time = wait_for_status(
                    link, previous_status_time)
                if reply_time:
                    print("清理前状态: %s" % before_cleanup)
                else:
                    print("清理前状态: 无状态应答")
                link.send(CMD["sl_abort"])
                time.sleep(0.15)
                link.send(CMD["disable"])
                time.sleep(0.35)
                previous_status_time = link.status_snapshot()[1]
                link.send(CMD["status"])
                final_status, final_reply_time = wait_for_status(
                    link, previous_status_time)
                if final_reply_time:
                    print("结束状态: %s" % final_status)
                else:
                    print("结束状态: 无状态应答")
            except Exception as error:
                print("结束失能命令异常: %s" % error)
            link.close()

    completed, reason, waveform_path, _ = result
    if args.trace_on_failure and not completed and waveform_path:
        trace_script = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            "foc_trace_dump.py")
        try:
            subprocess.run([sys.executable, trace_script, "--port", args.port,
                            "--csv"], check=False, timeout=20.0)
        except Exception as error:
            print("读取快速录波失败: %s" % error)

    return 0 if completed else 1


if __name__ == "__main__":
    sys.exit(main())
