# -*- coding: utf-8 -*-
"""Siglent SDS824X HD (169.254.134.73:5025) SCPI 示波器读取与抓波工具.

功能:
  status      读取型号、时基、采样率、触发状态、CH1~CH4 通道配置与实时测量值
  screenshot  直接抓取示波器当前屏幕 PNG (1024x600), 便于 AI/人工对照查看
  capture     同步冻结并抓取屏幕截图 + 所有开启通道的完整/抽样波形 CSV 与统计 JSON
  measure     读取指定通道硬件测量值 (FREQ/PKPK/RMS/MEAN/MAX/MIN 等)
  scpi        发送单条 SCPI 查询或控制命令

默认目标可通过环境变量 SDS824_HOST / SDS824_PORT 覆盖, 默认 169.254.134.73:5025.
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
from datetime import datetime, timezone, timedelta
import json
import math
import os
from pathlib import Path
import socket
import statistics
import struct
import sys
import time
from typing import Iterable


DEFAULT_HOST = os.environ.get("SDS824_HOST", "169.254.134.73")
DEFAULT_PORT = int(os.environ.get("SDS824_PORT", "5025"))
LOCAL_TZ = timezone(timedelta(hours=8))
CHANNELS = ("C1", "C2", "C3", "C4")
MEAS_ITEMS = ("FREQ", "PER", "PKPK", "AMPL", "MAX", "MIN", "MEAN", "RMS")
PNG_SIG = b"\x89PNG\r\n\x1a\n"


@dataclass
class WaveDesc:
    comm_type: int          # 0=BYTE, 1=WORD
    comm_order: int         # 0=LSB first, 1=MSB first
    wave_array_count: int   # total points in acquisition memory
    sparsing_factor: int    # decimation interval applied to returned points
    v_gain: float           # V/div (or unit/div)
    v_offset: float         # vertical offset
    code_per_div: float     # ADC codes per div (7680.0 on SDS800X HD WORD)
    adc_bit: int
    h_interval: float       # base sample interval in memory (s)
    h_offset: float         # trigger offset (s)
    probe: float
    unit: str

    @property
    def dt_sample(self) -> float:
        factor = max(1, self.sparsing_factor)
        return self.h_interval * factor

    def t_start(self) -> float:
        return self.h_offset - (self.wave_array_count * self.h_interval) * 0.5


def parse_wavedesc(desc: bytes, unit: str = "V") -> WaveDesc:
    """解析 Siglent SDS800X HD 346 字节 WAVEDESC 头部."""
    if len(desc) < 332 or not desc.startswith(b"WAVEDESC"):
        raise ValueError(f"无效 WAVEDESC 长度或头部: len={len(desc)}, head={desc[:16]!r}")
    comm_order = struct.unpack_from("<H", desc, 34)[0]
    endian = ">" if comm_order == 1 else "<"
    comm_type = struct.unpack_from(endian + "H", desc, 32)[0]
    wave_array_count = struct.unpack_from(endian + "I", desc, 116)[0]
    sparsing_factor = struct.unpack_from(endian + "I", desc, 136)[0]
    v_gain, v_offset, code_per_div = struct.unpack_from(endian + "fff", desc, 156)
    adc_bit = struct.unpack_from(endian + "H", desc, 172)[0]
    h_interval = struct.unpack_from(endian + "f", desc, 176)[0]
    h_offset = struct.unpack_from(endian + "d", desc, 180)[0]
    probe = struct.unpack_from(endian + "f", desc, 328)[0]
    return WaveDesc(
        comm_type=comm_type,
        comm_order=comm_order,
        wave_array_count=wave_array_count,
        sparsing_factor=max(1, sparsing_factor),
        v_gain=v_gain,
        v_offset=v_offset,
        code_per_div=code_per_div,
        adc_bit=adc_bit,
        h_interval=h_interval,
        h_offset=h_offset,
        probe=probe,
        unit=unit,
    )


def decode_samples(raw: bytes, desc: WaveDesc) -> list[float]:
    """将原始字节/字样本转换为物理量 (V 或 A)，按 WAVEDESC 探头倍率换算."""
    endian = ">" if desc.comm_order == 1 else "<"
    if desc.comm_type == 1:
        count = len(raw) // 2
        codes = struct.unpack_from(f"{endian}{count}h", raw)
        scale = desc.v_gain / desc.code_per_div
    else:
        count = len(raw)
        codes = struct.unpack_from(f"{count}b", raw)
        # SDS800X HD BYTE 模式返回的 WAVEDESC code_per_div 仍按 16-bit (7680) 标定, 需折算 /256
        byte_cpd = desc.code_per_div / 256.0 if desc.code_per_div > 1000.0 else desc.code_per_div
        scale = desc.v_gain / byte_cpd
    probe = desc.probe if (math.isfinite(desc.probe) and desc.probe > 0.0) else 1.0
    return [(c * scale - desc.v_offset) * probe for c in codes]


def parse_ieee_block(buf: bytes) -> tuple[bytes, int]:
    """解析 IEEE 488.2 定长块 #<d><len><payload>, 返回 (payload, end_offset)."""
    idx = buf.find(b"#")
    if idx < 0 or len(buf) < idx + 2 or not chr(buf[idx + 1]).isdigit():
        raise ValueError("未找到有效 IEEE 488.2 数据块头")
    nd = int(chr(buf[idx + 1]))
    if nd == 0 or len(buf) < idx + 2 + nd:
        raise ValueError("IEEE 488.2 长度字段不完整")
    nbytes = int(buf[idx + 2:idx + 2 + nd].decode("ascii"))
    start = idx + 2 + nd
    end = start + nbytes
    if len(buf) < end:
        raise ValueError(f"IEEE 488.2 载荷不完整 ({len(buf) - start}/{nbytes})")
    return buf[start:end], end


class Sds824Client:
    """基于 5025 Raw SCPI TCP Socket 的 SDS824X HD 客户端."""

    def __init__(self, host: str = DEFAULT_HOST, port: int = DEFAULT_PORT, timeout: float = 4.0):
        self.host = host
        self.port = port
        self.timeout = timeout
        self.sock: socket.socket | None = None
        self._rx = bytearray()

    def __enter__(self) -> "Sds824Client":
        self.sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
        self.sock.settimeout(self.timeout)
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        if self.sock is not None:
            try:
                self.sock.close()
            finally:
                self.sock = None

    def send(self, cmd: str) -> None:
        assert self.sock is not None
        self.sock.sendall((cmd.rstrip() + "\n").encode("ascii"))

    def _recv_more(self) -> bool:
        assert self.sock is not None
        chunk = self.sock.recv(65536)
        if not chunk:
            return False
        self._rx.extend(chunk)
        return True

    def query_line(self, cmd: str) -> str:
        self._rx.clear()
        self.send(cmd)
        while True:
            nl = self._rx.find(b"\n")
            if nl >= 0:
                line = bytes(self._rx[:nl]).decode("ascii", errors="replace").strip()
                del self._rx[:nl + 1]
                return line
            if not self._recv_more():
                out = bytes(self._rx).decode("ascii", errors="replace").strip()
                self._rx.clear()
                return out

    def query_ieee(self, cmd: str) -> bytes:
        self._rx.clear()
        self.send(cmd)
        while True:
            idx = self._rx.find(b"#")
            if idx >= 0 and len(self._rx) >= idx + 2 and chr(self._rx[idx + 1]).isdigit():
                nd = int(chr(self._rx[idx + 1]))
                if nd > 0 and len(self._rx) >= idx + 2 + nd:
                    nbytes = int(self._rx[idx + 2:idx + 2 + nd].decode("ascii"))
                    end = idx + 2 + nd + nbytes
                    if len(self._rx) >= end:
                        payload = bytes(self._rx[idx + 2 + nd:end])
                        # 吸收块尾紧跟的 \n
                        del self._rx[:end]
                        if self._rx.startswith(b"\r\n"):
                            del self._rx[:2]
                        elif self._rx.startswith(b"\n"):
                            del self._rx[:1]
                        return payload
            if not self._recv_more():
                raise ConnectionError(f"接收 {cmd} 二进制数据中断")

    def capture_png(self) -> bytes:
        self._rx.clear()
        self.send(":PRINt? PNG")
        assert self.sock is not None
        old_to = self.sock.gettimeout()
        self.sock.settimeout(max(old_to or 4.0, 6.0))
        try:
            while True:
                if self._rx.startswith(b"#") and len(self._rx) >= 2 and chr(self._rx[1]).isdigit():
                    nd = int(chr(self._rx[1]))
                    if nd > 0 and len(self._rx) >= 2 + nd:
                        nbytes = int(self._rx[2:2 + nd].decode("ascii"))
                        end = 2 + nd + nbytes
                        if len(self._rx) >= end:
                            png = bytes(self._rx[2 + nd:end])
                            del self._rx[:end]
                            break
                elif self._rx.startswith(PNG_SIG):
                    iend = self._rx.find(b"IEND")
                    if iend >= 0 and len(self._rx) >= iend + 8:
                        png = bytes(self._rx[:iend + 8])
                        del self._rx[:iend + 8]
                        break
                if not self._recv_more():
                    png = bytes(self._rx)
                    self._rx.clear()
                    break
        finally:
            self.sock.settimeout(old_to)
        if not png.startswith(PNG_SIG) or b"IEND" not in png[-16:]:
            raise ValueError(f"PNG 数据异常: len={len(png)}, head={png[:16]!r}")
        return png

    def query_float(self, cmd: str) -> float | None:
        raw = self.query_line(cmd)
        try:
            v = float(raw)
            return v if math.isfinite(v) else None
        except ValueError:
            return None

    def channel_info(self, ch: str) -> dict:
        idx = ch[1:]
        sw = self.query_line(f":CHANnel{idx}:SWITch?").upper()
        info = {
            "channel": ch,
            "on": sw == "ON",
            "switch": sw,
            "scale": self.query_float(f":CHANnel{idx}:SCALe?"),
            "offset": self.query_float(f":CHANnel{idx}:OFFSet?"),
            "probe": self.query_float(f":CHANnel{idx}:PROBe?"),
            "unit": self.query_line(f":CHANnel{idx}:UNIT?"),
            "coupling": self.query_line(f":CHANnel{idx}:COUPling?"),
        }
        return info

    def measure_channel(self, ch: str, items: Iterable[str] = MEAS_ITEMS) -> dict[str, float | None]:
        self.send(":MEASure:MODE SIMPle")
        self.send(f":MEASure:SIMPle:SOURce {ch}")
        out: dict[str, float | None] = {}
        for item in items:
            out[item] = self.query_float(f":MEASure:SIMPle:VALue? {item}")
        return out

    def status_snapshot(self, measure_on: bool = True) -> dict:
        snap = {
            "idn": self.query_line("*IDN?"),
            "trigger_status": self.query_line(":TRIGger:STATus?"),
            "timebase_scale_s": self.query_float(":TIMebase:SCALe?"),
            "timebase_delay_s": self.query_float(":TIMebase:DELay?"),
            "sample_rate_hz": self.query_float(":ACQuire:SRATe?"),
            "memory_depth": self.query_line(":ACQuire:MDEPth?"),
            "channels": {},
            "measurements": {},
        }
        for ch in CHANNELS:
            info = self.channel_info(ch)
            snap["channels"][ch] = info
            if measure_on and info["on"]:
                snap["measurements"][ch] = self.measure_channel(ch)
        return snap

    def max_waveform_points(self) -> int:
        val = self.query_float(":WAVeform:MAXPoint?")
        if val is not None and val >= 1:
            return int(val)
        return 5_000_000

    def read_waveform(self, ch: str, max_points: int = 20000, width: str = "WORD") -> tuple[WaveDesc, list[float]]:
        unit = self.query_line(f":CHANnel{ch[1:]}:UNIT?")
        self.send(f":WAVeform:SOURce {ch}")
        self.send(f":WAVeform:WIDTh {width}")
        self.send(":WAVeform:STARt 0")
        self.send(":WAVeform:INTerval 1")
        self.send(":WAVeform:POINt 0")
        desc0 = parse_wavedesc(self.query_ieee(":WAVeform:PREamble?"), unit=unit)
        total = desc0.wave_array_count
        interval = 1
        if max_points > 0 and total > max_points:
            interval = max(1, math.ceil(total / max_points))
            self.send(f":WAVeform:INTerval {interval}")
        desc = parse_wavedesc(self.query_ieee(":WAVeform:PREamble?"), unit=unit) if interval > 1 else desc0
        if total <= 0:
            return desc, []

        # SDS800X HD 单次 DATA? 受 :WAVeform:MAXPoint? 原始点数窗长限制 (如 5,000,000),
        # 当存储深度 > MAXPoint (如 40Mpts) 时必须分段递增 STARt 才能读满整屏窗口。
        max_raw_span = self.max_waveform_points()
        pts_per_chunk = max(1, max_raw_span // interval)
        expected_total_pts = math.ceil(total / interval)
        samples: list[float] = []
        start_raw = 0
        while start_raw < total and len(samples) < expected_total_pts:
            req_pts = min(expected_total_pts - len(samples), pts_per_chunk)
            self.send(f":WAVeform:STARt {start_raw}")
            self.send(f":WAVeform:POINt {req_pts}")
            raw = self.query_ieee(":WAVeform:DATA?")
            chunk = decode_samples(raw, desc)
            if not chunk:
                break
            samples.extend(chunk)
            start_raw += len(chunk) * interval
        return desc, samples


def summarize_samples(samples: list[float], dt: float, unit: str) -> dict:
    if not samples:
        return {"count": 0}
    n = len(samples)
    vmin = min(samples)
    vmax = max(samples)
    vpp = vmax - vmin
    vmean = sum(samples) / n
    vrms = math.sqrt(sum(x * x for x in samples) / n)
    # 先做 ~100 µs (至多 n//20 点) 滑动平均抑制 PWM 纹波, 再加 5% 迟滞做上升沿过零估频
    ac = [x - vmean for x in samples]
    win = max(1, min(n // 20, int(round(1.0e-4 / dt)))) if dt > 0 else 1
    if win > 1:
        csum = [0.0]
        acc = 0.0
        for x in ac:
            acc += x
            csum.append(acc)
        filtered = [(csum[min(n, i + win)] - csum[i]) / (min(n, i + win) - i) for i in range(n - win + 1)]
    else:
        filtered = ac
    peak_ac = max((abs(x) for x in filtered), default=0.0)
    hyst = 0.05 * peak_ac
    crossings = []
    armed = bool(filtered and filtered[0] <= -hyst)
    for i in range(1, len(filtered)):
        v_prev, v_cur = filtered[i - 1], filtered[i]
        if not armed:
            if v_cur <= -hyst:
                armed = True
        elif v_cur >= hyst:
            # 回溯最近一次由负到正穿越 0 的位置以提升周期精度
            idx = i
            while idx > 0 and filtered[idx - 1] > 0.0:
                idx -= 1
            a, b = filtered[max(0, idx - 1)], filtered[idx]
            frac = (-a / (b - a)) if (idx > 0 and a < 0.0 <= b and b != a) else 0.0
            crossings.append((max(0, idx - 1) + frac) * dt)
            armed = False
    freq_hz = None
    if len(crossings) >= 2:
        periods = [crossings[i] - crossings[i - 1] for i in range(1, len(crossings))]
        med_p = statistics.median(periods)
        if med_p > 0:
            freq_hz = 1.0 / med_p
    out = {
        "count": n,
        "unit": unit,
        "dt_s": dt,
        "duration_s": n * dt,
        "min": vmin,
        "max": vmax,
        "pkpk": vpp,
        "mean": vmean,
        "rms": vrms,
        "est_freq_hz": freq_hz,
    }
    if freq_hz and freq_hz > 0 and unit.upper() == "V":
        v_peak = 0.5 * vpp
        out["ke_vpeak_per_hz"] = v_peak / freq_hz
        out["flux_mwb_single_phase_est"] = (v_peak / (2.0 * math.pi * freq_hz)) * 1000.0
    return out


def default_out_dir(prefix: str) -> Path:
    repo_root = Path(__file__).resolve().parents[1]
    stamp = datetime.now(LOCAL_TZ).strftime("%Y%m%d_%H%M%S")
    out = repo_root / "output" / f"{prefix}_{stamp}"
    out.mkdir(parents=True, exist_ok=True)
    return out


def cmd_status(args) -> int:
    with Sds824Client(args.host, args.port) as sc:
        snap = sc.status_snapshot(measure_on=not args.no_measure)
    if args.json:
        print(json.dumps(snap, ensure_ascii=False, indent=2))
        return 0
    print(f"设备: {snap['idn']}")
    print(
        f"状态: {snap['trigger_status']} | 时基={snap['timebase_scale_s']} s/div"
        f" | 采样率={snap['sample_rate_hz']} Hz | 存储深度={snap['memory_depth']}"
    )
    for ch, info in snap["channels"].items():
        if not info["on"] and not args.all:
            continue
        print(
            f"  {ch}: {info['switch']:3s} | {info['scale']} {info['unit']}/div"
            f" | 偏置={info['offset']} | 探头={info['probe']}x | 耦合={info['coupling']}"
        )
    for ch, m in snap["measurements"].items():
        parts = [f"{k}={v:.4g}" if v is not None else f"{k}=-" for k, v in m.items()]
        print(f"  {ch} 测量: " + ", ".join(parts))
    return 0


def cmd_screenshot(args) -> int:
    out = Path(args.out) if args.out else (default_out_dir("sds824_screen").with_suffix(".png"))
    out.parent.mkdir(parents=True, exist_ok=True)
    with Sds824Client(args.host, args.port) as sc:
        idn = sc.query_line("*IDN?")
        png = sc.capture_png()
    out.write_bytes(png)
    print(f"设备: {idn}")
    print(f"截图已保存: {out} ({len(png)} bytes)")
    return 0


def cmd_measure(args) -> int:
    with Sds824Client(args.host, args.port) as sc:
        res = sc.measure_channel(args.channel.upper())
    if args.json:
        print(json.dumps(res, ensure_ascii=False, indent=2))
    else:
        print(f"{args.channel.upper()} 测量结果:")
        for k, v in res.items():
            print(f"  {k:6s}: {v:.6g}" if v is not None else f"  {k:6s}: -")
    return 0


def cmd_capture(args) -> int:
    out_dir = Path(args.out_dir) if args.out_dir else default_out_dir("sds824_capture")
    out_dir.mkdir(parents=True, exist_ok=True)
    with Sds824Client(args.host, args.port) as sc:
        snap = sc.status_snapshot(measure_on=not args.stop_first)
        was_running = snap["trigger_status"].lower() not in ("stop", "stopped")
        if args.channels.lower() == "auto":
            targets = [ch for ch in CHANNELS if snap["channels"][ch]["on"]]
        else:
            targets = [c.strip().upper() for c in args.channels.split(",") if c.strip()]
        if not targets:
            raise RuntimeError("未发现已开启的通道，请先在示波器上开启通道或用 --channels 指定")

        stopped_for_sync = False
        try:
            if args.stop_first and was_running:
                sc.send(":TRIGger:STOP")
                time.sleep(0.05)
                stopped_for_sync = True
                snap["trigger_status"] = sc.query_line(":TRIGger:STATus?")
            if args.stop_first:
                for ch in targets:
                    snap["measurements"][ch] = sc.measure_channel(ch)

            png = sc.capture_png()
            screen_path = out_dir / "screen.png"
            screen_path.write_bytes(png)

            waves: dict[str, tuple[WaveDesc, list[float]]] = {}
            stats: dict[str, dict] = {}
            for ch in targets:
                desc, samples = sc.read_waveform(
                    ch,
                    max_points=0 if args.full else args.max_points,
                    width=args.width,
                )
                waves[ch] = (desc, samples)
                stats[ch] = summarize_samples(samples, desc.dt_sample, desc.unit)
                stats[ch]["probe"] = desc.probe
                stats[ch]["v_gain"] = desc.v_gain
                stats[ch]["raw_total_points"] = desc.wave_array_count
                stats[ch]["sparsing_factor"] = desc.sparsing_factor
                hw_freq = snap["measurements"].get(ch, {}).get("FREQ")
                if hw_freq is not None:
                    stats[ch]["hw_freq_hz"] = hw_freq
        finally:
            try:
                sc.send(":WAVeform:STARt 0")
                sc.send(":WAVeform:INTerval 1")
                sc.send(":WAVeform:WIDTh BYTE")
                sc.send(":WAVeform:POINt 0")
                sc.send(":WAVeform:SOURce C1")
            except Exception:
                pass
            if stopped_for_sync and not args.keep_stop:
                try:
                    sc.send(":TRIGger:RUN")
                except Exception:
                    pass

    # 写出多通道对齐 CSV
    ref_ch = targets[0]
    ref_desc, ref_samples = waves[ref_ch]
    n_rows = min(len(waves[ch][1]) for ch in targets)
    t0 = ref_desc.t_start()
    dt = ref_desc.dt_sample
    csv_path = out_dir / "waveforms.csv"
    with csv_path.open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        header = ["t_s"] + [f"{ch}_{waves[ch][0].unit}" for ch in targets]
        w.writerow(header)
        for i in range(n_rows):
            row = [f"{t0 + i * dt:.9g}"] + [f"{waves[ch][1][i]:.6g}" for ch in targets]
            w.writerow(row)

    summary = {
        "captured_at": datetime.now(LOCAL_TZ).isoformat(),
        "host": args.host,
        "port": args.port,
        "status": snap,
        "channels_captured": targets,
        "wave_stats": stats,
        "files": {
            "screen_png": str(screen_path),
            "waveforms_csv": str(csv_path),
        },
    }
    summary_path = out_dir / "summary.json"
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")

    print(f"设备: {snap['idn']}")
    print(f"输出目录: {out_dir}")
    print(f"  截图: {screen_path} ({len(png)} bytes)")
    print(f"  波形: {csv_path} ({n_rows} 点 x {len(targets)} 通道, dt={dt:.4g} s)")
    for ch in targets:
        st = stats[ch]
        freq_txt = f"{st['est_freq_hz']:.2f} Hz" if st.get("est_freq_hz") else "-"
        extra = ""
        if st.get("flux_mwb_single_phase_est") is not None:
            extra = f", 单相ψf≈{st['flux_mwb_single_phase_est']:.3f} mWb"
        print(
            f"  {ch} ({st['unit']}): Vpp={st['pkpk']:.3f}, RMS={st['rms']:.3f}, "
            f"Mean={st['mean']:.3f}, Min={st['min']:.3f}, Max={st['max']:.3f}, f≈{freq_txt}{extra}"
        )
    return 0


def cmd_scpi(args) -> int:
    with Sds824Client(args.host, args.port) as sc:
        if "?" in args.command:
            print(sc.query_line(args.command))
        else:
            sc.send(args.command)
            print("OK")
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Siglent SDS824X HD SCPI 示波器工具")
    p.add_argument("--host", default=DEFAULT_HOST, help=f"示波器 IP (默认 {DEFAULT_HOST})")
    p.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"SCPI Socket 端口 (默认 {DEFAULT_PORT})")
    sub = p.add_subparsers(dest="cmd", required=True)

    ps = sub.add_parser("status", help="查看示波器状态、通道配置与测量值")
    ps.add_argument("--all", action="store_true", help="同时显示关闭的通道")
    ps.add_argument("--no-measure", action="store_true", help="跳过硬件测量查询")
    ps.add_argument("--json", action="store_true", help="输出 JSON")
    ps.set_defaults(func=cmd_status)

    pp = sub.add_parser("screenshot", help="直接抓取当前示波器屏幕 PNG")
    pp.add_argument("--out", help="输出 PNG 路径")
    pp.set_defaults(func=cmd_screenshot)

    pm = sub.add_parser("measure", help="读取指定通道硬件测量值")
    pm.add_argument("--channel", default="C1", help="通道 C1/C2/C3/C4")
    pm.add_argument("--json", action="store_true", help="输出 JSON")
    pm.set_defaults(func=cmd_measure)

    pc = sub.add_parser("capture", help="保存截图 + 开启通道波形 CSV 与统计 JSON")
    pc.add_argument("--channels", default="auto", help="要抓取的通道列表 (如 C1,C2,C3) 或 auto")
    pc.add_argument("--max-points", type=int, default=20000, help="每通道最大抽样点数 (默认 20000)")
    pc.add_argument("--full", action="store_true", help="不抽样，导出完整存储深度波形")
    pc.add_argument("--width", choices=("WORD", "BYTE"), default="WORD", help="采样数据宽度 (默认 WORD 16-bit)")
    pc.add_argument("--stop-first", action="store_true", help="抓取前先暂停触发以保证截屏与各通道同一次采集")
    pc.add_argument("--keep-stop", action="store_true", help="配合 --stop-first 使用，抓完后保持 STOP")
    pc.add_argument("--out-dir", help="输出目录")
    pc.set_defaults(func=cmd_capture)

    px = sub.add_parser("scpi", help="发送单条 SCPI 命令")
    px.add_argument("command", help="SCPI 指令字符串")
    px.set_defaults(func=cmd_scpi)
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
