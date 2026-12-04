import math
import pathlib
import struct
import sys
import unittest

TOOLS_DIR = pathlib.Path(__file__).resolve().parents[1]
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import sds824_scope as sds


def make_wavedesc(
    *,
    comm_type=1,
    comm_order=0,
    pts=1000,
    sparsing=1,
    v_gain=2.0,
    v_off=-1.0,
    code_per_div=7680.0,
    adc_bit=16,
    h_interval=1e-6,
    h_offset=0.0,
    probe=10.0,
):
    buf = bytearray(346)
    buf[0:8] = b"WAVEDESC"
    endian = ">" if comm_order == 1 else "<"
    struct.pack_into(endian + "HH", buf, 32, comm_type, comm_order)
    struct.pack_into(endian + "I", buf, 116, pts)
    struct.pack_into(endian + "I", buf, 136, sparsing)
    struct.pack_into(endian + "fff", buf, 156, v_gain, v_off, code_per_div)
    struct.pack_into(endian + "H", buf, 172, adc_bit)
    struct.pack_into(endian + "f", buf, 176, h_interval)
    struct.pack_into(endian + "d", buf, 180, h_offset)
    struct.pack_into(endian + "f", buf, 328, probe)
    return bytes(buf)


class TestSds824Scope(unittest.TestCase):
    def test_parse_wavedesc_word_and_decimation_dt(self):
        raw_desc = make_wavedesc(
            comm_type=1, pts=1_000_000, sparsing=100,
            v_gain=0.5, v_off=0.0, code_per_div=7680.0, h_interval=1e-8, probe=5.0,
        )
        desc = sds.parse_wavedesc(raw_desc, unit="A")
        self.assertEqual(desc.comm_type, 1)
        self.assertEqual(desc.wave_array_count, 1_000_000)
        self.assertEqual(desc.sparsing_factor, 100)
        self.assertAlmostEqual(desc.dt_sample, 1e-6)
        self.assertAlmostEqual(desc.t_start(), -0.005)

        samples = sds.decode_samples(struct.pack("<2h", 7680, -3840), desc)
        self.assertAlmostEqual(samples[0], 2.5)
        self.assertAlmostEqual(samples[1], -1.25)

    def test_decode_samples_byte_mode_scales_by_256(self):
        desc = sds.parse_wavedesc(make_wavedesc(comm_type=0, v_gain=3.0, v_off=0.0, code_per_div=7680.0, probe=1.0))
        # code_per_div / 256 = 30.0 -> raw 30 == 1 div == 3.0 V
        samples = sds.decode_samples(struct.pack("<2b", 30, -15), desc)
        self.assertAlmostEqual(samples[0], 3.0)
        self.assertAlmostEqual(samples[1], -1.5)

    def test_parse_ieee_block_and_summarize_sine_with_pwm_ripple(self):
        payload = b"HELLO_WORLD"
        block = f"#2{len(payload):02d}".encode("ascii") + payload + b"\n"
        out, end = sds.parse_ieee_block(b"GARBAGE" + block)
        self.assertEqual(out, payload)
        self.assertGreater(end, len(payload))

        dt = 1e-6
        freq = 200.0
        amp = 2.0
        waves = [
            amp * math.sin(2.0 * math.pi * freq * i * dt)
            + 0.4 * math.sin(2.0 * math.pi * 20000.0 * i * dt)
            for i in range(20000)
        ]
        summary = sds.summarize_samples(waves, dt, "V")
        self.assertGreater(summary["pkpk"], 4.0)
        self.assertAlmostEqual(summary["est_freq_hz"], freq, delta=5.0)

    def test_read_waveform_chunks_across_maxpoint(self):
        class FakeClient(sds.Sds824Client):
            def __init__(self):
                super().__init__("127.0.0.1", 5025)
                self.cmds = []
                self.start = 0
                self.interval = 1
                self.point = 0
                self.max_raw = 10000
                self.total = 40000

            def send(self, cmd: str) -> None:
                self.cmds.append(cmd)
                if cmd.startswith(":WAVeform:STARt "):
                    self.start = int(cmd.split()[1])
                elif cmd.startswith(":WAVeform:INTerval "):
                    self.interval = int(cmd.split()[1])
                elif cmd.startswith(":WAVeform:POINt "):
                    self.point = int(cmd.split()[1])

            def query_line(self, cmd: str) -> str:
                if cmd.endswith(":UNIT?"):
                    return "A"
                if cmd == ":WAVeform:MAXPoint?":
                    return str(self.max_raw)
                return ""

            def query_ieee(self, cmd: str) -> bytes:
                if cmd == ":WAVeform:PREamble?":
                    return make_wavedesc(
                        comm_type=1, pts=self.total, sparsing=self.interval,
                        v_gain=1.0, v_off=0.0, code_per_div=100.0, h_interval=1e-7, probe=1.0,
                    )
                if cmd == ":WAVeform:DATA?":
                    # 每次最多返回 max_raw 原始采样窗口
                    span_pts = min(self.point or self.total, max(1, self.max_raw // self.interval))
                    idxs = []
                    for k in range(span_pts):
                        raw_idx = self.start + k * self.interval
                        if raw_idx >= self.total:
                            break
                        idxs.append(raw_idx // self.interval)
                    return struct.pack(f"<{len(idxs)}h", *idxs)
                raise AssertionError(cmd)

        sc = FakeClient()
        desc, samples = sc.read_waveform("C3", max_points=20, width="WORD")
        self.assertEqual(desc.sparsing_factor, 2000)
        self.assertEqual(len(samples), 20)
        # code_per_div=100, v_gain=1.0, probe=1.0 -> 第 i 点为 i * 0.01
        self.assertAlmostEqual(samples[0], 0.0)
        self.assertAlmostEqual(samples[-1], 19 * 0.01)
        start_cmds = [c for c in sc.cmds if c.startswith(":WAVeform:STARt ")]
        self.assertEqual(
            start_cmds,
            [":WAVeform:STARt 0", ":WAVeform:STARt 0", ":WAVeform:STARt 10000", ":WAVeform:STARt 20000", ":WAVeform:STARt 30000"],
        )


if __name__ == "__main__":
    unittest.main()
