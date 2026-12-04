import pathlib
import sys
import tempfile
import unittest


TOOLS = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))

import foc_trace_dump


class _SerialCapture:
    def __init__(self, chunks):
        self.chunks = iter(chunks)

    def reset_input_buffer(self):
        pass

    def write(self, data):
        return len(data)

    def read(self, size):
        return next(self.chunks, b"")


class TraceDumpTests(unittest.TestCase):
    def test_phase_csv_preserves_trace_rate_and_current_columns(self):
        np = foc_trace_dump.np
        samples = np.zeros((3, 12))
        samples[:, 3] = [2, -1, -1]
        samples[:, 4] = [0, np.sqrt(3), -np.sqrt(3)]
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory) / 'phase.csv'
            foc_trace_dump.export_phase_csv(path, 20000, samples)
            meta, note, header, *_ = path.read_text(encoding='utf-8').splitlines()
            self.assertEqual(meta, '# 采样率: 20000 Hz')
            self.assertIn('Ib、Ic', note)
            self.assertEqual(header, 't_s,Ia,Ib,Ic')
            exported = np.loadtxt(path, delimiter=',', skiprows=3, encoding='utf-8')
        np.testing.assert_allclose(exported[:, 0], [0, .00005, .0001])
        np.testing.assert_allclose(exported[:, 1:], [[2, -1, -1], [-1, 2, -1], [-1, -1, 2]])

    def test_finds_trace_header_after_binary_prefix(self):
        values = foc_trace_dump.np.arange(24, dtype="<f4")
        header = b"$TRACE,FS=20000,N=2,CH=48,NCH=12,START=0\n"
        serial = _SerialCapture([b"\x00noise\n\xfe" + header + values.tobytes()])

        result = foc_trace_dump.fetch(serial)

        self.assertIsNotNone(result)
        sample_rate, samples = result
        self.assertEqual(sample_rate, 20000)
        self.assertEqual(samples.shape, (2, 12))
        self.assertEqual(samples[1, 11], 23.0)


if __name__ == "__main__":
    unittest.main()
