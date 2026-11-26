import pathlib
import sys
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
