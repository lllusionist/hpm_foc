import pathlib
import shutil
import subprocess
import tempfile
import unittest


TESTS = pathlib.Path(__file__).resolve().parent
OUTER = TESTS.parent / "core/outer"
HOST_CC = shutil.which("gcc") or shutil.which("clang")


@unittest.skipUnless(HOST_CC, "A native GCC or Clang is required")
class UsbProtocolTests(unittest.TestCase):
    def test_native_usb_stream_and_payloads(self):
        with tempfile.TemporaryDirectory() as folder:
            executable = pathlib.Path(folder) / "usb_protocol_test.exe"
            args = [HOST_CC, "-std=c11", "-Wall", "-Wextra", "-Werror",
                    "-I", str(OUTER / "inc"), str(TESTS / "usb_protocol_test.c"),
                    str(OUTER / "src/usb_protocol.c"), "-lm", "-o", str(executable)]
            built = subprocess.run(args, capture_output=True, text=True, timeout=20)
            self.assertEqual(built.returncode, 0, built.stderr)
            result = subprocess.run([str(executable)], capture_output=True,
                                    text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stderr)

    def test_masks_are_dispatched_before_float_validation(self):
        driver = (OUTER / "src/usb_driver.c").read_text(encoding="utf-8")
        self.assertLess(driver.index("usb_frame_payload(frame)"),
                        driver.index("usb_frame_float(frame, &value)"))
