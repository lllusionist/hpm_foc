import pathlib
import shutil
import subprocess
import tempfile
import unittest


TESTS = pathlib.Path(__file__).resolve().parent
OUTER = TESTS.parent / "core/outer"
HOST_CC = shutil.which("gcc") or shutil.which("clang")


@unittest.skipUnless(HOST_CC, "A native GCC or Clang is required")
class SensorlessTests(unittest.TestCase):
    def test_native_sensorless_state_machine(self):
        with tempfile.TemporaryDirectory() as temporary:
            executable = pathlib.Path(temporary) / "sensorless_test.exe"
            result = subprocess.run(
                [
                    HOST_CC, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                    "-I", str(OUTER / "inc"),
                    str(TESTS / "sensorless_test.c"),
                    str(OUTER / "src/sensorless.c"),
                    str(OUTER / "src/nfo.c"),
                    "-lm", "-o", str(executable),
                ],
                capture_output=True,
                text=True,
                timeout=60,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            result = subprocess.run([str(executable)], capture_output=True,
                                    text=True, timeout=60)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("all contract tests passed", result.stdout)


if __name__ == "__main__":
    unittest.main()
