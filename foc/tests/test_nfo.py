import pathlib
import shutil
import subprocess
import tempfile
import unittest


TESTS = pathlib.Path(__file__).resolve().parent
OUTER = TESTS.parent / "core/outer"
HOST_CC = shutil.which("gcc") or shutil.which("clang")


@unittest.skipUnless(HOST_CC, "A native GCC or Clang is required")
class NfoTests(unittest.TestCase):
    def test_native_nfo_observer(self):
        with tempfile.TemporaryDirectory() as temporary:
            executable = pathlib.Path(temporary) / "nfo_test.exe"
            result = subprocess.run(
                [
                    HOST_CC, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                    "-I", str(OUTER / "inc"),
                    str(TESTS / "nfo_test.c"), str(OUTER / "src/nfo.c"),
                    "-lm", "-o", str(executable),
                ],
                capture_output=True,
                text=True,
                timeout=20,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            result = subprocess.run([str(executable)], capture_output=True,
                                    text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
