import pathlib
import shutil
import subprocess
import tempfile
import unittest


TESTS = pathlib.Path(__file__).resolve().parent
OUTER = TESTS.parent / "core/outer"
HOST_CC = shutil.which("gcc") or shutil.which("clang")


@unittest.skipUnless(HOST_CC, "A native GCC or Clang is required")
class VelocityReversalTests(unittest.TestCase):
    def test_controller_reversal(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory = pathlib.Path(temporary)
            for header in ("sys.h", "tim.h", "FreeRTOS.h", "hpm_crc32.h",
                           "hpm_soc.h", "hpm_spi_drv.h", "hpm_clock_drv.h",
                           "hpm_gpio_drv.h", "spi.h"):
                (directory / header).touch()
            (directory / "hpm_common.h").write_text(
                "#include <stdint.h>\n", encoding="ascii"
            )
            (directory / "task.h").write_text(
                "#define taskENTER_CRITICAL() ((void)0)\n"
                "#define taskEXIT_CRITICAL() ((void)0)\n", encoding="ascii"
            )
            executable = directory / "velocity_reversal_test.exe"
            compiled = subprocess.run(
                [HOST_CC, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                 "-I", str(directory), "-I", str(OUTER / "inc"),
                 str(TESTS / "velocity_reversal_test.c"),
                 str(OUTER / "src/foc_ctrl.c"),
                 str(OUTER / "src/position_profile.c"), "-lm", "-o", str(executable)],
                capture_output=True, text=True, timeout=20,
            )
            self.assertEqual(compiled.returncode, 0, compiled.stderr)
            ran = subprocess.run(
                [str(executable)], capture_output=True, text=True, timeout=10
            )
            self.assertEqual(ran.returncode, 0, ran.stderr)
