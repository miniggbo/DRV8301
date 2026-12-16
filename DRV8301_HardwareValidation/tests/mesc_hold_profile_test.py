"""核对定角测量独立时长和命令，禁止混用旋转模式。"""
import pathlib
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]


class HoldProfileTest(unittest.TestCase):
    def test_profiles_and_conflict(self):
        source = '''#include "mesc_probe_profile.h"
#include <string.h>
int main(void){
#if MESC_BRIDGE_HOLD
return MESC_PROBE_ROTATING || MESC_PROBE_DURATION_MS!=2000 || MESC_PROBE_FRAMES!=40000 ||
 strcmp(MESC_PROBE_START_COMMAND,"RUN1 HOLDSTART") || strcmp(MESC_PROBE_ARM_COMMAND,"RUN1 HOLDARM") ||
 strcmp(MESC_PROBE_DRY_COMMAND,"RUN1 HOLDDRY");
#else
return MESC_PROBE_DURATION_MS!=(MESC_BRIDGE_ROTATE?5000:200);
#endif
}'''
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory) / 'profile.c'
            path.write_text(source, encoding='utf-8')
            exe = path.with_suffix('.exe')
            for hold, rotate in ((0, 0), (0, 1), (1, 0), (1, 1)):
                result = subprocess.run(['gcc', '-std=c11', '-Werror', f'-DMESC_BRIDGE_HOLD={hold}',
                                         f'-DMESC_BRIDGE_ROTATE={rotate}', '-I', str(ROOT / 'Core/Inc'),
                                         str(path), '-o', str(exe)], capture_output=True, text=True, encoding='utf-8')
                if hold and rotate:
                    self.assertNotEqual(result.returncode, 0)
                else:
                    self.assertEqual(result.returncode, 0, result.stderr)
                    self.assertEqual(subprocess.run([str(exe)]).returncode, 0)


if __name__ == '__main__':
    unittest.main()
