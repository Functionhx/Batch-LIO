"""Hardware-independent checks of the tegrastats reader."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from jetson_soak import telemetry


class Telemetry(unittest.TestCase):
    def test_multiple_rails_and_offline_cores(self):
        data = telemetry(
            'RAM 1088/7800MB CPU [10%@729,off,9%@1020] GR3D_FREQ 70%@[624,510] '
            'cpu@42.5C VDD_IN 10300mW/10000mW VDD_GPU_SOC 2500mW/2400mW\n'
            'RAM 1240/7800MB GR3D_FREQ 45%@408 cpu@40C VDD_IN 9300mW/9800mW')
        self.assertEqual(data['VDD_IN_mW']['mean'], 9800)
        self.assertEqual(data['VDD_GPU_SOC_mW']['max'], 2500)
        self.assertEqual(data['RAM_MB']['max'], 1240)
        self.assertEqual(data['cpu_C']['max'], 42.5)
        self.assertEqual(data['gpu0_MHz']['min'], 408)
        self.assertEqual(data['gpu1_MHz']['min'], 510)
        self.assertNotIn('cpu1_MHz', data)
        self.assertEqual(data['cpu2_MHz']['max'], 1020)

    def test_missing_fields_are_unknown(self):
        self.assertEqual(telemetry('unavailable'), {})
        self.assertEqual(set(telemetry('GR3D_FREQ 12%')), {'gpu_pct'})


if __name__ == '__main__':
    unittest.main()
