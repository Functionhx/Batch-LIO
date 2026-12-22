"""Hardware-independent checks of the tegrastats reader."""
from pathlib import Path
import sys
import unittest
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from jetson_soak import identify_board, telemetry


class Telemetry(unittest.TestCase):
    def test_carrier_uses_module_and_soc_ids(self):
        with TemporaryDirectory() as folder:
            board = Path(folder)
            (board / 'model').write_bytes(b'Industrial carrier\0')
            compatible = board / 'compatible'
            compatible.write_bytes(b'nvidia,p3701-0005\0nvidia,tegra234\0')
            self.assertEqual(identify_board(board, board)[0], 'Industrial carrier')
            compatible.write_bytes(b'nvidia,tegra234\0')
            with self.assertRaises(ValueError):
                identify_board(board, board)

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

    def test_orin_reports_separate_rails_without_gpu_clock(self):
        data = telemetry(
            'RAM 3812/62843MB CPU [94%@2201,5%@2201] GR3D_FREQ 0% '
            'cpu@44.187C gpu@38.062C tj@44.312C VDD_GPU_SOC 5221mW/5221mW '
            'VDD_CPU_CV 7956mW/7956mW VIN_SYS_5V0 6420mW/6420mW '
            'VDDQ_VDD2_1V8AO 1203mW/1203mW')
        self.assertEqual(data['tj_C']['max'], 44.312)
        self.assertEqual(data['VDD_GPU_SOC_mW']['mean'], 5221)
        self.assertEqual(data['VIN_SYS_5V0_mW']['min'], 6420)
        self.assertNotIn('VDD_IN_mW', data)
        self.assertNotIn('gpu0_MHz', data)

    def test_missing_fields_are_unknown(self):
        self.assertEqual(telemetry('unavailable'), {})
        self.assertEqual(set(telemetry('GR3D_FREQ 12%')), {'gpu_pct'})


if __name__ == '__main__':
    unittest.main()
