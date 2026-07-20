import unittest
from pathlib import Path


class ManualControlUIHardwareGateTests(unittest.TestCase):
    def test_hardware_mode_requires_explicit_cli_flag(self):
        root = Path(__file__).resolve().parents[1]
        source = (root / "manual_control_demo" / "app.py").read_text(
            encoding="utf-8"
        )
        self.assertIn('"--hardware"', source)
        self.assertIn("ManualHardwareBridge", source)
        self.assertIn("Connect hardware before arming control", source)

    def test_launcher_delegates_to_manual_control_package(self):
        root = Path(__file__).resolve().parents[1]
        source = (root / "run_manual_control_demo.py").read_text(
            encoding="utf-8"
        )
        self.assertIn("manual_control_demo.app", source)
        self.assertNotIn("Cybergear", source)


if __name__ == "__main__":
    unittest.main()
