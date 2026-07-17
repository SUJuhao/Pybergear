import unittest
from pathlib import Path


class ManualControlUIIsolationTests(unittest.TestCase):
    def test_demo_ui_has_no_hardware_control_imports(self):
        root = Path(__file__).resolve().parents[1]
        source = (root / "manual_control_demo" / "app.py").read_text(
            encoding="utf-8"
        )
        forbidden = (
            "from Cybergear",
            "import Cybergear",
            "communication.bus_manager",
            "serial.write",
            "queue_speed_target",
            "queue_control_batch",
        )
        for token in forbidden:
            with self.subTest(token=token):
                self.assertNotIn(token, source)

    def test_launcher_only_imports_demo_package(self):
        root = Path(__file__).resolve().parents[1]
        source = (root / "run_manual_control_demo.py").read_text(
            encoding="utf-8"
        )
        self.assertIn("manual_control_demo.app", source)
        self.assertNotIn("Cybergear", source)


if __name__ == "__main__":
    unittest.main()
