import os
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication

from manual_control_demo.app import ManualControlWindow
from manual_control_demo.models import ControlState


class ManualControlUIRuntimeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.window = ManualControlWindow()
        self.window.show()
        self.app.processEvents()

    def tearDown(self):
        self.window.timer.stop()
        self.window.close()

    def test_disarm_arm_and_soft_stop_update_editability(self):
        self.assertIs(self.window.model.state, ControlState.DISARMED)
        self.assertTrue(self.window.apply_button.isEnabled())
        self.assertTrue(
            all(
                panel.speed_input.isEnabled()
                for panel in self.window.control_panels.values()
            )
        )

        self.window._arm()
        self.assertIs(self.window.model.state, ControlState.ARMED)
        self.assertFalse(self.window.apply_button.isEnabled())
        self.window._set_gear("slewing", 2)
        self.assertEqual(self.window.model.axes["slewing"].gear, 2)

        self.window._soft_stop()
        for _ in range(1000):
            self.window.model.update(0.01)
            if self.window.model.state is ControlState.DISARMED:
                break
        self.window._apply_state_availability()
        self.assertIs(self.window.model.state, ControlState.DISARMED)
        self.assertTrue(self.window.apply_button.isEnabled())

    def test_narrow_width_uses_stacked_header_and_body(self):
        self.window.resize(900, 1000)
        self.app.processEvents()
        self.window._reflow(force=True)
        self.assertFalse(self.window._wide_layout)
        self.assertLessEqual(
            self.window.header_actions.minimumSizeHint().width(),
            self.window.header.width(),
        )
        self.assertLessEqual(
            self.window.header_status.minimumSizeHint().width(),
            self.window.header.width(),
        )


if __name__ == "__main__":
    unittest.main()
