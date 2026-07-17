import time
import unittest
from time import monotonic_ns

from communication.bus_manager import CyberGearBusManager
from communication.models import MotorState
from tests.fakes import FakeSerial
from tests.test_frame_parser import make_valid_frame


class FeedbackCacheTests(unittest.TestCase):
    def test_rx_worker_updates_latest_state_without_control_read(self):
        serial = FakeSerial()

        def decode(frame, sequence):
            return MotorState(100, 1.0, 2.0, 3.0, 25.0, monotonic_ns(), sequence)

        bus = CyberGearBusManager(serial, decode, (100,))
        bus.start()
        try:
            serial.inject_rx(make_valid_frame())
            deadline = time.monotonic() + 0.5
            while bus.get_state(100) is None and time.monotonic() < deadline:
                time.sleep(0.001)
            state = bus.get_state(100)
        finally:
            bus.close()

        self.assertIsNotNone(state)
        self.assertEqual(state.sequence, 1)
        self.assertEqual(state.angle_rad, 1.0)
        self.assertIsNotNone(bus.get_state_age_seconds(100))
        self.assertEqual(set(serial.read_threads), {"CyberGear-RX"})


if __name__ == "__main__":
    unittest.main()
