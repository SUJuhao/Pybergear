import unittest
import time

from communication.bus_manager import CyberGearBusManager
from tests.fakes import FakeSerial


class EmergencyStopTests(unittest.TestCase):
    def setUp(self):
        self.bus = CyberGearBusManager(FakeSerial(), lambda frame, seq: None, (100, 101, 102))

    def test_estop_removes_control_and_prioritises_disable_order(self):
        self.bus.submit_control(100, b"control-100")
        self.bus.submit_control(101, b"control-101")

        self.bus.emergency_stop({100: b"stop-100", 101: b"stop-101"})

        first = self.bus._take_next_tx_items()
        second = self.bus._take_next_tx_items()
        self.assertEqual(first[0].frame, b"stop-100")
        self.assertEqual(second[0].frame, b"stop-101")
        self.assertTrue(self.bus.emergency_stop_latched)

    def test_estop_rejects_new_control_until_explicit_reset(self):
        self.bus.emergency_stop({100: b"stop"})
        self.assertFalse(self.bus.submit_control(100, b"unsafe"))
        self.assertEqual(self.bus.rejected_control_commands, 1)

        self.bus.reset_emergency_stop()
        self.assertTrue(self.bus.submit_control(100, b"safe-after-reset"))

    def test_estop_drops_pending_non_disable_service_commands(self):
        self.bus.submit_service(b"enable", 100, "enable")
        self.bus.emergency_stop({100: b"stop"})

        item = self.bus._take_next_tx_items()[0]
        self.assertEqual(item.command_type, "emergency_disable")

    def test_waits_until_entire_emergency_batch_is_written(self):
        serial = FakeSerial()
        bus = CyberGearBusManager(serial, lambda frame, seq: None, (100, 101, 102))
        bus.start()
        try:
            bus.emergency_stop(
                {100: b"stop-100", 101: b"stop-101", 102: b"stop-102"}
            )
            self.assertTrue(bus.wait_until_emergency_sent(timeout_s=0.5))
        finally:
            bus.close()
        self.assertEqual(
            serial.writes, [b"stop-100", b"stop-101", b"stop-102"]
        )


if __name__ == "__main__":
    unittest.main()
