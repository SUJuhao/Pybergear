import unittest

from communication.bus_manager import CyberGearBusManager
from tests.fakes import FakeSerial


class LatestCommandMailboxTests(unittest.TestCase):
    def setUp(self):
        self.bus = CyberGearBusManager(FakeSerial(), lambda frame, seq: None, (100, 101, 102))

    def test_latest_command_replaces_old_command(self):
        self.bus.submit_control(100, b"old")
        self.bus.submit_control(100, b"new")

        items = self.bus._take_next_tx_items()

        self.assertEqual([item.frame for item in items], [b"new"])
        self.assertEqual(self.bus.overwritten_commands, 1)

    def test_unrecognised_motor_follows_configured_order(self):
        self.bus.submit_control(999, b"extra")
        self.bus.submit_control(101, b"configured")

        items = self.bus._take_next_tx_items()

        self.assertEqual([item.motor_id for item in items], [101, 999])


if __name__ == "__main__":
    unittest.main()
