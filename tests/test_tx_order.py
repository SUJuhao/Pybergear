import time
import unittest

from communication.bus_manager import CyberGearBusManager
from communication.models import TxItem
from tests.fakes import FakeSerial


class TransmissionOrderTests(unittest.TestCase):
    def test_batch_uses_stable_motor_order(self):
        bus = CyberGearBusManager(FakeSerial(), lambda frame, seq: None, (100, 101, 102))
        bus.submit_control_batch(
            {
                102: TxItem.create(b"102", 102, "control"),
                100: TxItem.create(b"100", 100, "control"),
                101: TxItem.create(b"101", 101, "control"),
            }
        )

        items = bus._take_next_tx_items()

        self.assertEqual([item.frame for item in items], [b"100", b"101", b"102"])

    def test_only_named_workers_access_serial(self):
        serial = FakeSerial()
        bus = CyberGearBusManager(serial, lambda frame, seq: None, (100, 101, 102))
        bus.start()
        try:
            bus.submit_control(100, b"command")
            serial.inject_rx(b"garbage")
            deadline = time.monotonic() + 0.5
            while (not serial.writes or not serial.read_threads) and time.monotonic() < deadline:
                time.sleep(0.001)
        finally:
            bus.close()

        self.assertEqual(serial.writes, [b"command"])
        self.assertEqual(set(serial.write_threads), {"CyberGear-TX"})
        self.assertEqual(set(serial.read_threads), {"CyberGear-RX"})


if __name__ == "__main__":
    unittest.main()
