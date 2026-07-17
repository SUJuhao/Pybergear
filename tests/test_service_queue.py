import time
import unittest

from communication.bus_manager import CyberGearBusManager
from tests.fakes import FakeSerial


class FailingSerial(FakeSerial):
    def write(self, data: bytes) -> int:
        raise OSError("simulated write failure")


class ServiceQueueTests(unittest.TestCase):
    def test_wait_until_sent_reports_success(self):
        bus = CyberGearBusManager(FakeSerial(), lambda frame, seq: None, (100,))
        bus.start()
        try:
            self.assertTrue(
                bus.submit_service(
                    b"configuration",
                    100,
                    "configure",
                    wait_until_sent=True,
                )
            )
            self.assertTrue(bus.wait_until_service_queue_empty())
        finally:
            bus.close()

    def test_wait_until_sent_reports_write_failure(self):
        bus = CyberGearBusManager(FailingSerial(), lambda frame, seq: None, (100,))
        bus.start()
        try:
            self.assertFalse(
                bus.submit_service(
                    b"configuration",
                    100,
                    "configure",
                    wait_until_sent=True,
                )
            )
            deadline = time.monotonic() + 0.2
            while bus.tx_errors == 0 and time.monotonic() < deadline:
                time.sleep(0.001)
            self.assertEqual(bus.tx_errors, 1)
        finally:
            bus.close()


if __name__ == "__main__":
    unittest.main()
