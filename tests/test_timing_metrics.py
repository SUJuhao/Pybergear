import unittest

from communication.metrics import summarize_timing_records
from communication.models import TimingRecord


class TimingMetricsTests(unittest.TestCase):
    def test_reports_required_latency_percentiles(self):
        records = [
            TimingRecord(100, "motion", 0, 1_000_000, 3_000_000, 7_000_000),
            TimingRecord(101, "speed", 0, 2_000_000, 5_000_000, 11_000_000),
        ]
        summary = summarize_timing_records(records)

        self.assertEqual(summary["submission_jitter"]["max_ms"], 2.0)
        self.assertEqual(summary["tx_queue_delay"]["max_ms"], 3.0)
        self.assertEqual(summary["feedback_latency"]["max_ms"], 6.0)
        for metric in summary.values():
            self.assertEqual(set(metric), {"median_ms", "p95_ms", "p99_ms", "max_ms"})


if __name__ == "__main__":
    unittest.main()
