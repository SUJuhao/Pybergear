from __future__ import annotations

from collections.abc import Iterable

from communication.models import TimingRecord


def _percentile(values: list[float], percentile: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    index = (len(ordered) - 1) * percentile
    lower = int(index)
    upper = min(lower + 1, len(ordered) - 1)
    weight = index - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


def _summary(values: list[float]) -> dict[str, float | None]:
    return {
        "median_ms": _percentile(values, 0.50),
        "p95_ms": _percentile(values, 0.95),
        "p99_ms": _percentile(values, 0.99),
        "max_ms": max(values) if values else None,
    }


def summarize_timing_records(
    records: Iterable[TimingRecord],
) -> dict[str, dict[str, float | None]]:
    submission_jitter: list[float] = []
    tx_queue_delay: list[float] = []
    feedback_latency: list[float] = []

    for record in records:
        if record.reference_time_ns is not None:
            submission_jitter.append(
                (record.submission_time_ns - record.reference_time_ns) / 1e6
            )
        tx_queue_delay.append(
            (record.transmission_time_ns - record.submission_time_ns) / 1e6
        )
        if record.feedback_time_ns is not None:
            feedback_latency.append(
                (record.feedback_time_ns - record.transmission_time_ns) / 1e6
            )

    return {
        "submission_jitter": _summary(submission_jitter),
        "tx_queue_delay": _summary(tx_queue_delay),
        "feedback_latency": _summary(feedback_latency),
    }
