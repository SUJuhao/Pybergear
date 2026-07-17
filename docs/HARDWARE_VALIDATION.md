# Staged hardware validation

Offline tests do not qualify the real USB-CAN adapter, motor firmware, power
supply, mechanics, or Windows scheduling behavior. Perform these tests with
the crane unloaded and movement mechanically constrained. Record the run CSV,
console metrics, configuration, and observed emergency-stop result for every
gate.

Do not advance when the current gate has unresolved parser errors, missing
feedback, TX/RX errors, unsafe tracking, or failed emergency disable.

## Gate 1: one motor at 10 Hz

Temporarily configure only one mechanically constrained motor.

Confirm:

- command order is correct;
- parser invalid-byte count remains zero under normal traffic;
- feedback remains fresh;
- emergency stop sends the disable frame and latches the bus;
- new control submissions are rejected after the latch;
- restart requires an explicit process restart or emergency reset.

## Gate 2: one motor at 50 Hz

Change `control.frequency_hz` to 50 only after Gate 1 passes.

Confirm:

- no stale-command backlog or catch-up burst occurs;
- TX queue delay remains below one 20 ms control period;
- overwrites are occasional rather than continuous;
- feedback and tracking remain stable.

## Gate 3: three motors at 20 Hz

Restore motor order `[100, 101, 102]` and set 20 Hz.

Confirm each scheduler cycle is transmitted in this stable order:

```text
100 -> 101 -> 102
```

Check parser errors, state age, skipped cycles, overwrite count, and tracking
for every motor.

## Gate 4: three motors at 50 Hz

Advance only after Gate 3 passes. Inspect median, p95, p99, and maximum values
for:

- submission jitter;
- TX queue delay;
- feedback latency.

Continuous overwriting means the requested rate exceeds practical bus
throughput and is a failed gate.

## Gate 5: three motors at 100 Hz

Advance only after the 50 Hz gate is stable. At 100 Hz, all three command
frames must be transmitted inside the 10 ms crane cycle while feedback remains
within the configured age limit.

## Gate 6: communication interruption

During low-speed, constrained motion:

1. Interrupt adapter communication or feedback.
2. Confirm the watchdog detects stale or absent feedback.
3. Confirm the emergency latch rejects new control commands.
4. Confirm disable frames pre-empt pending traffic.
5. Confirm the emergency queue drains before shutdown.
6. Confirm motion cannot resume without an explicit reset/restart.

## Evidence to retain

- exact commit and `config.json` used;
- `logs/control_run.csv`;
- submitted, rejected, skipped, and overwritten counts;
- parser invalid bytes, TX errors, and RX errors;
- maximum consecutive missing-feedback cycles;
- median, p95, p99, and maximum timing metrics;
- operator notes on tracking and emergency-stop behavior.
