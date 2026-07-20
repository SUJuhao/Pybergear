# Staged hardware validation

Offline tests do not qualify the real USB-CAN adapter, motor firmware, power
supply, mechanics, or Windows scheduling behavior. Perform these tests with
the crane unloaded and movement mechanically constrained. Record the run CSV,
console metrics, configuration, and observed emergency-stop result for every
gate.

Do not advance when the current gate has unresolved parser errors, missing
feedback, TX/RX errors, unsafe tracking, or failed emergency disable.

## Mandatory offline preflight

1. Run compilation and the complete offline suite:

   ```bash
   python -m compileall -q .
   python -m unittest discover -s tests -v
   ```

2. Dump the exact planned frames without opening the serial port:

   ```bash
   python Demo.py --config config.gate1.json --dump-frames > frame_dump.txt
   ```

3. Review the adapter `41 54 ... 0D 0A` envelope, motor IDs, communication
   types, parameter indexes, current limits, and the first trajectory cycle.
4. Verify every discovery entry uses the hardware-validated identify shape:

   ```text
   AT | packed extended identifier | DLC=01 | data=00 | CRLF
   ```

   For motor 101, the complete expected vector is:

   ```text
   41 54 00 07 EB 2C 01 00 0D 0A
   ```

   Treat `DLC=08 00 00 00 00 00 00 00 00` as a failed preflight even though
   its DLC matches its payload length. The adapter transmits that padded form,
   but verified CyberGear hardware does not answer it, so discovery falsely
   reports an empty bus.
5. Confirm the selected trajectory begins close enough to the constrained
   motor's known position that enabling control cannot create an abrupt move.
6. Retain `frame_dump.txt` with the commit and configuration used for the run.

## Gate 1: one motor at 10 Hz

Temporarily configure only one mechanically constrained motor.

`Demo.py` enforces the one-motor Gate 1 default. Use a dedicated configuration
with no unneeded CAN-ID remap or mechanical-zero command, then execute with:

```bash
python Demo.py --config config.gate1.json --execute-hardware --acknowledge-current-limits
```

If the chosen motion-mode motor has no `current_limit_a` entry, omit the final
acknowledgement flag. Add `--allow-can-id-remap` or `--allow-zero-position` only
when that specific operation is required and has been independently reviewed.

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

Multi-motor execution requires `--allow-multi-motor`. Current-limit and CAN-ID
flags remain mandatory when the corresponding configuration entries are
present.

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

## Manual portal acceptance

Run these checks only after the applicable frequency and motor-count gates
have passed. Use the procedure in
[`MANUAL_CONTROL_PORTAL.md`](MANUAL_CONTROL_PORTAL.md).

1. Start the server and confirm the page and `GET /api/health` are available
   while the serial adapter remains unopened and output is blocked.
2. Select **Connect COM5** and confirm IDs 100, 101, and 102 are discovered
   without any motor being enabled.
3. While disarmed, edit all three slow-speed values. Confirm live feedback
   updates do not replace the typed values, then apply them once.
4. Confirm the displayed slow and derived fast values match the accepted API
   state and remain inside the documented per-axis limits.
5. Arm only under the same unloaded and mechanically constrained conditions as
   the staged gates. Exercise one command bar at a time at an approved speed.
6. Confirm **Soft stop** ramps to zero before disable and **Emergency stop**
   prioritizes immediate disable.
7. Confirm stale feedback or a simulated communication interruption faults the
   runtime, blocks new gear commands, and disables output.
8. Record the browser version, launch command, applied speed settings,
   discovered IDs, current limits, and operator observations with the other
   gate evidence.

## Evidence to retain

- exact commit and `config.json` used;
- `logs/control_run.csv`;
- submitted, rejected, skipped, and overwritten counts;
- parser invalid bytes, TX errors, and RX errors;
- maximum consecutive missing-feedback cycles;
- median, p95, p99, and maximum timing metrics;
- operator notes on tracking and emergency-stop behavior.
- `frame_dump.txt` from the exact configuration used;
- explicit execution flags used at each gate.
