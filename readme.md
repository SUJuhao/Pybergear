# Pybergear

Pybergear controls the three CyberGear motors in a scaled crane through one
YourCee USB-CAN adapter. The runtime is designed around the fact that the
adapter is a serial device: one worker owns all writes and one worker owns all
reads.

## Runtime architecture

```text
CraneControlScheduler (one timing source)
        |
        | latest synchronized command batch
        v
CyberGearBusManager
        |-- urgent emergency-disable queue
        |-- reliable configuration/service queue
        `-- latest-control mailbox (old unsent targets are overwritten)
                 |                         |
          CyberGear-TX only         CyberGear-RX only
                 |                         |
                 `------ USB-CAN ----------'
                                            |
                                   latest MotorState cache
```

The scheduler never writes, reads, flushes, or waits on the serial port. It
submits one batch containing motors 100, 101, and 102. The transmitter sends
that snapshot in configured order. If it falls behind, newer targets replace
older unsent targets.

## Safety behavior

- Emergency stop latches the bus, rejects new control submissions, removes
  unsent control/configuration commands, and prioritizes disable frames.
- Shutdown waits for the entire emergency-disable batch to be processed before
  closing the adapter.
- The watchdog reads cached feedback age; it never acquires a serial lock.
- Automatic zeroing is disabled by default in `config.json`.
- `Update_trajectories.py` generates trajectories only. It does not launch
  motor motion.

The repository defaults to **10 Hz**, the first hardware-validation gate. Do
not change it directly to 100 Hz. Complete the staged checklist in
[`docs/HARDWARE_VALIDATION.md`](docs/HARDWARE_VALIDATION.md) first.

## Environment

Python 3.11 or newer is required.

Windows:

```bat
setup_cybergear_env.bat
conda activate cybergear_env
```

Linux:

```bash
bash setup_cybergear_env.sh
conda activate cybergear_env
```

Alternatively:

```bash
python -m pip install -r requirements.txt
```

## Offline verification

No adapter or motor is required for the offline suite:

```bash
python -m compileall -q .
python -m unittest discover -s tests -v
```

The tests cover persistent frame parsing, split reads, latest-command
replacement, deterministic TX order, single-owner serial access, emergency
priority, service-write failures, asynchronous feedback caching, scheduler
deadline skipping, watchdog behavior, bounded experiment logging, and latency
statistics.

## Configuration

Runtime settings live in `config.json`:

- `serial`: adapter port, baud rate, and non-blocking timeouts;
- `control`: frequency, feedback timeout, watchdog rates, and motor order;
- `motors`: CAN IDs, runtime modes, gains, and current limits;
- `startup`: optional CAN-ID remap and explicit zeroing policy;
- `trajectory`: repository-relative CSV path and direction;
- `experiment_logging`: repository-relative output and bounded history size.

The configured motor roles are:

| Role | CAN ID | Runtime mode |
|---|---:|---|
| Rotation | 100 | Motion/MIT |
| Trolley | 101 | Speed |
| Lifting | 102 | Speed |

## Running on hardware

Review `config.json` and the validation checklist, unload and mechanically
constrain the crane, then run:

```bash
python Demo.py
```

`Demo.py` performs synchronous adapter setup and motor discovery before it
starts the TX/RX workers. Configuration is sent in deterministic order, then a
single scheduler begins. Runtime control records are written under `logs/`,
which is intentionally ignored by Git.

## Simulation-only manual control page

Launch the dark engineering control demonstrator with:

```bash
python run_manual_control_demo.py
```

This page is intentionally isolated from `Cybergear`, the bus manager, and all
serial APIs. It cannot transmit motor commands. The header always reports
`HARDWARE DISCONNECTED` and `OUTPUT BLOCKED`.

The demo profile follows the manual-control specification:

- Motor ID 1 — Slewing: `Q/W/E/R/T`;
- Motor ID 2 — Trolleying: `A/S/D/F/G`;
- Motor ID 3 — Hoisting: `Z/X/C/V/B`;
- `Space`: trapezoidal soft stop and disarm;
- `Enter`: re-arm simulated control.

Default slow-speed spin boxes and **Apply Speed Settings** are available only
while disarmed. Fast speeds are derived as twice the applied slow magnitude.
Displayed positions and measured speeds are labelled `SIMULATED RESPONSE` and
must not be interpreted as physical sensor data.

## Main modules

- `communication/frame_parser.py`: persistent length-based AT frame parser.
- `communication/bus_manager.py`: queues, mailboxes, TX/RX workers, latest
  feedback cache, emergency latch, and timing records.
- `Cybergear.py`: preserved protocol encoding plus startup, configuration, and
  non-blocking runtime APIs.
- `control/scheduler.py`: one synchronized crane scheduler.
- `control/safety.py`: feedback-age watchdog.
- `control/experiment_logger.py`: asynchronous CSV logger with bounded history.
- `communication/metrics.py`: median, p95, p99, and maximum timing summaries.
