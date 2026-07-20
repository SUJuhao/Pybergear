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
- `Demo.py` requires either `--dump-frames` or `--execute-hardware`; invoking it
  without an action cannot open the adapter or enable a motor.
- Multi-motor execution, CAN-ID remapping, mechanical zeroing, and configured
  current limits each require an explicit command-line acknowledgement.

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
statistics. Protocol tests additionally compare complete on-wire frames,
including the adapter envelope, packed 29-bit identifier, DLC, payload, and
terminator.

## Protocol integrity

The YourCee adapter uses its AT-mode serial envelope; it does not accept an
unwrapped CAN payload. Every transmitted CAN frame is encoded as:

```text
41 54 | (29-bit CAN identifier << 3) | 100 | DLC | data | 0D 0A
  AT                 extended data frame                    CRLF
```

`Cybergear.py` validates that the declared DLC is at most eight and exactly
matches the number of data bytes before returning a frame. The golden-vector
tests cover discovery, enable, disable, mechanical zero, CAN-ID remap,
parameter read, mode selection, motion control, speed reference, and position
reference commands.

### Hardware-verified discovery exception

CyberGear identify/discovery (communication type `0`) is the important
exception to the repository's usual eight-byte command payloads. The request
must use `DLC=1` with the single payload byte `00`:

```text
Motor 101 identify:
41 54 | 00 07 EB 2C | 01 | 00 | 0D 0A
  AT     packed ID    DLC  data   CRLF
```

Do **not** pad identify to `DLC=8` with eight zero bytes. That padded frame is
structurally valid CAN, passes generic DLC/data-length checks, and is accepted
for transmission by the YourCee adapter, but the tested CyberGear hardware
does not reply. The resulting symptom is misleading: the adapter answers
`AT+AT` with `OK`, while discovery reports no motors on an otherwise working
and powered CAN bus.

This mismatch was reproduced on the real CH340 YourCee adapter and motor 101.
The exact `DLC=1` vector is locked by
`test_identify_uses_hardware_verified_dlc_one_payload`; the offline frame dump
also asserts that all 128 discovery frames are 10 bytes long. Enable, disable,
mode, parameter, and runtime target frames continue to use their documented
eight-byte payloads.

Speed-mode startup follows the motor manual in this order:

```text
runmode=2 -> enable -> limit_cur -> first spd_ref
```

The same pure frame builders feed both the real TX queue and the offline frame
dump, preventing the preview and transmitted bytes from diverging.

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

First print the complete planned startup sequence and first trajectory cycle.
This command does not discover a serial port or transmit data:

```bash
python Demo.py --dump-frames > frame_dump.txt
```

Review `frame_dump.txt`, `config.json`, and
[`docs/HARDWARE_VALIDATION.md`](docs/HARDWARE_VALIDATION.md) before permitting
hardware execution. The repository configuration contains three motors, a
conditional CAN-ID remap, and 23 A limits for two speed-mode motors, so it is
not a Gate 1 configuration.

For Gate 1, make a dedicated configuration containing exactly one mechanically
constrained motor, no unneeded CAN-ID remap or zeroing, an approved current
limit, and an approved low-motion trajectory. Then run with explicit intent:

```bash
python Demo.py --config config.gate1.json --execute-hardware --acknowledge-current-limits
```

Omit `--acknowledge-current-limits` only when that one motor has no configured
current-limit write. The additional acknowledgements are:

- `--allow-can-id-remap`: permits an immediate CAN-ID change when its source ID
  is discovered;
- `--allow-zero-position`: permits changing the mechanical zero;
- `--allow-multi-motor`: permits more than one configured motor after the
  one-motor gates have passed;
- `--acknowledge-current-limits`: confirms the configured ampere limits were
  mechanically reviewed.

After validation passes, `Demo.py` performs synchronous adapter setup and motor
discovery before starting the TX/RX workers. Configuration is sent in the
documented per-motor order, then one scheduler begins. Runtime records are
written under `logs/`, which is intentionally ignored by Git.

## Manual control interfaces

The browser portal is the recommended manual-control interface and the PySide
application remains available for desktop-only use. Both surfaces share the
same axis model, conversion ratios, hardware bridge, current limits, feedback
timeout, soft-stop ramp, and emergency-disable lifecycle.

### Browser portal (recommended)

Start the local portal on port 8125:

```powershell
python run_manual_control_web.py --host 127.0.0.1 --port 8125 --can-port COM5 --current-limit-a 3 --hoist-current-limit-a 9
```

Open `http://127.0.0.1:8125`. Server startup only opens the HTTP listener; it
does not open `COM5`, discover motors, enable output, or transmit CAN data.
The portal is intentionally a compact control surface without a duplicate
crane illustration: summary telemetry and safety state lead directly into the
three motor command bars.

Use the controls in this order:

1. **Connect COM5** enters adapter mode and discovers IDs 100, 101, and 102.
   Discovery uses the hardware-verified `DLC=1`, `data=00` identify request and
   does not enable a motor.
2. Review the discovered IDs, feedback age, measured values, and current limits.
3. While disarmed, edit each slow-speed field and select **Apply speed
   settings**. Live WebSocket updates preserve in-progress and unapplied edits.
4. Select **Arm** only when motion is safe. For each discovered motor, arming
   configures speed mode, enables the motor, applies its current limit, and
   publishes the first zero reference, matching the documented startup order.
5. Use the command bars or keyboard controls. **Soft stop** ramps every axis to
   zero before disable; **Emergency stop** prioritizes immediate disable.

Complete portal operation, API payloads, digital-twin integration, and failure
behavior are documented in
[`docs/MANUAL_CONTROL_PORTAL.md`](docs/MANUAL_CONTROL_PORTAL.md).

### PySide interface

Launch the dark engineering control demonstrator with:

```bash
python run_manual_control_demo.py
```

The default launch remains simulation-only and cannot transmit motor commands.
To expose the explicitly gated hardware controls on COM5 with a 3 A base limit
and a hoist-specific 9 A override, launch:

```bash
python run_manual_control_demo.py --hardware --port COM5 --current-limit-a 3 --hoist-current-limit-a 9
```

Hardware mode starts disconnected and disabled. Select **CONNECT COM5** to
enter adapter mode and discover configured motors; this does not enable them.
Press **Enter / Arm** only after the discovered IDs are shown. The page then
configures each available motor for speed mode, enables it, applies the manual
current limit, and publishes ramped references at 100 Hz. **Space / Soft Stop**
ramps every reference to zero before disabling motors. **Emergency Stop**, a
feedback timeout, window close, or a hardware fault disables output.

The interface profile follows the manual-control specification:

- Motor ID 100 - Slewing: `Q/W/E/R/T`;
- Motor ID 101 - Trolleying: `A/S/D/F/G`;
- Motor ID 102 - Hoisting: `Z/X/C/V/B`;
- `Space`: trapezoidal soft stop and disarm;
- `Enter`: arm or re-arm the available control mode.

Default slow-speed spin boxes and **Apply Speed Settings** are available only
while disarmed. Fast speeds are derived as twice the applied slow magnitude.
The selectable maxima are derived from each configured gear ratio so the 2x
fast gear reaches, but cannot exceed, the motor protocol limit of 30 rad/s.

| Axis | Default slow | Maximum slow | Maximum fast |
|---|---:|---:|---:|
| Slewing | 0.035 rad/s | 1.9995 rad/s | 3.9990 rad/s |
| Trolley | 0.120 m/s | 0.24225 m/s | 0.48450 m/s |
| Hoist | 0.050 m/s | 0.05250 m/s | 0.10500 m/s |

The bridge independently clamps every converted motor target to +/-30 rad/s,
including targets submitted outside the UI. Expanding the selectable speed
range does not change current limits. The documented launch keeps slewing and
trolley at 3 A while applying the explicit hoist override of 9 A. Both values
remain below the CyberGear 23 A parameter limit.

In hardware mode, displayed positions and measured speeds come from the latest
CAN feedback and are converted through `joint_euclidean.gear_ratio`. Only IDs
actually discovered on connect can receive manual references.

## Digital-twin API

The digital-twin project can consume:

| Interface | Purpose |
|---|---|
| `GET /api/state` | Complete hardware, control, axis, position, speed, and feedback-age snapshot |
| `WS /ws` | State snapshots at 20 Hz for live twin synchronization |
| `POST /api/connect` | Enter adapter mode and discover configured CAN IDs without enabling |
| `POST /api/arm` | Configure, current-limit, zero-reference, and enable discovered motors |
| `POST /api/gear` | Set one axis gear with `{"axis":"hoisting","gear":1}` |
| `POST /api/speeds` | Apply all disarmed slow-speed settings |
| `POST /api/soft-stop` | Ramp references to zero and disable |
| `POST /api/emergency-stop` | Latch urgent disable output |
| `POST /api/disconnect` | Disable, close COM, and block output |

CORS is enabled for local cross-project requests. The default bind address is
`127.0.0.1`; do not expose the control API on a LAN without adding
authentication and an external physical emergency-stop policy.

`POST /api/speeds` is accepted only while disarmed. Values are validated
against the per-axis slow-speed bounds, and fast speed remains exactly twice
the applied slow speed. Browser form drafts are local until **Apply speed
settings** succeeds; telemetry updates never overwrite an active draft.

## Main modules

- `communication/frame_parser.py`: persistent length-based AT frame parser.
- `communication/bus_manager.py`: queues, mailboxes, TX/RX workers, latest
  feedback cache, emergency latch, and timing records.
- `Cybergear.py`: validated YourCee/CyberGear protocol encoding plus startup,
  ordered configuration, and non-blocking runtime APIs.
- `control/scheduler.py`: one synchronized crane scheduler.
- `control/safety.py`: feedback-age watchdog.
- `control/experiment_logger.py`: asynchronous CSV logger with bounded history.
- `communication/metrics.py`: median, p95, p99, and maximum timing summaries.
- `manual_control_demo/hardware.py`: gated manual-control lifecycle, unit
  conversion, live feedback access, and disable/emergency handling.
- `manual_control_demo/web_runtime.py`: browser-independent 100 Hz control and
  feedback loop.
- `manual_control_demo/web_server.py`: local REST/WebSocket integration API and
  static portal server.
