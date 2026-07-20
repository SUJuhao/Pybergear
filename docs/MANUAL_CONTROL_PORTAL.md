# Manual control portal

The FastAPI portal on port 8125 is the recommended operator surface for direct
control of the three crane motors. It is also the supported integration point
for the local digital-twin application. The page uses compact telemetry,
safety panels, and three motor command bars; crane visualization remains the
responsibility of the digital-twin display.

## Start and stop

Install the project dependencies, then launch:

```powershell
python run_manual_control_web.py --host 127.0.0.1 --port 8125 --can-port COM5 --current-limit-a 3 --hoist-current-limit-a 9
```

Open `http://127.0.0.1:8125`. Stop the server with `Ctrl+C` after output is
disarmed. Starting the process creates the web runtime but does not open the
serial port or send CAN frames.

The launch arguments are:

| Argument | Default | Purpose |
|---|---:|---|
| `--host` | `127.0.0.1` | HTTP bind address |
| `--port` | `8125` | HTTP/WebSocket port |
| `--config` | `config.json` | Motor IDs, baud rate, and conversion ratios |
| `--can-port` | `COM5` | YourCee USB-CAN serial port |
| `--current-limit-a` | `3.0` | Slewing and trolley current limit |
| `--hoist-current-limit-a` | `9.0` | Hoist-specific current limit |
| `--update-hz` | `100.0` | Hardware control-loop frequency |

## Safety state machine

The web listener, serial connection, and motor output are separate gates:

```text
HTTP READY -> CONNECTED/DISARMED -> ARMED -> SOFT STOPPING -> DISARMED
                  |                  |
                  +---- FAULT <------+---- EMERGENCY STOP
```

- **HTTP ready**: browser and API are available; COM remains unopened.
- **Connected/disarmed**: adapter setup and motor discovery are complete;
  command bars remain disabled and output is blocked.
- **Armed**: each available motor is configured for speed mode, enabled,
  current-limited, given its first zero reference, and then receives ramped
  references at 100 Hz.
- **Soft stopping**: all references ramp to zero before disable.
- **Fault/emergency**: output is disabled and motion cannot resume without an
  explicit recovery action.

Discovery is not an arm operation. The identify request is the verified
`DLC=1`, `data=00` exception described in
[`HARDWARE_VALIDATION.md`](HARDWARE_VALIDATION.md); it must not be padded to an
eight-byte payload.

## Axis controls

| Axis | CAN ID | Negative fast/slow | Stop | Positive slow/fast |
|---|---:|---|---|---|
| Slewing | 100 | `Q` / `W` | `E` | `R` / `T` |
| Trolley | 101 | `A` / `S` | `D` | `F` / `G` |
| Hoist | 102 | `Z` / `X` | `C` | `V` / `B` |

`Space` requests a soft stop and `Enter` requests arm. Gear buttons are
disabled unless the corresponding motor was discovered and the runtime is
armed.

Speed settings can be changed only while disarmed. Each field sets the slow
magnitude; fast magnitude is derived as `2 * slow`. A typed value remains a
local draft while WebSocket telemetry continues to update the rest of the
page. **Apply speed settings** validates and commits all three drafts as one
request. Invalid or out-of-range values are rejected without changing the
active settings.

| Axis | Default slow | Maximum slow | Maximum fast |
|---|---:|---:|---:|
| Slewing | 0.020 rad/s | 1.9995 rad/s | 3.9990 rad/s |
| Trolley | 0.005 m/s | 0.24225 m/s | 0.48450 m/s |
| Hoist | 0.002 m/s | 0.05250 m/s | 0.10500 m/s |

Converted motor references are independently clamped to the CyberGear
protocol limit of `+/-30 rad/s`, including references submitted through the
API rather than the page.

## Integration API

The local digital twin should use the WebSocket for live state and REST for
explicit operator actions:

```javascript
const stateSocket = new WebSocket("ws://127.0.0.1:8125/ws");
stateSocket.addEventListener("message", (event) => {
  const message = JSON.parse(event.data);
  if (message.type === "state") updateDigitalTwin(message.data);
});
```

REST endpoints:

| Method and path | Request body | Safety effect |
|---|---|---|
| `GET /api/health` | none | Read-only process and hardware state |
| `GET /api/state` | none | Read-only complete snapshot |
| `POST /api/connect` | none | Opens COM and discovers; does not enable |
| `POST /api/arm` | none | Configures and enables discovered motors |
| `POST /api/gear` | `{"axis":"hoisting","gear":1}` | Changes one armed axis command |
| `POST /api/speeds` | `{"speeds":{"slewing":0.02,"trolleying":0.005,"hoisting":0.002}}` | Updates disarmed settings |
| `POST /api/soft-stop` | none | Ramps all references to zero, then disables |
| `POST /api/emergency-stop` | none | Latches urgent disable output |
| `POST /api/disconnect` | none | Disables, closes COM, and blocks output |

The WebSocket publishes complete snapshots at 20 Hz. The hardware control loop
runs independently at the configured rate, so browser rendering or digital-
twin delays cannot stall motor command timing.

## Verification

Offline verification never opens COM or sends a motor command:

```powershell
python -m compileall -q .
python -m unittest discover -s tests -v
```

The automated suite covers connect/arm separation, speed validation, runtime
state serialization, emergency and soft-stop behavior, hardware conversion,
and static portal availability. Browser verification additionally checks that
an edited speed remains stable while live WebSocket updates continue.

For hardware commissioning, follow the staged gates in
[`HARDWARE_VALIDATION.md`](HARDWARE_VALIDATION.md). Do not substitute a browser
UI check for physical emergency-stop and feedback-timeout validation.

## Deployment boundary

The default host is loopback-only. CORS permits local cross-project requests,
but the API has no authentication. Do not bind it to a LAN address without an
authenticated control boundary, transport security, access logging, and an
independent physical emergency stop.
