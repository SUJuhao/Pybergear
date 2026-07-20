const axisRows = new Map(
  [...document.querySelectorAll(".axis-row")].map((row) => [row.dataset.axis, row])
);

const keyMap = {
  q: ["slewing", -2], w: ["slewing", -1], e: ["slewing", 0], r: ["slewing", 1], t: ["slewing", 2],
  a: ["trolleying", -2], s: ["trolleying", -1], d: ["trolleying", 0], f: ["trolleying", 1], g: ["trolleying", 2],
  z: ["hoisting", -2], x: ["hoisting", -1], c: ["hoisting", 0], v: ["hoisting", 1], b: ["hoisting", 2],
};

let latestState = null;
let socket = null;
let reconnectTimer = null;
const speedDrafts = new Map();
const dirtySpeedInputs = new Set();

const hardwareStatus = document.querySelector("#hardware-status");
const outputStatus = document.querySelector("#output-status");
const controlStatus = document.querySelector("#control-status");
const socketStatus = document.querySelector("#socket-status");
const statusLine = document.querySelector("#status-line");
const connectButton = document.querySelector("#connect-button");
const armButton = document.querySelector("#arm-button");
const applyButton = document.querySelector("#apply-button");

function setStatus(element, text, tone) {
  element.textContent = text;
  element.className = `status ${tone}`;
}

async function post(path, body = null) {
  const response = await fetch(path, {
    method: "POST",
    headers: body ? { "Content-Type": "application/json" } : {},
    body: body ? JSON.stringify(body) : null,
  });
  const payload = await response.json();
  if (!response.ok) throw new Error(payload.detail || `Request failed: ${response.status}`);
  if (payload.state) render(payload.state);
  return payload;
}

async function invoke(path, body = null) {
  try {
    return await post(path, body);
  } catch (error) {
    statusLine.textContent = error.message;
    return null;
  }
}

function connectSocket() {
  clearTimeout(reconnectTimer);
  const scheme = location.protocol === "https:" ? "wss" : "ws";
  socket = new WebSocket(`${scheme}://${location.host}/ws`);
  socket.addEventListener("open", () => setStatus(socketStatus, "TWIN LINKED", "live"));
  socket.addEventListener("message", (event) => {
    const message = JSON.parse(event.data);
    if (message.type === "state") render(message.data);
  });
  socket.addEventListener("close", () => {
    setStatus(socketStatus, "TWIN OFFLINE", "fault");
    reconnectTimer = setTimeout(connectSocket, 1000);
  });
}

function render(state) {
  latestState = state;
  const hardware = state.hardware;
  const control = state.control;
  const connected = hardware.connected;
  const armed = hardware.armed;

  setStatus(
    hardwareStatus,
    hardware.state === "FAULT" ? "HARDWARE FAULT" : connected ? "HARDWARE CONNECTED" : "HARDWARE DISCONNECTED",
    hardware.state === "FAULT" ? "fault" : connected ? "live" : "neutral"
  );
  setStatus(outputStatus, armed ? "OUTPUT LIVE" : "OUTPUT BLOCKED", armed ? "live" : "neutral");
  setStatus(controlStatus, control.state, control.state === "ARMED" ? "live" : control.state === "SOFT STOPPING" ? "warning" : "neutral");
  statusLine.textContent = hardware.last_error || control.status;
  document.querySelector("#adapter-value").textContent = hardware.port;

  const availableIds = [];
  const ages = [];
  for (const [name, axis] of Object.entries(state.axes)) {
    const row = axisRows.get(name);
    row.classList.toggle("active", axis.gear !== 0 && control.state === "ARMED");
    row.querySelector(".availability").textContent = axis.available ? "CAN online" : "Unavailable";
    row.querySelector(".availability").classList.toggle("online", axis.available);
    row.querySelectorAll(".gear-control button").forEach((button) => {
      const gear = Number(button.dataset.gear);
      button.disabled = !axis.available || control.state !== "ARMED";
      button.classList.toggle("selected", gear === axis.gear && control.state === "ARMED");
    });

    const input = row.querySelector("[data-speed-input]");
    input.min = axis.minimum_speed;
    input.max = axis.maximum_speed;
    input.disabled = control.state !== "DISARMED";
    if (!dirtySpeedInputs.has(name)) {
      speedDrafts.set(name, axis.default_speed);
      input.value = axis.default_speed.toFixed(4);
    } else if (document.activeElement !== input) {
      input.value = Number(speedDrafts.get(name)).toFixed(4);
    }
    row.querySelector("[data-fast-speed]").textContent = `${axis.fast_speed.toFixed(4)} ${axis.unit}`;
    row.querySelector("[data-reference]").textContent = `${axis.reference_speed.toFixed(4)} ${axis.unit}`;
    row.querySelector("[data-measured]").textContent = `${axis.measured_speed.toFixed(4)} ${axis.unit}`;
    row.querySelector("[data-position]").textContent = name === "slewing"
      ? `${(axis.position * 180 / Math.PI).toFixed(1)} deg`
      : `${axis.position.toFixed(4)} m`;
    row.querySelector("[data-current]").textContent = `${axis.current_limit_a.toFixed(1)} A`;
    if (axis.available) availableIds.push(axis.motor_id);
    if (axis.feedback_age_s !== null) ages.push(axis.feedback_age_s);
  }

  document.querySelector("#discovered-value").textContent = availableIds.length ? availableIds.join(", ") : "None";
  const feedbackText = ages.length ? `${(Math.max(...ages) * 1000).toFixed(0)} ms` : "--";
  document.querySelector("#feedback-value").textContent = feedbackText;
  document.querySelector("#metric-slew").textContent = `${(state.axes.slewing.position * 180 / Math.PI).toFixed(1)} deg`;
  document.querySelector("#metric-trolley").textContent = `${state.axes.trolleying.position.toFixed(3)} m`;
  document.querySelector("#metric-hoist").textContent = `${state.axes.hoisting.position.toFixed(3)} m`;
  document.querySelector("#metric-command").textContent = control.state;
  document.querySelector("#metric-feedback").textContent = feedbackText;
  document.querySelector("#metric-motors").textContent = `${availableIds.length} / 3`;
  document.querySelector("#safety-output").textContent = armed ? "LIVE" : "BLOCKED";
  document.querySelector("#safety-output").classList.toggle("live", armed);
  document.querySelector("#safety-control").textContent = control.state;
  connectButton.disabled = hardware.state === "CONNECTING" || connected;
  armButton.disabled = hardware.state !== "CONNECTED";
  applyButton.disabled = control.state !== "DISARMED";
}

for (const [axis, row] of axisRows) {
  row.querySelectorAll(".gear-control button").forEach((button) => {
    button.addEventListener("click", () => invoke("/api/gear", { axis, gear: Number(button.dataset.gear) }));
  });
  row.querySelector("[data-speed-input]").addEventListener("input", (event) => {
    const value = Number(event.target.value);
    speedDrafts.set(axis, value);
    dirtySpeedInputs.add(axis);
    if (Number.isFinite(value)) {
      row.querySelector("[data-fast-speed]").textContent = `${(value * 2).toFixed(4)} ${latestState?.axes[axis].unit || ""}`;
    }
  });
}

connectButton.addEventListener("click", () => invoke("/api/connect"));
armButton.addEventListener("click", () => invoke("/api/arm"));
document.querySelector("#soft-stop-button").addEventListener("click", () => invoke("/api/soft-stop"));
document.querySelector("#emergency-button").addEventListener("click", () => invoke("/api/emergency-stop"));
document.querySelector("#disconnect-button").addEventListener("click", () => invoke("/api/disconnect"));
applyButton.addEventListener("click", async () => {
  const speeds = {};
  for (const [axis, row] of axisRows) {
    const input = row.querySelector("[data-speed-input]");
    const value = dirtySpeedInputs.has(axis)
      ? Number(speedDrafts.get(axis))
      : Number(input.value);
    if (!Number.isFinite(value)) {
      statusLine.textContent = `${axis} speed must be a number.`;
      input.focus();
      return;
    }
    speeds[axis] = value;
  }
  const result = await invoke("/api/speeds", { speeds });
  if (result) {
    dirtySpeedInputs.clear();
    render(result.state);
  }
});

window.addEventListener("keydown", (event) => {
  if (event.target instanceof HTMLInputElement || event.repeat) return;
  const key = event.key.toLowerCase();
  if (keyMap[key]) {
    event.preventDefault();
    const [axis, gear] = keyMap[key];
    invoke("/api/gear", { axis, gear });
  } else if (event.code === "Space") {
    event.preventDefault();
    invoke("/api/soft-stop");
  } else if (event.key === "Enter") {
    event.preventDefault();
    invoke("/api/arm");
  }
});

fetch("/api/state").then((response) => response.json()).then(render).catch((error) => {
  statusLine.textContent = error.message;
});
connectSocket();
