// Local UI only. Motor commands remain owned by the Python control loop.
const el = id => document.getElementById(id);
const client = String(Date.now()) + Math.random();
let pending = Promise.resolve();
let held = false;
let filled = false;

async function request(path, data) {
  try {
    const response = await fetch(path, {
      method: 'POST', headers: {'Content-Type': 'application/json', 'X-BinPilot': 'tuning'},
      body: JSON.stringify(data)
    });
    const reply = await response.json();
    if (!response.ok) throw Error(reply.error || response.statusText);
    if (data.action !== 'heartbeat') el('notice').textContent = reply.message || '';
    return reply;
  } catch (error) {
    if (data.action !== 'heartbeat') el('notice').textContent = error.message;
    return null;
  }
}

function send(path, data) {
  // Serialize manual intent so a delayed press cannot overtake its release.
  if (path === '/control') {
    data.client = client;
    pending = pending.then(() => request(path, data));
    return pending;
  }
  return request(path, data);
}

function settings() {
  return {
    left: el('left').value, right: el('right').value, serial: el('serial').value,
    fallback: el('fallback').checked, rim: Number(el('rim').value), speed: Number(el('speed').value)
  };
}
function stopMotion() {
  held = false;
  return send('/control', {action: 'stop'});
}
el('start').onclick = () => send('/start', settings());
el('stop').onclick = stopMotion;
el('limits').onclick = async () => {
  await stopMotion();
  await send('/limits', {rim: Number(el('rim').value), speed: Number(el('speed').value)});
};
el('connection').onsubmit = async event => {
  event.preventDefault();
  await stopMotion();
  await send('/disconnect', {});
  if (await send('/connect', settings())) location.reload();
};
async function devices() {
  const data = await (await fetch('/devices')).json();
  el('devices').textContent = JSON.stringify(data, null, 2);
  for (const [id, values] of [['cams', data.cameras], ['ports', data.serial]]) {
    el(id).replaceChildren(...values.map(value => {
      const option = document.createElement('option');
      option.value = typeof value === 'string' ? value : value.device;
      option.label = typeof value === 'string' ? value : value.description;
      return option;
    }));
  }
}
el('refresh-devices').onclick = devices;
devices().catch(error => { el('notice').textContent = error.message; });

for (const [label, x, y, yaw] of [
  ['↖',-1,1,0], ['Forward',0,1,0], ['↗',1,1,0], ['Left',-1,0,0], ['Stop',0,0,0],
  ['Right',1,0,0], ['↙',-1,-1,0], ['Back',0,-1,0], ['↘',1,-1,0],
  ['Turn left',0,0,15], ['Turn right',0,0,-15]
]) {
  const button = document.createElement('button');
  button.textContent = label;
  button.onpointerdown = event => {
    event.preventDefault();
    button.setPointerCapture(event.pointerId);
    if (!x && !y && !yaw) { stopMotion(); return; }
    held = true;
    const magnitude = Math.hypot(x, y) || 1;
    send('/control', {action:'jog', vx:.15*x/magnitude, vy:.15*y/magnitude, omega:yaw});
  };
  button.onpointerup = button.onpointercancel = button.onlostpointercapture = () => {
    if (held) stopMotion();
  };
  el('jogs').append(button);
}
window.addEventListener('blur', () => { if (held) stopMotion(); });
document.addEventListener('visibilitychange', () => { if (document.hidden && held) stopMotion(); });
setInterval(() => {
  if (held && !document.hidden) send('/control', {action:'heartbeat'});
}, 200);

async function pollConsole() {
  try {
    const state = await (await fetch('/status')).json();
    if (!filled && Object.keys(state.selected || {}).length) {
      for (const key of ['left','right','serial','rim','speed']) el(key).value = state.selected[key] ?? '';
      el('fallback').checked = state.selected.fallback !== false;
      filled = true;
    }
    el('connection-summary').textContent = `${state.connection} | ${state.control_mode || 'stopped'} | ${state.desired_running ? 'Automatic requested' : 'Stopped'}`;
    el('device-summary').textContent = 'Cameras: ' + JSON.stringify(state.camera_devices || {});
    el('connection-error').textContent = state.error || '';
    el('console-state').textContent = JSON.stringify(state, null, 2);
  } catch (error) {
    el('connection-error').textContent = 'Cannot reach Pi: ' + error.message;
  }
  setTimeout(pollConsole, 500);
}
pollConsole();
