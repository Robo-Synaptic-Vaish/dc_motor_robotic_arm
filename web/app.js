const MAX_POINTS = 200;
const history = [];

const $ = (id) => document.getElementById(id);

function fmt(val, digits = 3) {
  return val === null || val === undefined || Number.isNaN(val)
    ? '—'
    : Number(val).toFixed(digits);
}

function setPill(id, ok, text) {
  const el = $(id);
  el.classList.remove('ok', 'bad');
  el.classList.add(ok ? 'ok' : 'bad');
  el.querySelector('strong').textContent = text;
}

function drawChart(canvasId, seriesList) {
  const canvas = $(canvasId);
  if (!canvas) return;
  const dpr = window.devicePixelRatio || 1;
  const rect = canvas.getBoundingClientRect();
  const w = Math.max(200, Math.floor(rect.width));
  const h = Math.max(120, Math.floor(rect.height));
  if (canvas.width !== w * dpr || canvas.height !== h * dpr) {
    canvas.width = w * dpr;
    canvas.height = h * dpr;
  }

  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);

  const pad = { top: 12, right: 12, bottom: 20, left: 46 };
  const pw = w - pad.left - pad.right;
  const ph = h - pad.top - pad.bottom;

  const valid = history.filter((p) => p.t !== null);
  if (valid.length < 2) {
    ctx.fillStyle = '#6b7280';
    ctx.font = '12px monospace';
    ctx.fillText('Waiting for live ROS 2 telemetry...', pad.left + 10, h / 2);
    return;
  }

  const tMin = valid[0].t;
  const tMax = Math.max(tMin + 0.1, valid[valid.length - 1].t);

  let yMin = Infinity;
  let yMax = -Infinity;
  for (const s of seriesList) {
    for (const p of valid) {
      const v = p[s.key];
      if (v !== null && v !== undefined) {
        if (v < yMin) yMin = v;
        if (v > yMax) yMax = v;
      }
    }
  }
  if (!Number.isFinite(yMin)) return;
  if (Math.abs(yMax - yMin) < 1e-4) {
    yMin -= 0.5;
    yMax += 0.5;
  } else {
    const margin = (yMax - yMin) * 0.12;
    yMin -= margin;
    yMax += margin;
  }

  // Grid & axes
  ctx.strokeStyle = '#1f2a37';
  ctx.lineWidth = 1;
  ctx.fillStyle = '#9ca3af';
  ctx.font = '10px monospace';
  for (let i = 0; i <= 4; i++) {
    const y = pad.top + (ph * i) / 4;
    ctx.beginPath();
    ctx.moveTo(pad.left, y);
    ctx.lineTo(w - pad.right, y);
    ctx.stroke();
    const val = yMax - ((yMax - yMin) * i) / 4;
    ctx.fillText(val.toFixed(2), 4, y + 3);
  }
  ctx.fillText(`${tMin.toFixed(1)}s`, pad.left, h - 5);
  ctx.fillText(`${tMax.toFixed(1)}s`, w - pad.right - 36, h - 5);

  // Zero reference line
  if (yMin < 0 && yMax > 0) {
    const y0 = pad.top + ((yMax - 0) / (yMax - yMin)) * ph;
    ctx.strokeStyle = '#374151';
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.moveTo(pad.left, y0);
    ctx.lineTo(w - pad.right, y0);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  for (const s of seriesList) {
    ctx.strokeStyle = s.color;
    ctx.lineWidth = 2;
    ctx.beginPath();
    let started = false;
    for (const p of valid) {
      const v = p[s.key];
      if (v === null || v === undefined) continue;
      const x = pad.left + ((p.t - tMin) / (tMax - tMin)) * pw;
      const y = pad.top + ((yMax - v) / (yMax - yMin)) * ph;
      if (!started) {
        ctx.moveTo(x, y);
        started = true;
      } else {
        ctx.lineTo(x, y);
      }
    }
    ctx.stroke();
  }
}

function updateUI(snap) {
  const st = snap.status || {};
  setPill('pill-ros', !!st.ros_connected, st.ros_connected ? 'CONNECTED' : 'DOWN');
  setPill('pill-gz', !!st.gazebo_connected, st.gazebo_connected ? 'CONNECTED' : 'DISCONNECTED');
  setPill('pill-motor', !!st.motor_connected, st.motor_connected ? 'ACTIVE' : 'OFFLINE');
  $('val-sim-time').textContent = fmt(st.sim_time, 2);

  const m = snap.motor;
  if (m) {
    const deg = m.position !== null ? (m.position * 180) / Math.PI : null;
    $('m-pos-rad').textContent = fmt(m.position, 4);
    $('m-pos-deg').textContent = fmt(deg, 2);
    $('m-vel').textContent = fmt(m.velocity, 4);
    $('m-target-vel').textContent = fmt(m.target_speed, 3);
    $('m-err').textContent = fmt(m.speed_error, 4);
    $('m-limit').textContent = m.at_limit ? 'AT LIMIT' : 'OK';
    $('m-volt').textContent = fmt(m.voltage, 3);
    $('m-curr').textContent = fmt(m.current, 4);
    $('m-bemf').textContent = fmt(m.back_emf, 4);
    $('m-te').textContent = fmt(m.motor_torque, 4);
    $('m-tl').textContent = fmt(m.load_torque, 3);
    $('m-tnet').textContent = fmt(m.net_torque, 4);

    const db = $('badge-disturbance');
    db.textContent = m.disturbance_active ? 'ACTIVE (0.2 Nm)' : 'INACTIVE (0.0 Nm)';
    db.className = m.disturbance_active ? 'badge warn' : 'badge active';

    // Append to graph buffer only on new sim_time
    const last = history[history.length - 1];
    if (!last || m.sim_time !== last.t) {
      if (last && m.sim_time < last.t) history.length = 0; // Sim reset
      history.push({
        t: m.sim_time,
        vel: m.velocity,
        target: m.target_speed,
        curr: m.current,
        volt: m.voltage,
        te: m.motor_torque,
        tl: m.load_torque,
        pos: m.position,
      });
      if (history.length > MAX_POINTS) history.shift();
    }
  } else {
    ['m-pos-rad', 'm-pos-deg', 'm-vel', 'm-target-vel', 'm-err', 'm-limit',
     'm-volt', 'm-curr', 'm-bemf', 'm-te', 'm-tl', 'm-tnet'].forEach((id) => {
      $(id).textContent = '—';
    });
    const db = $('badge-disturbance');
    db.textContent = 'UNAVAILABLE';
    db.className = 'badge';
  }

  // Joint list + SVG arm pose
  const j = snap.joints || {};
  $('j-base').textContent = j.base_yaw_joint !== undefined ? `${fmt(j.base_yaw_joint, 3)} rad` : '—';
  $('j-shoulder').textContent = j.shoulder_pitch_joint !== undefined ? `${fmt(j.shoulder_pitch_joint, 3)} rad` : '—';
  $('j-elbow').textContent = j.elbow_pitch_joint !== undefined ? `${fmt(j.elbow_pitch_joint, 3)} rad` : '—';
  $('j-wrist').textContent = j.wrist_pitch_joint !== undefined ? `${fmt(j.wrist_pitch_joint, 3)} rad` : '—';
  $('j-grip').textContent =
    j.gripper_left_joint !== undefined
      ? `${fmt(j.gripper_left_joint, 3)} / ${fmt(j.gripper_right_joint, 3)} m`
      : '—';

  const shDeg = ((j.shoulder_pitch_joint || 0) * 180) / Math.PI;
  const elDeg = ((j.elbow_pitch_joint || 0) * 180) / Math.PI;
  const wrDeg = ((j.wrist_pitch_joint || 0) * 180) / Math.PI;
  $('svg-shoulder').setAttribute('transform', `translate(130, 140) rotate(${shDeg.toFixed(1)})`);
  $('svg-elbow').setAttribute('transform', `translate(0, -62) rotate(${elDeg.toFixed(1)})`);
  $('svg-wrist').setAttribute('transform', `translate(0, -50) rotate(${wrDeg.toFixed(1)})`);

  // Recording status
  const rec = snap.recording || {};
  const rb = $('badge-rec');
  rb.textContent = rec.active ? 'RECORDING' : 'IDLE';
  rb.className = rec.active ? 'badge rec' : 'badge';
  $('val-rec-samples').textContent = rec.sample_count ?? 0;
  $('val-rec-duration').textContent = fmt(rec.duration_s, 2);
  $('val-rec-file').textContent = rec.filename || 'No file recorded yet';
  $('btn-rec-start').disabled = !!rec.active;
  $('btn-rec-stop').disabled = !rec.active;
  $('btn-rec-download').disabled = !rec.filename || !!rec.active;

  drawChart('chart-speed', [
    { key: 'vel', color: '#38bdf8' },
    { key: 'target', color: '#f59e0b' },
  ]);
  drawChart('chart-current', [{ key: 'curr', color: '#38bdf8' }]);
  drawChart('chart-voltage', [{ key: 'volt', color: '#f59e0b' }]);
  drawChart('chart-torque', [
    { key: 'te', color: '#10b981' },
    { key: 'tl', color: '#f43f5e' },
  ]);
  drawChart('chart-position', [{ key: 'pos', color: '#38bdf8' }]);
}

async function postJson(url, payload) {
  const res = await fetch(url, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(payload),
  });
  return res.json();
}

// Controls
$('speed-slider').addEventListener('input', (e) => {
  $('speed-input').value = e.target.value;
});
$('speed-input').addEventListener('input', (e) => {
  $('speed-slider').value = e.target.value;
});
$('btn-apply-speed').addEventListener('click', () => {
  postJson('/api/motor/target_speed', { speed: parseFloat($('speed-input').value) || 0.0 });
});
$('btn-zero-speed').addEventListener('click', () => {
  $('speed-slider').value = '0.0';
  $('speed-input').value = '0.0';
  postJson('/api/motor/target_speed', { speed: 0.0 });
});
$('btn-dist-on').addEventListener('click', () => postJson('/api/motor/disturbance', { enabled: true }));
$('btn-dist-off').addEventListener('click', () => postJson('/api/motor/disturbance', { enabled: false }));

$('btn-rec-start').addEventListener('click', () => {
  postJson('/api/record/start', { experiment: $('exp-name').value });
});
$('btn-rec-stop').addEventListener('click', () => {
  postJson('/api/record/stop', {});
});
$('btn-rec-download').addEventListener('click', () => {
  window.location.href = '/api/record/download';
});

// SSE Connection with automatic reconnect
function connectSSE() {
  const es = new EventSource('/api/stream');
  es.onopen = () => setPill('pill-sse', true, 'LIVE');
  es.onmessage = (evt) => {
    setPill('pill-sse', true, 'LIVE');
    updateUI(JSON.parse(evt.data));
  };
  es.onerror = () => {
    setPill('pill-sse', false, 'RECONNECTING');
    setPill('pill-ros', false, 'DISCONNECTED');
    setPill('pill-gz', false, 'DISCONNECTED');
    setPill('pill-motor', false, 'OFFLINE');
  };
}

connectSSE();
