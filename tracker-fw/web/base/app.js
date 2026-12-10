// Tracker Base web UI. Data arrives over WebSocket /ws as the same JSON lines the base prints on serial.
'use strict';
const $ = (id) => document.getElementById(id);
const FT = 3.280839895, MI = 1609.344, MPH = 2.236936292;
const CP = ['N','NNE','NE','ENE','E','ESE','SE','SSE','S','SSW','SW','WSW','W','WNW','NW','NNW'];
const STALE_MS = 10000, TRACK_MAX = 2000;
const STORE_VER = 4;   // bump when the saved shape changes; older saved state is discarded
try { if (+localStorage.getItem('ver') !== STORE_VER) { localStorage.removeItem('tracks'); localStorage.removeItem('sel'); localStorage.setItem('ver', STORE_VER); } } catch (e) {}
const num = (v, d = 0) => (typeof v === 'number' && isFinite(v) ? v : d);   // tolerate missing fields

const state = {
  units: localStorage.getItem('units') || 'imperial',
  trackers: new Map(),          // id -> {last, rxAt, track: [[lat,lon,alt,t]], marker, line}
  selected: localStorage.getItem('sel') || null,
  base: null,                   // {lat,lon,alt,src,mode,sats}
  follow: true,
  ws: null, wsOk: false,
};

// ---------------- units ----------------
const fmt = {
  dist(m) { if (m == null) return '—';
    if (state.units === 'imperial') { const ft = m * FT; return ft < 2640 ? `${ft.toFixed(0)} ft` : `${(m / MI).toFixed(m / MI < 100 ? 2 : 0)} mi`; }
    return m < 1000 ? `${m.toFixed(0)} m` : `${(m / 1000).toFixed(m < 1e5 ? 2 : 0)} km`; },
  alt(m) { return m == null ? '—' : state.units === 'imperial' ? `${(m * FT).toFixed(0)} ft` : `${m.toFixed(0)} m`; },
  hgt(m) { if (m == null) return '—'; const v = Math.round(state.units === 'imperial' ? m * FT : m);
    return `${v >= 0 ? '+' : ''}${v} ${state.units === 'imperial' ? 'ft' : 'm'}`; },
  spd(v) { return v == null ? '—' : state.units === 'imperial' ? `${(v * MPH).toFixed(0)} mph` : `${v.toFixed(1)} m/s`; },
  vs(v) { if (v == null) return '—'; const x = state.units === 'imperial' ? v * FT : v;
    return `${x >= 0 ? '+' : ''}${x.toFixed(1)} ${state.units === 'imperial' ? 'ft/s' : 'm/s'}`; },
};
const fmtAge = (ms) => ms < 120000 ? `${(ms / 1000).toFixed(0)} s` : ms < 7200000 ? `${(ms / 60000).toFixed(0)} min` : `${(ms / 3600000).toFixed(1)} h`;
const cp = (az) => CP[Math.floor(((az % 360) + 371.25) / 22.5) % 16];
const STATES = ['PAD', 'BOOST', 'COAST', 'DESCENT', 'LANDED', '?', '?', '—'];

// ---------------- geo (mirrors lib/geo for client-side calcs on stale/base changes) ----------------
function toEcef(lat, lon, h) { const a = 6378137, f = 1 / 298.257223563, e2 = f * (2 - f), d = Math.PI / 180;
  const s = Math.sin(lat * d), c = Math.cos(lat * d), N = a / Math.sqrt(1 - e2 * s * s);
  return [(N + h) * c * Math.cos(lon * d), (N + h) * c * Math.sin(lon * d), (N * (1 - e2) + h) * s]; }
function look(b, t) { const d = Math.PI / 180, o = toEcef(b.lat, b.lon, b.alt), p = toEcef(t.lat, t.lon, t.alt);
  const dx = p[0] - o[0], dy = p[1] - o[1], dz = p[2] - o[2], sl = Math.sin(b.lat * d), cl = Math.cos(b.lat * d),
        so = Math.sin(b.lon * d), co = Math.cos(b.lon * d);
  const e = -so * dx + co * dy, n = -sl * co * dx - sl * so * dy + cl * dz, u = cl * co * dx + cl * so * dy + sl * dz;
  const hz = Math.hypot(e, n); let az = Math.atan2(e, n) / d; if (az < 0) az += 360;
  return { az, el: Math.atan2(u, hz) / d, rng: Math.hypot(hz, u), gnd: hz, u }; }

// ---------------- map ----------------
const map = L.map('map', { zoomControl: true, attributionControl: true }).setView([43.09, -89.35], 15);
const tileUrl = 'https://tile.openstreetmap.org/{z}/{x}/{y}.png';
L.tileLayer(tileUrl, { maxZoom: 18, attribution: '© OpenStreetMap' }).addTo(map);
const baseMarker = L.circleMarker([0, 0], { radius: 7, color: '#111', weight: 2, fillColor: '#fbbf24', fillOpacity: 1 });
map.on('dragstart', () => setFollow(false));

function setFollow(on) { state.follow = on; $('follow').classList.toggle('on', on); }
$('follow').onclick = () => { setFollow(!state.follow); fitView(); };

function trackerColor(id) { const h = (parseInt(id, 16) * 137) % 360; return `hsl(${h} 80% 45%)`; }

function ensureLayers(t, id) {
  if (t.marker) return;
  const col = trackerColor(id);
  t.line = L.polyline([], { color: col, weight: 3, opacity: 0.85 }).addTo(map);
  t.marker = L.circleMarker([0, 0], { radius: 8, color: '#fff', weight: 2, fillColor: col, fillOpacity: 1 })
    .addTo(map).bindTooltip(id, { permanent: true, direction: 'right', offset: [8, 0] });
  t.marker.on('click', () => select(id));
}

function fitView() {
  if (!state.follow) return;
  const t = state.trackers.get(state.selected);
  const pts = [];
  if (t && t.last && t.last.fix) pts.push([t.last.lat, t.last.lon]);
  if (state.base) pts.push([state.base.lat, state.base.lon]);
  if (pts.length === 1) map.setView(pts[0], Math.max(map.getZoom(), 16));
  else if (pts.length === 2) map.fitBounds(pts, { padding: [40, 40], maxZoom: 17 });
}

// ---------------- radar ----------------
function drawRadar() {
  const cv = $('radar'), g = cv.getContext('2d'), W = cv.width, R = W / 2 - 14, cx = W / 2, cy = W / 2;
  const css = getComputedStyle(document.documentElement);
  const fg = css.getPropertyValue('--fg'), mu = css.getPropertyValue('--muted'), ln = css.getPropertyValue('--line'),
        ac = css.getPropertyValue('--accent');
  g.clearRect(0, 0, W, W);
  g.strokeStyle = ln; g.lineWidth = 1;
  for (const f of [1 / 3, 2 / 3, 1]) { g.beginPath(); g.arc(cx, cy, R * f, 0, 2 * Math.PI); g.stroke(); }
  g.beginPath(); g.moveTo(cx, cy - R); g.lineTo(cx, cy + R); g.moveTo(cx - R, cy); g.lineTo(cx + R, cy); g.stroke();
  g.fillStyle = mu; g.font = '12px system-ui'; g.textAlign = 'center'; g.textBaseline = 'middle';
  g.fillText('N', cx, cy - R - 8); g.fillText('S', cx, cy + R + 8); g.fillText('E', cx + R + 8, cy); g.fillText('W', cx - R - 8, cy);
  if (!state.base) { g.fillStyle = mu; g.fillText('no base position', cx, cy); return; }
  // scale ring = next nice distance above max range
  let maxR = 0; const looks = [];
  for (const [id, t] of state.trackers) if (t.last && t.last.fix) {
    const lk = look(state.base, t.last); looks.push([id, lk, t]); maxR = Math.max(maxR, lk.gnd); }
  const nice = [50, 100, 200, 500, 1000, 2000, 5000, 1e4, 2e4, 5e4, 1e5, 2e5];
  const scale = nice.find((v) => v >= maxR * 1.1) || maxR * 1.2;
  g.fillStyle = mu; g.textAlign = 'left'; g.fillText(fmt.dist(scale), cx + 4, cy - R + 10);
  for (const [id, lk, t] of looks) {
    const r = Math.min(1, lk.gnd / scale) * R, a = lk.az * Math.PI / 180;
    const x = cx + r * Math.sin(a), y = cy - r * Math.cos(a);
    const stale = Date.now() - t.rxAt > STALE_MS;
    g.fillStyle = stale ? mu : trackerColor(id);
    g.beginPath(); g.arc(x, y, id === state.selected ? 8 : 6, 0, 2 * Math.PI); g.fill();
    if (id === state.selected) { g.strokeStyle = ac; g.lineWidth = 2; g.beginPath(); g.moveTo(cx, cy); g.lineTo(x, y); g.stroke(); }
    g.fillStyle = fg; g.fillText(id, x + 10, y);
  }
  g.fillStyle = fg; g.beginPath(); g.arc(cx, cy, 4, 0, 2 * Math.PI); g.fill();
}

// ---------------- rocket attitude display ----------------
// Tracker sends rocket-frame angles: pitch = nose elevation (+90 up), hdg = compass direction the nose
// leans toward, roll = spin about the long axis. The T-Beam's top edge is the nose.
const att = { el: 90, az: 0, spin: 0, tEl: 90, tAz: 0, tSpin: 0, valid: false, stale: true };
function angDiff(a, b) { return ((a - b + 540) % 360) - 180; }
function setAttitude(l, stale) {
  att.valid = !!(l && l.att); att.stale = stale;
  if (!att.valid) return;
  att.tEl = num(l.pitch, 90); att.tAz = num(l.hdg); att.tSpin = num(l.roll);
}
function cssVar(n) { return getComputedStyle(document.documentElement).getPropertyValue(n).trim(); }

// --- tiny 3D: rocket mesh in its own frame (z = long axis, nose at +z), viewed from a fixed camera
//     looking north-ish and slightly down, so "straight up" draws vertical on screen.
function rocketMesh() {
  const segs = 16, tris = [];
  const ring = (z, r) => Array.from({ length: segs }, (_, i) => { const a = i / segs * 2 * Math.PI; return [r * Math.cos(a), r * Math.sin(a), z]; });
  const body0 = ring(-1.0, 0.16), body1 = ring(0.55, 0.16), tip = [0, 0, 1.05];
  for (let i = 0; i < segs; i++) {
    const j = (i + 1) % segs, stripe = i === 0 || i === 1;          // painted stripe marks the "face" side (spin)
    tris.push({ v: [body0[i], body0[j], body1[j]], c: stripe ? 'stripe' : 'body' });
    tris.push({ v: [body0[i], body1[j], body1[i]], c: stripe ? 'stripe' : 'body' });
    tris.push({ v: [body1[i], body1[j], tip], c: 'nose' });
    tris.push({ v: [body0[j], body0[i], [0, 0, -1.0]], c: 'base' });
  }
  for (let f = 0; f < 4; f++) {                                     // 4 fins
    const a = f * Math.PI / 2 + Math.PI / 4, ca = Math.cos(a), sa = Math.sin(a);
    const p = (r, z) => [r * ca, r * sa, z];
    tris.push({ v: [p(0.16, -0.55), p(0.16, -1.0), p(0.48, -1.05)], c: 'fin' });
    tris.push({ v: [p(0.16, -0.55), p(0.48, -1.05), p(0.48, -0.9)], c: 'fin' });
  }
  return tris;
}
const MESH = rocketMesh();

// rocket frame -> earth (x north, y east, z up): spin about z, then tilt the nose by (90-el) toward azimuth az
function rocketToEarth(v, el, az, spin) {
  const d = Math.PI / 180, s = spin * d, t = (90 - el) * d, a = az * d;
  let [x, y, z] = v;
  [x, y] = [x * Math.cos(s) - y * Math.sin(s), x * Math.sin(s) + y * Math.cos(s)];       // spin
  [x, z] = [x * Math.cos(t) + z * Math.sin(t), -x * Math.sin(t) + z * Math.cos(t)];      // tilt toward +x (north)
  [x, y] = [x * Math.cos(a) - y * Math.sin(a), x * Math.sin(a) + y * Math.cos(a)];       // rotate lean to azimuth
  return [x, y, z];
}
// camera: 25 deg above the horizon, looking from the south-east toward the north-west
function project(p, W) {
  const d = Math.PI / 180, yaw = -135 * d, pit = 25 * d;
  let [x, y, z] = p;
  [x, y] = [x * Math.cos(yaw) - y * Math.sin(yaw), x * Math.sin(yaw) + y * Math.cos(yaw)];
  // earth frame is (N, E, Up) = left-handed, so screen-x takes -y to keep east to the right of north
  const sx = -y, sy = -(z * Math.cos(pit) - x * Math.sin(pit)), depth = z * Math.sin(pit) + x * Math.cos(pit);
  const sc = W * 0.36;
  return [W / 2 + sx * sc, W * 0.52 + sy * sc, depth];
}

function drawRocket() {
  const cv = $('rocket3d'), g = cv.getContext('2d'), W = cv.width;
  const ln = cssVar('--line'), mu = cssVar('--muted'), fg = cssVar('--fg'), ac = cssVar('--accent');
  g.clearRect(0, 0, W, W);
  // ground grid (horizontal plane) with compass labels
  g.strokeStyle = ln; g.lineWidth = 1;
  for (let k = -2; k <= 2; k++) {
    const a = project([k * 0.5, -1, -1.1], W), b = project([k * 0.5, 1, -1.1], W);
    const c = project([-1, k * 0.5, -1.1], W), e = project([1, k * 0.5, -1.1], W);
    g.beginPath(); g.moveTo(a[0], a[1]); g.lineTo(b[0], b[1]); g.moveTo(c[0], c[1]); g.lineTo(e[0], e[1]); g.stroke();
  }
  g.fillStyle = mu; g.font = 'bold 13px system-ui'; g.textAlign = 'center'; g.textBaseline = 'middle';
  for (const [lbl, v] of [['N', [1.25, 0, -1.1]], ['E', [0, 1.25, -1.1]], ['S', [-1.25, 0, -1.1]], ['W', [0, -1.25, -1.1]]]) {
    const p = project(v, W); g.fillText(lbl, p[0], p[1]);
  }
  // vertical reference line
  const v0 = project([0, 0, -1.1], W), v1 = project([0, 0, 1.25], W);
  g.setLineDash([4, 4]); g.strokeStyle = mu; g.beginPath(); g.moveTo(v0[0], v0[1]); g.lineTo(v1[0], v1[1]); g.stroke(); g.setLineDash([]);
  // shadow: nose projected onto the ground shows lean direction
  const nose = rocketToEarth([0, 0, 1.05], att.el, att.az, att.spin), tail = rocketToEarth([0, 0, -1.0], att.el, att.az, att.spin);
  const s0 = project([tail[0], tail[1], -1.1], W), s1 = project([nose[0], nose[1], -1.1], W);
  g.strokeStyle = 'rgba(0,0,0,.25)'; g.lineWidth = 8; g.lineCap = 'round'; g.beginPath(); g.moveTo(s0[0], s0[1]); g.lineTo(s1[0], s1[1]); g.stroke();
  // mesh, painter's algorithm with simple lambert shading
  const live = att.valid && !att.stale;
  const col = { body: live ? [230, 232, 236] : [150, 155, 165], nose: live ? [220, 38, 38] : [120, 90, 90],
                fin: live ? [37, 99, 235] : [100, 110, 140], stripe: live ? [17, 24, 39] : [80, 80, 90], base: [60, 60, 60] };
  const light = [0.4, 0.3, 0.86];
  const faces = MESH.map((t) => {
    const e = t.v.map((v) => rocketToEarth(v, att.el, att.az, att.spin));
    const p = e.map((v) => project(v, W));
    const u = [e[1][0] - e[0][0], e[1][1] - e[0][1], e[1][2] - e[0][2]], w = [e[2][0] - e[0][0], e[2][1] - e[0][1], e[2][2] - e[0][2]];
    const n = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]];
    const nl = Math.hypot(...n) || 1, lam = Math.abs((n[0] * light[0] + n[1] * light[1] + n[2] * light[2]) / nl);
    return { p, depth: (p[0][2] + p[1][2] + p[2][2]) / 3, c: col[t.c], lam };
  }).sort((a, b) => a.depth - b.depth);
  for (const f of faces) {
    const k = 0.45 + 0.55 * f.lam;
    g.fillStyle = `rgb(${f.c[0] * k | 0},${f.c[1] * k | 0},${f.c[2] * k | 0})`;
    g.beginPath(); g.moveTo(f.p[0][0], f.p[0][1]); g.lineTo(f.p[1][0], f.p[1][1]); g.lineTo(f.p[2][0], f.p[2][1]); g.closePath(); g.fill();
  }
  if (!att.valid) {
    g.fillStyle = 'rgba(0,0,0,.55)'; g.fillRect(W / 2 - 80, W - 34, 160, 26);
    g.fillStyle = '#fff'; g.font = '13px system-ui'; g.fillText('NO ATTITUDE DATA', W / 2, W - 21);
  }
}

// Top-down tilt dial: dot distance from centre = tilt (0..90), angle = lean direction; plus a spin gauge.
function drawTiltDial() {
  const cv = $('tiltDial'), g = cv.getContext('2d'), W = cv.width, H = cv.height;
  const ln = cssVar('--line'), mu = cssVar('--muted'), fg = cssVar('--fg'), ac = cssVar('--accent'), bad = cssVar('--bad');
  g.clearRect(0, 0, W, H);
  const R = H / 2 - 10, cx = H / 2, cy = H / 2;
  g.strokeStyle = ln; g.lineWidth = 1;
  for (const t of [15, 30, 45, 90]) { g.beginPath(); g.arc(cx, cy, R * t / 90, 0, 2 * Math.PI); g.stroke(); }
  g.fillStyle = mu; g.font = '11px system-ui'; g.textAlign = 'center'; g.textBaseline = 'middle';
  g.fillText('N', cx, cy - R - 2); g.fillText('S', cx, cy + R + 2); g.fillText('E', cx + R + 4, cy); g.fillText('W', cx - R - 4, cy);
  g.textAlign = 'left'; g.fillText('15°', cx + 3, cy - R * 15 / 90 + 6); g.fillText('45°', cx + 3, cy - R * 45 / 90 + 6);
  const tilt = Math.max(0, Math.min(90, 90 - att.el)), a = att.az * Math.PI / 180, r = R * tilt / 90;
  const x = cx + r * Math.sin(a), y = cy - r * Math.cos(a);
  g.strokeStyle = tilt > 30 ? bad : ac; g.lineWidth = 2; g.beginPath(); g.moveTo(cx, cy); g.lineTo(x, y); g.stroke();
  g.fillStyle = tilt > 30 ? bad : ac; g.beginPath(); g.arc(x, y, 6, 0, 2 * Math.PI); g.fill();
  // spin gauge
  const sx = H + (W - H) / 2, sR = R * 0.8;
  g.strokeStyle = ln; g.beginPath(); g.arc(sx, cy, sR, 0, 2 * Math.PI); g.stroke();
  g.fillStyle = mu; g.textAlign = 'center'; g.fillText('SPIN', sx, cy + sR + 8 > H ? cy : cy + sR - 14);
  const sa = att.spin * Math.PI / 180;
  g.strokeStyle = fg; g.lineWidth = 3; g.beginPath(); g.moveTo(sx, cy); g.lineTo(sx + sR * Math.sin(sa), cy - sR * Math.cos(sa)); g.stroke();
  g.fillStyle = fg; g.beginPath(); g.arc(sx, cy, 3, 0, 2 * Math.PI); g.fill();
}

function animateAttitude() {
  const k = 0.18;
  att.el += (att.tEl - att.el) * k;
  att.az = (att.az + angDiff(att.tAz, att.az) * k + 360) % 360;
  att.spin = (att.spin + angDiff(att.tSpin, att.spin) * k + 360) % 360;
  if (document.visibilityState === 'visible') { drawRocket(); drawTiltDial(); }
  requestAnimationFrame(animateAttitude);
}

// ---------------- rendering ----------------
function select(id) { state.selected = id; localStorage.setItem('sel', id); $('trkSel').value = id; render(); fitView(); }
$('trkSel').onchange = (e) => select(e.target.value);

function render() {
  try { renderInner(); } catch (e) { console.error('render', e); $('age').textContent = 'display error — see console'; }
}
function renderInner() {
  const t = state.trackers.get(state.selected);
  const now = Date.now();
  // selector
  const sel = $('trkSel'); const ids = [...state.trackers.keys()].sort();
  if ([...sel.options].map((o) => o.value).join() !== ids.join()) { sel.innerHTML = ids.map((i) => `<option value="${i}">Tracker ${i}</option>`).join(''); }
  if (state.selected) sel.value = state.selected;
  // base pill
  const b = state.base; const bp = $('bsrc');
  bp.textContent = b ? `base: ${b.src}${b.sats != null ? ' · ' + b.sats + ' sats' : ''}` : 'base: no position';
  bp.className = 'pill ' + (!b ? 'bad' : b.src === 'gps' ? 'ok' : 'warn');
  $('unitsBtn').textContent = state.units === 'imperial' ? 'ft' : 'm';
  if (!t || !t.last) {
    $('age').textContent = state.wsOk ? 'waiting for tracker' : 'connecting to base…'; setAttitude(null, true);
    if (!ids.some((id) => state.trackers.get(id).last)) { $('trk').tBodies[0].innerHTML = ''; $('tlm').tBodies[0].innerHTML = ''; }
    drawRadar(); return;
  }
  const L_ = t.last, age = now - t.rxAt;
  const ageEl = $('age');
  ageEl.textContent = t.restored ? 'LAST KNOWN (before base reboot)' : age > STALE_MS ? `LOST ${fmtAge(age)}` : `${(age / 1000).toFixed(1)} s ago`;
  ageEl.className = 'age ' + (age < 2000 ? 'ok' : age < STALE_MS ? 'warn' : 'bad');
  setAttitude(L_, age > STALE_MS);
  const tiltV = 90 - num(L_.pitch, 90);
  $('attTilt').textContent = L_.att ? `${tiltV.toFixed(1)}° ${tiltV < 3 ? '(vertical)' : tiltV > 85 ? '(horizontal)' : ''}` : '—';
  $('attLean').textContent = L_.att ? (tiltV < 3 ? '—' : `${num(L_.hdg).toFixed(0).padStart(3, '0')}° ${cp(num(L_.hdg))}`) : '—';
  $('attSpin').textContent = L_.att ? `${num(L_.roll).toFixed(0)}°` : '—';
  $('attState').textContent = STATES[L_.state] || '—';
  $('attNote').textContent = !L_.att ? '(tracker has no IMU)' : age > STALE_MS ? '(stale — last known)' : `(tracker ${state.selected})`;
  const lk = b && L_.fix ? look(b, L_) : null;
  $('az').textContent = lk ? lk.az.toFixed(0).padStart(3, '0') + '°' : '—';
  $('cp').textContent = lk ? cp(lk.az) : '';
  $('el').textContent = lk ? `${lk.el >= 0 ? '+' : ''}${lk.el.toFixed(1)}°` : '—';
  $('rng').textContent = lk ? fmt.dist(lk.rng) : '—';
  $('gnd').textContent = lk ? fmt.dist(lk.gnd) : '—';
  $('hgt').textContent = lk ? fmt.hgt(lk.u) : '—';
  // telemetry table
  const gs = Math.hypot(num(L_.vn), num(L_.ve)), crs = ((Math.atan2(num(L_.ve), num(L_.vn)) * 180 / Math.PI) + 360) % 360;
  const rows = [
    ['State', STATES[L_.state] || '?'], ['Fix', L_.fix ? `3D · ${L_.sats} sats · ±${L_.hacc} m` : `NO FIX · ${L_.sats} sats`],
    ['Position', L_.fix ? `${L_.lat.toFixed(6)}, ${L_.lon.toFixed(6)}` : '—'], ['Altitude (GPS MSL)', fmt.alt(L_.alt)],
    ['Ground speed', `${fmt.spd(gs)} @ ${crs.toFixed(0)}°`], ['Vertical speed', fmt.vs(-num(L_.vd))],
    ['Pressure', L_.p > 0 ? `${(L_.p / 100).toFixed(1)} hPa` : '—'], ['Temperature', L_.p > 0 ? `${L_.t} °C` : '—'],
    ['Attitude', L_.att ? `tilt ${(90 - num(L_.pitch, 90)).toFixed(0)}° toward ${num(L_.hdg).toFixed(0)}° · spin ${num(L_.roll).toFixed(0)}°` : '—'],
    ['Battery', `${num(L_.bat).toFixed(2)} V`], ['Link', `${num(L_.rssi).toFixed(0)} dBm · SNR ${num(L_.snr).toFixed(1)} dB`],
    ['Packets', `${num(L_.rx)} rx · ${num(L_.lost)} lost (${(100 * num(L_.lost) / Math.max(1, num(L_.rx) + num(L_.lost))).toFixed(1)}%)`],
  ];
  $('tlm').tBodies[0].innerHTML = rows.map(([k, v]) => `<tr><td>${k}</td><td>${v}</td></tr>`).join('');
  // tracker list
  $('trk').tBodies[0].innerHTML = ids.filter((id) => state.trackers.get(id).last).map((id) => {
    const e = state.trackers.get(id), l = e.last, a = now - e.rxAt, k = b && l.fix ? look(b, l) : null;
    return `<tr class="${id === state.selected ? 'sel' : ''}" data-id="${id}"><td>${id}</td>` +
      `<td class="age ${a < 2000 ? 'ok' : a < STALE_MS ? 'warn' : 'bad'}">${(a / 1000).toFixed(0)}s</td>` +
      `<td>${k ? k.az.toFixed(0) + '°' : '—'}</td><td>${k ? fmt.dist(k.rng) : '—'}</td>` +
      `<td>${num(l.rssi).toFixed(0)}</td><td>${(100 * num(l.lost) / Math.max(1, num(l.rx) + num(l.lost))).toFixed(1)}%</td></tr>`; }).join('');
  for (const tr of $('trk').tBodies[0].rows) tr.onclick = () => select(tr.dataset.id);
  // geo: link
  if (L_.fix) $('geoLink').href = `geo:${L_.lat},${L_.lon}?q=${L_.lat},${L_.lon}(Tracker%20${state.selected})`;
  drawRadar();
}

// ---------------- alerts (BS-11) ----------------
const alerts = new Map();    // key "id:kind" -> {id, kind, detail, at}
const ALERT_TXT = { lost: 'signal lost', landed: 'LANDED', lowbat: 'low battery' };
function onAlert(m) {
  const k = `${m.id}:${m.kind}`;
  if (m.active) {
    if (!alerts.has(k)) { alerts.set(k, { ...m, at: Date.now() }); beep(m.kind); if (navigator.vibrate) navigator.vibrate([200, 100, 200]); }
  } else alerts.delete(k);
  renderAlerts();
}
function renderAlerts() {
  $('alerts').innerHTML = [...alerts.entries()].map(([k, a]) =>
    `<div class="alert ${a.kind === 'landed' ? 'info' : a.kind === 'lowbat' ? 'warn' : ''}">Tracker ${a.id}: ${ALERT_TXT[a.kind] || a.kind}` +
    `${a.detail ? ' — ' + a.detail : ''}<button data-k="${k}" class="ghost">dismiss</button></div>`).join('');
  for (const b of $('alerts').querySelectorAll('button')) b.onclick = () => { alerts.delete(b.dataset.k); renderAlerts(); };
}
let actx = null;
function beep(kind) {
  try { actx = actx || new AudioContext(); const o = actx.createOscillator(), g = actx.createGain();
    o.frequency.value = kind === 'landed' ? 880 : 440; g.gain.value = 0.15; o.connect(g); g.connect(actx.destination);
    o.start(); o.stop(actx.currentTime + 0.35); } catch (e) {}
}

// ---------------- data ----------------
function onTlm(m) {
  let t = state.trackers.get(m.id);
  if (!t) { t = { track: [] }; state.trackers.set(m.id, t); }
  // A remembered selection that isn't live (old ID from storage, or a tracker that's gone quiet) must not
  // hide a tracker that is transmitting: fall over to the one we're hearing.
  const cur = state.trackers.get(state.selected);
  if (!state.selected || !cur || !cur.last) { state.selected = m.id; try { localStorage.setItem('sel', m.id); } catch (e) {} }
  t.last = m; t.rxAt = Date.now() - (m.age_ms || 0); t.restored = !!m.restored;
  if (m.fix) {
    t.track.push([m.lat, m.lon, m.alt, t.rxAt]);
    if (t.track.length > TRACK_MAX) t.track.shift();
    ensureLayers(t, m.id);
    t.marker.setLatLng([m.lat, m.lon]);
    t.line.addLatLng([m.lat, m.lon]);
    if (t.line.getLatLngs().length > TRACK_MAX) t.line.setLatLngs(t.track.map((p) => [p[0], p[1]]));
  }
  saveTracks();
  if (m.id === state.selected) fitView();
}

function onStats(m) {
  state.bat = m.bat;
  state.base = m.bsrc !== 'none' ? { lat: m.base_lat, lon: m.base_lon, alt: m.base_alt, src: m.bsrc, mode: m.bmode, sats: m.base_sats } : null;
  if (state.base) { baseMarker.setLatLng([state.base.lat, state.base.lon]); if (!map.hasLayer(baseMarker)) baseMarker.addTo(map).bindTooltip('BASE'); }
  $('baseInfo').textContent = state.base ? `${state.base.src} · ${state.base.lat.toFixed(6)}, ${state.base.lon.toFixed(6)} · ${fmt.alt(state.base.alt)} · mode ${state.base.mode}` : `no position · mode ${m.bmode}`;
  $('posMode').value = m.bmode;
  if (m.key_fp) $('keyFp').textContent = m.key_fp;
  if (m.log_cap) $('logInfo').textContent = `(${m.log_n}/${m.log_cap} packets)`;
}

let saveTimer = 0;
function saveTracks() {
  clearTimeout(saveTimer);
  saveTimer = setTimeout(() => {
    try { const o = {}; for (const [id, t] of state.trackers) o[id] = { last: t.last, rxAt: t.rxAt, track: t.track.slice(-TRACK_MAX) };
      localStorage.setItem('tracks', JSON.stringify(o)); } catch (e) { /* quota or private mode */ }
  }, 2000);
}
function loadTracks() {
  try { const o = JSON.parse(localStorage.getItem('tracks') || '{}');
    for (const id in o) { const tr = Array.isArray(o[id].track) ? o[id].track.filter((p) => Array.isArray(p) && p.length >= 4) : [];
      const t = { last: null, rxAt: 0, track: tr }; state.trackers.set(id, t);
      if (t.track.length) { ensureLayers(t, id); t.line.setLatLngs(t.track.map((p) => [p[0], p[1]]));
        const p = t.track[t.track.length - 1]; t.marker.setLatLng([p[0], p[1]]); } } } catch (e) {}
}

// ---------------- uplink commands ----------------
const CMD_TXT = { queued: 'waiting for tracker…', sent: 'sent', acked: 'done ✓', no_ack: 'no reply from tracker', timeout: 'timed out', failed: 'tracker refused', refused_flight: 'refused: tracker is in flight' };
function onCmd(m) {
  const label = m.cmd === 'wifi' ? 'Wi-Fi restart' : m.cmd === 'rearm' ? 'Re-arm' : m.cmd === 'poweroff' ? 'Power off' : m.cmd;
  $('cmdStat').textContent = `${label} → ${m.id}: ${CMD_TXT[m.status] || m.status}${m.status === 'sent' ? ` (try ${m.tries})` : ''}`;
  const busy = m.status === 'queued' || m.status === 'sent';
  $('trkWifi').disabled = $('trkRearm').disabled = $('trkOff').disabled = busy;
  if (m.status === 'acked' && m.cmd === 'poweroff') $('cmdStat').textContent += ' — tracker is shutting down';
  if (m.status === 'acked' && m.cmd === 'wifi') $('cmdStat').textContent += ` — join Tracker-… Wi-Fi within ${'10'} min`;
}
function sendCmd(what) {
  if (!state.selected) { $('cmdStat').textContent = 'no tracker selected'; return; }
  send({ cmd: 'cmd', arg: `${state.selected} ${what}` });
}

// ---------------- WebSocket ----------------
// The base pushes 'stats' every 10 s and telemetry at ~2 Hz. If nothing arrives for 15 s the socket is
// considered dead (base rebooted, Wi-Fi roamed, Chrome froze a background tab) and is replaced.
let lastMsgAt = 0, reconnectTimer = 0;
function setConn(txt, cls) { $('conn').textContent = txt; $('conn').className = 'pill ' + cls; }
function scheduleReconnect(ms) { clearTimeout(reconnectTimer); reconnectTimer = setTimeout(connect, ms); }
// window.Transport (set by a page loaded before this script, e.g. the Web Bluetooth page) replaces the WebSocket.
function connect() {
  if (window.Transport) { Transport.start(onMsg, setConn); return; }
  clearTimeout(reconnectTimer);
  if (state.ws) { const old = state.ws; state.ws = null; old.onclose = old.onmessage = old.onerror = null; try { old.close(); } catch (e) {} }
  setConn('connecting…', 'warn');
  let ws;
  try { ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws`); } catch (e) { scheduleReconnect(2000); return; }
  state.ws = ws;
  ws.onopen = () => { state.wsOk = true; lastMsgAt = Date.now(); setConn('live', 'ok'); send({ cmd: 'stats' }); };
  ws.onerror = () => { try { ws.close(); } catch (e) {} };
  ws.onclose = () => { if (state.ws !== ws) return; state.wsOk = false; setConn('offline', 'bad'); scheduleReconnect(2000); };
  ws.onmessage = (ev) => { let m; try { m = JSON.parse(ev.data); } catch (e) { return; } onMsg(m); };
}
function onMsg(m) {
    lastMsgAt = Date.now();
    try {
      if (m.type === 'tlm') onTlm(m); else if (m.type === 'stats') onStats(m); else if (m.type === 'alert') onAlert(m);
      else if (m.type === 'err') alert(m.msg);
      else if (m.type === 'ok' && m.key_fp) { $('keyFp').textContent = m.key_fp; $('keyHex').value = ''; }
      else if (m.type === 'cmd') onCmd(m);
      else if (m.type === 'gps' && window.GpsCard) GpsCard.render($('gpsBody'), GpsCard.fromNmea(m, state.bat));
      else if (m.type === 'trackers') $('cmdStat').textContent = `tracker list: removed ${m.cleared} (${m.mode})`;
    } catch (e) { console.error('ws message', m, e); }
    render();
}
setInterval(() => {
  if (state.wsOk && Date.now() - lastMsgAt > 15000) { state.wsOk = false; setConn('stalled — reconnecting', 'warn'); connect(); }
}, 3000);
document.addEventListener('visibilitychange', () => {
  if (document.visibilityState === 'visible' && (!state.wsOk || Date.now() - lastMsgAt > 5000)) connect();
});
window.addEventListener('pageshow', (e) => { if (e.persisted) connect(); });   // back/forward cache restore
function send(o) { if (window.Transport) return Transport.send(o); if (state.ws && state.ws.readyState === 1) state.ws.send(JSON.stringify(o)); }

// ---------------- menu actions ----------------
$('trkWifi').onclick = () => sendCmd('wifi');
$('trkRearm').onclick = () => { if (confirm('Reset the tracker flight state to PAD?')) sendCmd('rearm'); };
$('trkOff').onclick = () => {
  if (!state.selected) { $('cmdStat').textContent = 'no tracker selected'; return; }
  if (confirm(`Power off tracker ${state.selected}?\n\nIt stops transmitting until someone presses its power button (Supreme) or RST / replugs it (WisBlock). The tracker refuses this in flight.`)) sendCmd('poweroff');
};
$('menuBtn').onclick = () => $('menu').showModal();
$('unitsBtn').onclick = () => { state.units = state.units === 'imperial' ? 'metric' : 'imperial'; localStorage.setItem('units', state.units);
  send({ cmd: 'units', arg: state.units }); render(); };
$('posMode').onchange = (e) => send({ cmd: 'mode', arg: e.target.value });
$('posSet').onclick = () => send({ cmd: 'pos', arg: `${$('fLat').value} ${$('fLon').value} ${$('fAlt').value || 0}` });
$('posHere').onclick = () => send({ cmd: 'pos', arg: 'here' });
$('keySet').onclick = () => { const v = $('keyHex').value.trim(); if (v) send({ cmd: 'key', arg: v }); };
$('posClear').onclick = () => send({ cmd: 'pos', arg: 'clear' });
$('logClear').onclick = async () => { if (!confirm('Erase the packet log on the base?')) return;
  if (window.Transport) { Transport.send({ cmd: 'log', arg: 'clear' }); return; }
  const r = await fetch('/api/log/clear', { method: 'POST' }); alert(await r.text()); send({ cmd: 'stats' }); };
$('lkpClear').onclick = () => { if (confirm('Forget saved last-known positions on the base?')) send({ cmd: 'lkp', arg: 'clear' }); };
function clearTracks() { for (const t of state.trackers.values()) { t.track = []; if (t.line) t.line.setLatLngs([]); } saveTracks(); }
$('clrTrack').onclick = clearTracks;
$('mapClrTrack').onclick = () => { if (confirm('Erase the track lines in this browser? (The base keeps its own log.)')) clearTracks(); };

// ---------------- tracker list ----------------
// Remove a tracker from this page: its marker, track line, alerts and saved copy.
function dropTracker(id) {
  const t = state.trackers.get(id);
  if (t) { if (t.marker) map.removeLayer(t.marker); if (t.line) map.removeLayer(t.line); }
  state.trackers.delete(id);
  for (const k of [...alerts.keys()]) if (k.startsWith(id + ':')) alerts.delete(k);
  if (state.selected === id) { state.selected = null; try { localStorage.removeItem('sel'); } catch (e) {} }
}
$('trkRefresh').onclick = () => send({ cmd: 'stats' });     // the base re-sends every tracker it knows
$('trkPrune').onclick = () => {
  const now = Date.now();
  for (const [id, t] of [...state.trackers]) if (!t.rxAt || now - t.rxAt > STALE_MS) dropTracker(id);
  send({ cmd: 'trackers', arg: 'stale' });
  renderAlerts(); saveTracks(); render();
};
$('trkClear').onclick = () => {
  if (!confirm('Forget all trackers on the base and in this browser? Trackers that are transmitting reappear with their next packet. Tracks drawn on the map are removed too.')) return;
  for (const id of [...state.trackers.keys()]) dropTracker(id);
  send({ cmd: 'trackers', arg: 'clear' });
  renderAlerts(); saveTracks(); render();
};

function download(name, text, type) {
  const a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([text], { type })); a.download = name; a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}
const stamp = () => new Date().toISOString().replace(/[:.]/g, '-').slice(0, 19);
$('dlCsv').onclick = () => { let s = 'tracker,time_utc,lat,lon,alt_m\n';
  for (const [id, t] of state.trackers) for (const p of t.track) s += `${id},${new Date(p[3]).toISOString()},${p[0]},${p[1]},${p[2]}\n`;
  download(`track-${stamp()}.csv`, s, 'text/csv'); };
$('dlKml').onclick = () => { let s = '<?xml version="1.0" encoding="UTF-8"?>\n<kml xmlns="http://www.opengis.net/kml/2.2"><Document>';
  for (const [id, t] of state.trackers) s += `<Placemark><name>Tracker ${id}</name><LineString><altitudeMode>absolute</altitudeMode><coordinates>` +
    t.track.map((p) => `${p[1]},${p[0]},${p[2]}`).join(' ') + '</coordinates></LineString></Placemark>';
  download(`track-${stamp()}.kml`, s + '</Document></kml>', 'application/vnd.google-earth.kml+xml'); };
$('dlGpx').onclick = () => { let s = '<?xml version="1.0" encoding="UTF-8"?>\n<gpx version="1.1" creator="tracker-base" xmlns="http://www.topografix.com/GPX/1/1">';
  for (const [id, t] of state.trackers) s += `<trk><name>Tracker ${id}</name><trkseg>` +
    t.track.map((p) => `<trkpt lat="${p[0]}" lon="${p[1]}"><ele>${p[2]}</ele><time>${new Date(p[3]).toISOString()}</time></trkpt>`).join('') + '</trkseg></trk>';
  download(`track-${stamp()}.gpx`, s + '</gpx>', 'application/gpx+xml'); };

// ---------------- offline tiles (D2 option A) ----------------
// The base serves plain HTTP, so a service worker can't be registered (secure-context rule).
// "Cache area" instead prefetches tiles into the browser's HTTP cache (force-cache) and, where the
// browser allows it, the Cache API. Leaflet's later requests for the same URLs are then served offline.
function tileXY(lat, lon, z) { const n = 2 ** z, x = Math.floor((lon + 180) / 360 * n),
  y = Math.floor((1 - Math.asinh(Math.tan(lat * Math.PI / 180)) / Math.PI) / 2 * n); return [x, y]; }
$('cacheBtn').onclick = async () => {
  const c = map.getCenter(); const urls = [];
  for (let z = 12; z <= 17; z++) { const r = z <= 14 ? 2 : z === 15 ? 3 : z === 16 ? 4 : 5; const [x0, y0] = tileXY(c.lat, c.lng, z);
    for (let dx = -r; dx <= r; dx++) for (let dy = -r; dy <= r; dy++)
      urls.push(tileUrl.replace('{z}', z).replace('{x}', x0 + dx).replace('{y}', y0 + dy)); }
  let ok = 0, fail = 0; $('cacheStat').textContent = `caching 0/${urls.length}…`;
  const cache = window.caches ? await caches.open('tiles').catch(() => null) : null;
  for (const u of urls) {
    try { const r = await fetch(u, { mode: 'cors', cache: 'force-cache' }); if (r.ok) { ok++; if (cache) await cache.put(u, r.clone()); } else fail++; }
    catch (e) { fail++; }
    if ((ok + fail) % 20 === 0) $('cacheStat').textContent = `caching ${ok + fail}/${urls.length}…`;
    await new Promise((res) => setTimeout(res, 40));   // stay polite to the OSM tile servers
  }
  $('cacheStat').textContent = fail === urls.length ? 'no internet — connect the base to a phone hotspot (Wi-Fi settings) or cache before leaving'
                                                    : `cached ${ok} tiles (${fail} failed)`;
};

// ---------------- boot ----------------
loadTracks();
animateAttitude();
setInterval(render, 1000);
setInterval(() => { if (document.visibilityState === 'visible') send({ cmd: 'gps' }); }, 3000);   // Base GPS card
connect();
render();
