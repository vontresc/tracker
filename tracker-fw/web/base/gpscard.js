// GPS status card shared by the base pages (T-Beam Wi-Fi, T-Echo Bluetooth) and the tracker Bluetooth page.
// GpsCard.render(el, g) with a normalised object (every field optional):
//   fix: 'none'|'2D'|'3D'   used, inView   satellites used / with signal
//   byGnss: {GPS: n, GLONASS: n, ...}       hdop, pdop, hAcc (m)
//   ageMs (fix age), time ('hh:mm:ss UTC'), timeOk
//   lat, lon, nmeaOk/nmeaBad or frames/frameBad, antenna, agc, noise, jam, battery
//   sv: [{id, cno, el, used}]                per-satellite signal bars
// GpsCard.fromNmea(m) / fromUbx(m) build that object from the firmwares' "gps" / "gnss" replies.
'use strict';
(() => {
  const css = `
.gpsCard .gpsGrid{display:grid;grid-template-columns:repeat(auto-fill,minmax(118px,1fr));gap:6px 12px}
.gpsCard .gpsGrid span{display:block;font-size:11px;color:var(--muted);text-transform:uppercase;letter-spacing:.04em}
.gpsCard .gpsGrid b{font-variant-numeric:tabular-nums;font-weight:600}
.gpsCard .gpsOk{color:var(--ok)} .gpsCard .gpsBad{color:var(--bad)} .gpsCard .gpsWarn{color:var(--warn,#b45309)}
.gpsCard .gpsBars{display:flex;align-items:flex-end;gap:3px;height:64px;margin-top:10px;overflow-x:auto}
.gpsCard .gpsBar{flex:0 0 20px;display:flex;flex-direction:column;align-items:center;justify-content:flex-end;height:100%}
.gpsCard .gpsBar i{display:block;width:14px;border-radius:2px 2px 0 0;background:var(--muted)}
.gpsCard .gpsBar.used i{background:var(--ok)}
.gpsCard .gpsBar em{font-style:normal;font-size:9px;color:var(--muted);white-space:nowrap}
.gpsCard .gpsNote{font-size:12px;color:var(--muted);margin-top:6px}`;
  const st = document.createElement('style'); st.textContent = css; document.head.appendChild(st);

  const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
  const age = (ms) => ms == null ? '—' : ms > 4e9 ? 'never' : ms < 120000 ? `${(ms / 1000).toFixed(0)} s` : ms < 7.2e6 ? `${(ms / 60000).toFixed(0)} min` : `${(ms / 3.6e6).toFixed(1)} h`;
  const dop = (v) => v == null || v >= 99 ? '—' : (+v).toFixed(1);
  const acc = (m) => m == null || m > 1e5 ? '—' : m < 10 ? `±${m.toFixed(1)} m` : `±${m.toFixed(0)} m`;

  function verdict(g) {
    if (g.fix === '3D' && (g.ageMs == null || g.ageMs < 5000)) return ['gpsOk', '3D fix'];
    if (g.fix === '2D') return ['gpsWarn', '2D fix'];
    if (g.inView === 0 && g.agc != null && g.agc < 500) return ['gpsBad', 'no signal: check the antenna'];
    if (g.inView === 0) return ['gpsBad', 'searching: no satellites heard'];
    return ['gpsWarn', `searching (${g.inView ?? '?'} heard)`];
  }
  function cell(label, val, cls) { return `<div><span>${label}</span><b${cls ? ` class="${cls}"` : ''}>${val}</b></div>`; }

  function render(el, g) {
    if (!el) return;
    const [vc, vt] = verdict(g);
    let h = '<div class="gpsGrid">' + cell('Status', vt, vc) +
      cell('Used / heard', `${g.used ?? '—'} / ${g.inView ?? '—'}`);
    if (g.byGnss) h += cell('By system', Object.entries(g.byGnss).filter(([, n]) => n).map(([k, n]) => `${k} ${n}`).join(' · ') || '—');
    if ('hdop' in g || 'pdop' in g) h += cell('HDOP / PDOP', `${dop(g.hdop)} / ${dop(g.pdop)}`);
    if ('hAcc' in g) h += cell(g.hAccEst ? 'Accuracy (est.)' : 'Accuracy', (g.hAccEst ? '≈' : '') + acc(g.hAcc));
    if ('ageMs' in g) h += cell('Fix age', age(g.ageMs));
    if ('time' in g) h += cell('GPS time', g.timeOk ? esc(g.time) : '—');
    if (g.nmeaOk != null) { const t = g.nmeaOk + g.nmeaBad, p = t ? 100 * g.nmeaBad / t : 0;
      h += cell('NMEA bad', `${g.nmeaBad} (${p.toFixed(1)}%)`, p > 2 ? 'gpsWarn' : ''); }
    if (g.frames != null) h += cell('UBX frames / bad', `${g.frames} / ${g.frameBad}`);
    if (g.antenna) h += cell('Antenna', esc(g.antenna) + (g.antPower ? ` (${esc(g.antPower)})` : ''), g.antenna === 'ok' ? '' : 'gpsBad');
    if (g.agc != null) h += cell('AGC / noise', `${g.agc} / ${g.noise}`, g.agc < 500 ? 'gpsBad' : '');
    if (g.jam != null) h += cell('Jamming', `${g.jam}/255`, g.jam > 100 ? 'gpsBad' : '');
    if (g.battery != null) h += cell('Battery', `${(+g.battery).toFixed(2)} V`);
    h += '</div>';
    if (g.sv && g.sv.length) {
      h += '<div class="gpsBars" title="Signal strength per satellite (dB-Hz); green = used in the fix">' +
        g.sv.slice().sort((a, b) => b.cno - a.cno).map((s) =>
          `<div class="gpsBar${s.used ? ' used' : ''}" title="${esc(s.id)}: ${s.cno} dB-Hz${s.el > -90 ? `, elevation ${s.el}°` : ''}">` +
          `<em>${s.cno}</em><i style="height:${Math.max(2, Math.min(50, s.cno) / 50 * 44)}px"></i><em>${esc(s.id)}</em></div>`).join('') + '</div>';
    }
    if (g.lat != null && g.fix && g.fix !== 'none') h += `<div class="gpsNote">${g.lat.toFixed(6)}, ${g.lon.toFixed(6)}</div>`;
    if (g.note) h += `<div class="gpsNote">${esc(g.note)}</div>`;
    el.innerHTML = h;
  }

  const FIXN = { 2: '2D', 3: '3D' };
  // NMEA bases: T-Echo "gps" reply (L76K) and T-Beam "gps" reply (+ optional "sv" sky list).
  function fromNmea(m, bat) {
    const fresh = m.loc_valid && m.loc_age_ms < 5000;
    const g = {
      fix: fresh ? (FIXN[m.fix_mode] || '3D') : 'none', used: m.sats ?? 0, hdop: m.hdop,
      ageMs: m.loc_valid ? m.loc_age_ms : 4294967295, lat: m.lat, lon: m.lon,
      nmeaOk: m.passed_cksum ?? 0, nmeaBad: m.failed_cksum ?? 0, battery: bat,
    };
    if ('pdop' in m) g.pdop = m.pdop === '' ? null : +m.pdop;
    // Receiver's own 1-sigma estimate ($GST) when it reports one; otherwise a rough HDOP x 5 m guess.
    if (m.hacc_m >= 0) g.hAcc = m.hacc_m;
    else if (m.hdop > 0 && m.hdop < 99) { g.hAcc = m.hdop * 5; g.hAccEst = true; }
    if ('in_view' in m) { g.inView = m.in_view; g.byGnss = { GPS: m.view_gps, GLONASS: m.view_glo, BeiDou: m.view_bds }; }
    if ('time_valid' in m && 'time' in m) { g.time = `${m.time} UTC`; g.timeOk = !!m.time_valid; }
    if (Array.isArray(m.sv)) {
      // T-Echo: [id, cno, el, used] like the u-blox tracker. T-Beam: {prn, el, snr} GPS-only, no used flag.
      g.sv = m.sv.map((s) => Array.isArray(s) ? { id: s[0], cno: s[1], el: s[2], used: !!s[3] } : { id: `G${s.prn}`, cno: s.snr, el: s.el, used: false })
        .filter((s) => s.cno > 0);
      if (!('in_view' in m)) g.inView = g.sv.length;
    }
    return g;
  }
  // u-blox tracker: "gnss" reply (NAV-PVT + cached NAV-SAT / MON-HW).
  const SYS = { G: 'GPS', R: 'GLONASS', E: 'Galileo', B: 'BeiDou', S: 'SBAS', Q: 'QZSS' };
  function fromUbx(m, bat) {
    const g = {
      fix: m.fix_ok && FIXN[m.fix_type] ? FIXN[m.fix_type] : 'none', used: m.num_sv, hAcc: m.hacc_m,
      time: `${m.time} UTC`, timeOk: m.time_ok && m.date_ok, frames: m.pvt_n, frameBad: m.ck_err, battery: bat,
    };
    if (m.ant) Object.assign(g, { antenna: m.ant, antPower: m.ant_power, agc: m.agc, noise: m.noise, jam: m.jam });
    if (Array.isArray(m.sv)) {
      g.sv = m.sv.map(([id, cno, el, used]) => ({ id, cno, el, used: !!used }));
      g.inView = m.with_signal; g.byGnss = {};
      for (const s of g.sv) { const k = SYS[s.id[0]] || s.id[0]; g.byGnss[k] = (g.byGnss[k] || 0) + 1; }
    }
    return g;
  }
  // T-Beam Supreme tracker (u-blox via SparkFun): /api/status or /api/debug "gps" object, no per-satellite data.
  function fromTrackerApi(g, bat) {
    const fix = g.fix3d ?? g.fix;
    const o = { fix: fix ? '3D' : 'none', used: g.sats, hAcc: g.hacc_m ?? g.hacc, battery: bat, lat: g.lat, lon: g.lon };
    if ('time_valid' in g) { o.timeOk = g.time_valid; o.time = g.unix ? new Date(g.unix * 1000).toISOString().slice(11, 19) + ' UTC' : '—'; }
    if (g.ok === false) o.note = 'GNSS receiver not responding';
    return o;
  }
  window.GpsCard = { render, fromNmea, fromUbx, fromTrackerApi };
})();
