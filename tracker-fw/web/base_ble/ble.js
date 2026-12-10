// Web Bluetooth transport for the T-Beam base UI (../base/app.js), talking to the T-Echo base over the
// Nordic UART Service. The base prints the same JSON lines it sends over the T-Beam's WebSocket; commands
// go back as plain console lines ("cmd arg"). Also pages the packet log
// down with "logx" since there is no HTTP server on the T-Echo. The GPS card is ../base/gpscard.js, fed by app.js.
'use strict';
(() => {
  const NUS = '6e400001-b5a3-f393-e0a9-e50e24dcca9e', RX = '6e400002-b5a3-f393-e0a9-e50e24dcca9e', TX = '6e400003-b5a3-f393-e0a9-e50e24dcca9e';
  const enc = new TextEncoder(), dec = new TextDecoder(), el = (id) => document.getElementById(id);
  let dev = null, rxChr = null, inbuf = '', writeQ = Promise.resolve(), timers = [], waiter = null, onMsg = () => {}, setConn = () => {}, started = false;

  function writeLine(s) {
    if (!rxChr) return Promise.resolve();
    const data = enc.encode(s + '\n');
    writeQ = writeQ.then(async () => { for (let i = 0; i < data.length; i += 20) await rxChr.writeValueWithResponse(data.slice(i, i + 20)); })
      .catch((e) => console.warn('BLE write failed', e));
    return writeQ;
  }
  function onNotify(e) {
    inbuf += dec.decode(e.target.value);
    let i;
    while ((i = inbuf.indexOf('\n')) >= 0) { const line = inbuf.slice(0, i).replace(/\r$/, ''); inbuf = inbuf.slice(i + 1); onLine(line); }
    if (inbuf.length > 8192) inbuf = '';
  }
  function onLine(line) {
    if (waiter && waiter(line)) return;
    let m; try { m = JSON.parse(line); } catch (e) { return; }
    if (m.type === 'log') { el('logInfo').textContent = `(${m.count}/${m.capacity} packets${m.queued ? `, ${m.queued} pending` : ''})`; return; }
    if (m.type === 'ok' && ('units' in m || 'mode' in m || 'fixed' in m || 'lkp' in m)) writeLine('stats');
    if (m.type === 'trackers') writeLine('stats');
    onMsg(m);
  }

  // ---- connect ----
  async function connect() {
    if (!navigator.bluetooth) { setConn('no Web Bluetooth: use Chrome/Edge', 'bad'); return; }
    try {
      dev = await navigator.bluetooth.requestDevice({ filters: [{ namePrefix: 'TrackerBase-' }], optionalServices: [NUS] });
      dev.addEventListener('gattserverdisconnected', onDisconnected);
      setConn('connecting… (passkey on the base STATUS page)', 'warn');
      const svc = await (await dev.gatt.connect()).getPrimaryService(NUS);
      rxChr = await svc.getCharacteristic(RX);
      const txChr = await svc.getCharacteristic(TX);
      await txChr.startNotifications();             // needs the encrypted, paired link
      txChr.addEventListener('characteristicvaluechanged', onNotify);
      setConn(dev.name, 'ok'); el('bleBtn').textContent = 'Disconnect';
      await writeLine('stats'); await writeLine('gps'); await writeLine('log');
      timers = [setInterval(() => writeLine('log'), 20000)];   // app.js polls 'gps' for the GPS card
    } catch (e) {
      rxChr = null;
      setConn('connect failed' + (/(auth|secur|encrypt)/i.test(e.message) ? ': pairing needed' : ''), 'bad');
      console.warn(e);
      if (dev && dev.gatt.connected) dev.gatt.disconnect();
    }
  }
  function onDisconnected() {
    timers.forEach(clearInterval); timers = []; rxChr = null; writeQ = Promise.resolve(); waiter = null;
    setConn('disconnected', 'bad'); el('bleBtn').textContent = 'Connect';
  }

  // ---- packet log download (paged "logx <fmt> <from> 50") ----
  function chunk(fmt, from) {
    return new Promise((resolve, reject) => {
      const got = []; let t;
      const arm = () => { clearTimeout(t); t = setTimeout(() => { waiter = null; reject(new Error('timeout')); }, 8000); };
      waiter = (line) => {
        if (/^\{"type":"(tlm|stats|alert|gps|log|cmd)"/.test(line)) return false;   // live traffic keeps flowing
        arm();
        if (line.startsWith('{"type":"logchunk"') || line.startsWith('{"type":"err"')) { clearTimeout(t); waiter = null; resolve({ got, last: JSON.parse(line) }); }
        else got.push(line);
        return true;
      };
      arm(); writeLine(`logx ${fmt} ${from} 50`);
    });
  }
  async function download(fmt) {
    if (!rxChr) { alert('Connect to the base first'); return; }
    const prog = el('logProg'), parts = []; prog.hidden = false; prog.removeAttribute('value');
    try {
      for (let from = 0; ;) {
        const { got, last } = await chunk(fmt, from);
        if (last.type === 'err') throw new Error(last.msg);
        if (got.length) parts.push(got.join('\n') + '\n');
        from = last.next; prog.max = last.total || 1; prog.value = from;
        el('logInfo').textContent = `(downloading ${from}/${last.total})`;
        if (last.done) break;
      }
      const a = document.createElement('a');
      a.href = URL.createObjectURL(new Blob(parts, { type: { csv: 'text/csv', kml: 'application/vnd.google-earth.kml+xml', gpx: 'application/gpx+xml' }[fmt] }));
      a.download = `base-log.${fmt}`; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 5000);
    } catch (e) { waiter = null; alert('Log download failed: ' + e.message); }
    prog.hidden = true; writeLine('log');
  }

  window.Transport = {
    start(msgCb, connCb) {
      onMsg = msgCb; setConn = connCb;
      if (started) return; started = true;
      el('bleBtn').onclick = () => (dev && dev.gatt.connected) ? dev.gatt.disconnect() : connect();
      document.querySelectorAll('.logdl').forEach((b) => b.onclick = () => download(b.dataset.fmt));
      setConn(navigator.bluetooth ? 'tap Connect' : 'no Web Bluetooth: use Chrome/Edge', 'bad');
    },
    send(o) { writeLine(o.arg != null && o.arg !== '' ? `${o.cmd} ${o.arg}` : o.cmd); },
  };
})();
