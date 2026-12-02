#ifndef DEBUGPAGE_H
#define DEBUGPAGE_H

// Debug page: live switch status and hold-to-move jogging. Needs style.h.
const char DRILL_DEBUG_HTML[] = R"rawliteral(<!doctype html>
<html>
<head>
  <title>Drill Debug</title>
  <meta charset='utf-8'>
  <meta name='viewport' content='width=device-width, initial-scale=1'>
  <style>
    %STYLE%
    .sw { display:flex; justify-content:space-between; padding:10px 12px; margin:6px 0; border-radius:4px; background:#ddd; }
    .sw.on { background:#1e7e34; color:#fff; font-weight:bold; }
    .row { display:flex; gap:8px; margin:8px 0; }
    .jog { flex:1; padding:18px 4px; font-size:1em; border:none; border-radius:4px; background:#007bff; color:#fff;
           touch-action:none; user-select:none; -webkit-user-select:none; -webkit-touch-callout:none; }
    .jog.held { background:#b35000; }
    #msg { min-height:1.3em; color:#b00; }
    select { font-size:1em; padding:6px; }
  </style>
</head>
<body>
  <div class='container'>
    <h2>Drill Debug</h2>
    <p><a href='/'>Back to control panel</a></p>
    <div>Status: <b id='state'>Connecting...</b></div>
    <div id='msg'></div>

    <h3>Switches</h3>
    <div class='sw' id='sw-z1'><span>Z1 upper limit</span><span></span></div>
    <div class='sw' id='sw-z2'><span>Z2 upper limit</span><span></span></div>
    <div class='sw' id='sw-x'><span>X home</span><span></span></div>
    <div class='sw' id='sw-start'><span>Start button</span><span></span></div>

    <h3>Jog (hold to move)</h3>
    <div>Speed:
      <select id='speed'>
        <option value='200' selected>Slow</option>
        <option value='500'>Medium</option>
        <option value='1000'>Fast</option>
      </select>
    </div>
    <div>Z both: <span id='pos-z'></span></div>
    <div class='row'>
      <button class='jog' data-axis='z' data-dir='-1'>Z Up</button>
      <button class='jog' data-axis='z' data-dir='1'>Z Down</button>
    </div>
    <div>X: <span id='pos-x'></span></div>
    <div class='row'>
      <button class='jog' data-axis='x' data-dir='1'>X to Home</button>
      <button class='jog' data-axis='x' data-dir='-1'>X Away</button>
    </div>
    <div>Single Z motor, for levelling (max 200 steps per press):</div>
    <div class='row'>
      <button class='jog' data-axis='z1' data-dir='-1'>Z1 Up</button>
      <button class='jog' data-axis='z1' data-dir='1'>Z1 Down</button>
    </div>
    <div class='row'>
      <button class='jog' data-axis='z2' data-dir='-1'>Z2 Up</button>
      <button class='jog' data-axis='z2' data-dir='1'>Z2 Down</button>
    </div>
  </div>
  <script>
    const $ = id => document.getElementById(id);
    const log = (...a) => console.log('[DEBUG ' + new Date().toLocaleTimeString() + ']', ...a);
    const sleep = ms => new Promise(r => setTimeout(r, ms));
    let held = null;       // The jog being held: {axis, dir, speed, id, btn}
    let serverT = null;    // Drill clock at the last reply, and when we got it
    let receivedAt = 0;

    async function request(url, body) {
      const c = new AbortController();
      const timer = setTimeout(() => c.abort(), 6000);
      try {
        const r = await fetch(url, {method: body ? 'POST' : 'GET', body: body, signal: c.signal});
        const d = await r.json();
        serverT = d.t;
        receivedAt = performance.now();
        show(d);
        return r.ok;
      } finally {
        clearTimeout(timer);
      }
    }
    function show(d) {
      for (const n of ['z1', 'z2', 'x', 'start']) {
        const el = $('sw-' + n);
        el.classList.toggle('on', d[n].on);
        el.lastElementChild.textContent = (d[n].on ? 'PRESSED' : 'open') + ' - count ' + d[n].count;
      }
      $('state').textContent = d.state;
      $('pos-z').textContent = 'Z1 ' + d.z1pos + ' / Z2 ' + d.z2pos + ' steps';
      $('pos-x').textContent = d.xpos + ' steps';
      if (d.msg) { $('msg').textContent = d.msg; log(d.msg); }
    }
    function release() {
      if (!held) return;
      const h = held;
      held = null;
      h.btn.classList.remove('held');
      log('RELEASE', h.axis, h.dir);
      request('/jogstop', new URLSearchParams({id: h.id})).catch(e => log('stop failed', e));
    }
    document.querySelectorAll('.jog').forEach(btn => {
      btn.addEventListener('pointerdown', e => {
        e.preventDefault();
        if (held) return;
        btn.setPointerCapture(e.pointerId);
        $('msg').textContent = '';
        held = {axis: btn.dataset.axis, dir: btn.dataset.dir, speed: $('speed').value,
                id: Date.now().toString(36) + Math.random().toString(36).slice(2, 8), btn: btn};
        btn.classList.add('held');
        log('PRESS', held.axis, held.dir, held.speed);
      });
      ['pointerup', 'pointercancel', 'lostpointercapture'].forEach(n => btn.addEventListener(n, release));
      btn.addEventListener('contextmenu', e => e.preventDefault());
    });
    window.addEventListener('blur', release);
    window.addEventListener('pagehide', release);
    document.addEventListener('visibilitychange', () => { if (document.hidden) release(); });

    // One request at a time: refresh the jog while held, otherwise poll.
    (async function run() {
      for (;;) {
        const h = held;
        try {
          if (h && serverT !== null) {
            const at = Math.round(serverT + performance.now() - receivedAt) >>> 0;
            const ok = await request('/jog', new URLSearchParams(
              {axis: h.axis, dir: h.dir, speed: h.speed, id: h.id, at: at}));
            if (!ok && held === h) release();
          } else {
            await request('/debugstatus');
          }
        } catch (err) {
          log('request failed', err);
          $('state').textContent = 'No reply from drill - retrying';
          if (held) release();
        }
        await sleep(held ? 100 : 250);
      }
    })();
  </script>
</body>
</html>
)rawliteral";

#endif // DEBUGPAGE_H
