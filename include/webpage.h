#ifndef WEBPAGE_H
#define WEBPAGE_H

// Include style.h for DRILL_CONTROL_STYLE
#include "style.h"

const char DRILL_CONTROL_HTML[] = R"rawliteral(
<html>
<head>
  <title>Drill Control</title>
  <style>
    %STYLE%
  </style>
</head>
<body>
  <div class='container'>
    <h2>Drill Control Panel</h2>
    <div style='text-align:center; margin-bottom:18px;'>
      <span style='font-size:1em; color:#555;'>Firmware Version: <b>%VERSION%</b></span>
    </div>
    <form id='update-form' action='/update' method='POST'>
      Z Axis Move Down Distance: <input type='number' name='z' value='%ZAXIS%'><br>
      X Axis Move Distance: <input type='number' name='x' value='%XAXIS%'><br>
      <input type='submit' value='Update Values'>
      <span id='update-result'></span>
    </form>
    <div>Z Down Speed (drilling): <select class='speed' id='zdown' data-value='%ZDOWN%'></select> <span id='zdown-result'></span></div>
    <div>Z Up Speed (retract): <select class='speed' id='zup' data-value='%ZUP%'></select> <span id='zup-result'></span></div>
    <div>X Speed: <select class='speed' id='xspeed' data-value='%XSPEED%'></select> <span id='xspeed-result'></span></div>
    <div style='margin-top:20px;'>
      <button type='button' id='save-defaults' style='font-size:1em; padding:8px 16px;'>Save as Defaults</button>
      <div>Power-on defaults: <b id='defaults'>%DEFAULTS%</b></div>
      <div id='save-result'></div>
    </div>
    <form action='/start' method='POST' style='margin-top:20px;'>
      <input type='submit' value='Start Drilling'>
    </form>
    <form action='/ota' method='POST' style='margin-top:20px;'>
      <input type='submit' value='Update Firmware'>
    </form>
    <form action='/clearfault' method='POST' style='margin-top:20px;'>
      <input type='submit' value='Clear Fault'>
    </form>
    <div style='text-align:center; margin-bottom:12px;'>
      <span id="startbtn-status">%STARTBTN%</span>
    </div>
    <div style='text-align:center; margin-bottom:12px;'>
      <b>Machine Status:</b> <span id="machine-status">Idle</span>
    </div>
    <p><a href='/debug'>Debug: switches and jog</a></p>
    <div>Pins Status:
      <ul>
        <li>Z Axis Step Pin: %ZAXIS_STEP%</li>
        <li>Z Axis Dir Pin: %ZAXIS_DIR%</li>
        <li>Z Axis Home Pin: %ZAXIS_HOME%</li>
        <li>Z2 Axis Step Pin: %Z2AXIS_STEP%</li>
        <li>Z2 Axis Dir Pin: %Z2AXIS_DIR%</li>
        <li>Z2 Axis Upper Limit Pin: %Z2AXIS_HOME%</li>
        <li>Drills Pin: %DRILLS%</li>
        <li>X Axis Step Pin: %XAXIS_STEP%</li>
        <li>X Axis Dir Pin: %XAXIS_DIR%</li>
        <li>X Axis Home Pin: %XAXIS_HOME%</li>
        <li>Start Button Pin: %START_BUTTON%</li>
      </ul>
    </div>
    <script>
    function log(...args) {
      console.log('[DRILL ' + new Date().toLocaleTimeString() + ']', ...args);
    }
    // The drill serves one connection at a time, so requests time out and
    // polling waits for each reply instead of piling up.
    async function request(url, options) {
      const controller = new AbortController();
      const timer = setTimeout(() => controller.abort(), 8000);
      const method = options && options.method || 'GET';
      try {
        const r = await fetch(url, Object.assign({signal: controller.signal}, options));
        const txt = await r.text();
        log(method + ' ' + url, r.status, txt);
        if (!r.ok) throw Object.assign(new Error(txt || 'HTTP ' + r.status), {replied: true});
        return txt;
      } catch (err) {
        log(method + ' ' + url + ' FAILED', err);
        throw err;
      } finally {
        clearTimeout(timer);
      }
    }
    async function poll(url, elementId) {
      try {
        document.getElementById(elementId).innerHTML = await request(url);
      } catch (err) {
        document.getElementById('machine-status').textContent = 'No reply from drill - retrying';
      }
    }
    async function updateStatus() {
      await poll('/status', 'startbtn-status');
      await poll('/machinestatus', 'machine-status');
      setTimeout(updateStatus, 1000);
    }
    document.getElementById('update-form').addEventListener('submit', async e => {
      e.preventDefault();
      const result = document.getElementById('update-result');
      const body = new URLSearchParams(new FormData(e.target));
      body.set('ajax', '1');
      result.textContent = 'Saving...';
      try {
        result.textContent = await request('/update', {method: 'POST', body: body});
      } catch (err) {
        result.textContent = err.replied ? err.message
          : 'No confirmation from drill - reload to check the values';
      }
    });
    // Saves what the boxes and the speed selector show now, and puts it in use.
    const saveButton = document.getElementById('save-defaults');
    saveButton.addEventListener('click', async () => {
      log('CLICK Save as Defaults');
      const result = document.getElementById('save-result');
      const body = new URLSearchParams(new FormData(document.getElementById('update-form')));
      speeds.forEach(s => body.set(s.id, s.value));
      body.set('ajax', '1');
      body.set('save', '1');
      saveButton.disabled = true;
      result.textContent = 'Saving...';
      try {
        document.getElementById('defaults').textContent =
          await request('/update', {method: 'POST', body: body});
        speeds.forEach(s => { s.dataset.value = body.get(s.id); });
        document.getElementById('update-result').textContent = '';
        speeds.forEach(s => { document.getElementById(s.id + '-result').textContent = ''; });
        result.textContent = 'Saved - these will be used after a power cycle';
      } catch (err) {
        result.textContent = err.replied ? err.message
          : 'No confirmation from drill - reload to check the defaults';
      }
      saveButton.disabled = false;
    });
    const speeds = document.querySelectorAll('.speed');
    speeds.forEach(select => {
      const options = [250, 500, 750, 1000, 1250, 1500, 1750, 2000].map(String);
      const current = select.dataset.value;
      if (!options.includes(current)) options.push(current);
      options.forEach(v => select.add(new Option(v === '1000' ? '1000 - Normal' : v, v)));
      select.value = current;
      select.addEventListener('change', async () => {
        const result = document.getElementById(select.id + '-result');
        const wanted = select.value;
        log('CHANGE ' + select.id + ' = ' + wanted);
        select.disabled = true;
        result.textContent = 'Saving...';
        try {
          await request('/update', {method: 'POST', body: new URLSearchParams({[select.id]: wanted, ajax: '1'})});
          select.dataset.value = wanted;
          result.textContent = 'In use (until power off)';
        } catch (err) {
          select.value = select.dataset.value;
          result.textContent = err.replied ? err.message
            : 'No confirmation from drill - reload to check';
        }
        select.disabled = false;
      });
    });
    document.querySelectorAll('form').forEach(form => {
      form.addEventListener('submit', () => {
        log('SUBMIT ' + form.getAttribute('action'), Object.fromEntries(new FormData(form)));
      });
    });
    document.querySelectorAll('input').forEach(input => {
      if (input.type === 'submit') {
        input.addEventListener('click', () => log('CLICK ' + input.value));
      } else {
        input.addEventListener('change', () => log('CHANGE ' + input.name + ' = ' + input.value));
      }
    });
    window.addEventListener('error', e => log('ERROR', e.message));
    window.addEventListener('unhandledrejection', e => log('ERROR', e.reason));
    window.addEventListener('pagehide', () => log('PAGE CLOSED'));
    log('PAGE LOADED', location.href);
    updateStatus();
    </script>
  </div>
</body>
</html>
)rawliteral";

#endif // WEBPAGE_H
