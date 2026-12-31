/* Page helpers shared by the pages the car serves. Served at /ui/ui.js by
   scripts/webui.py; load it before the page's own script.

   RcnUi.$(id), esc(text), icon(name, cls), pill(kind, word)
   RcnUi.setHtml(id, html)   touches the DOM only when the markup changes
   RcnUi.store.get(key, d), store.set(key, v)   localStorage, never throws
   RcnUi.token(name)         a CSS custom property, for drawing on a canvas
   RcnUi.font(size, weight)  the sans font at a size, for a canvas
   RcnUi.toast(text)         a short confirmation at the bottom of the page
   RcnUi.keyLabel(key), keyValue(key, v), num(v)   file keys and numbers as shown
   RcnUi.frames(img, path, ms)   live camera frames, one request in flight */
(function () {
  'use strict';
  const $ = (id) => document.getElementById(id);
  const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
  const icon = (name, cls = 'rcn-icon') => `<svg class="${cls}"><use href="ui/icons.svg?v={{asset}}#${name}"/></svg>`;
  const STATUS_ICON = { ok: 'check', warn: 'alert', err: 'cross', off: 'info', info: 'info' };
  // kind: ok | warn | err | off, each with its icon and word.
  const pill = (kind, word) => `<span class="rcn-status ${kind}">${icon(STATUS_ICON[kind])}${esc(word)}</span>`;

  const shown = new Map();
  function setHtml(id, html) {
    if (shown.get(id) === html) return;
    shown.set(id, html);
    $(id).innerHTML = html;
  }

  const store = {
    get: (k, d) => { try { return localStorage.getItem(k) ?? d; } catch (err) { return d; } },
    set: (k, v) => { try { localStorage.setItem(k, v); } catch (err) { /* not remembered */ } },
  };

  const token = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  const font = (size, weight = 600) => `${weight} ${size}px ${token('--rcn-font-sans') || 'Barlow, Arial, sans-serif'}`;

  // File keys read as labels: laser_x_mm -> X (mm), accelerometer.bias -> Accelerometer bias,
  // esc_model -> ESC model. A key with a capital or a space is a label already.
  const NAMED = {
    'accelerometer.bias': 'Accelerometer bias (m/s\u00b2)',
    'gyroscope.bias': 'Gyro bias (rad/s)',
    'magnetometer.hard_iron_bias': 'Hard-iron bias (\u00b5T)',
    'magnetometer.soft_iron_matrix.data': 'Soft-iron matrix',
    realsense_accel_bias: 'Accelerometer bias (m/s\u00b2)',
    realsense_accel_scale: 'Accelerometer scale',
    realsense_gyro_bias: 'Gyro bias (rad/s)',
    'odometry.yaw_rate_scale': 'Yaw rate scale',
    'odometry.speed_scale': 'Speed scale',
    'odometry.turn_gain': 'Turn gain',
    camera_bottom_z_mm: 'Height (mm)',
    camera_front_x_mm: 'Front face X (mm)',
  };
  // Values the page shows in another unit than the file's.
  const SCALE = { 'magnetometer.hard_iron_bias': 1e6 };
  const UNITS = { mps: '(m/s)', mm: '(mm)', deg: '(\u00b0)', hz: '(Hz)', v: '(V)', a: '(A)', s: '(s)', m: '(m)' };
  const ACRONYMS = { esc: 'ESC', imu: 'IMU', pit: 'PIT', rtc: 'RTC', led: 'LED', pwm: 'PWM', id: 'ID', fw: 'Firmware', pid: 'PID', cal: 'Calibration' };
  const SAY = { gyroscope: 'gyro', 'hard iron': 'hard-iron', 'rise 90': 'rise to 90%', 'overread': 'over-read' };
  function keyLabel(k) {
    k = String(k);
    if (NAMED[k]) return NAMED[k];
    if (!k || /[A-Z ]/.test(k)) return k;
    let words = k.split(/[._]/).filter(Boolean);
    if (words.length === 3 && /^(x|y|z|roll|pitch|yaw)$/.test(words[1])) words = words.slice(1);
    let unit = words.length > 1 && UNITS[words[words.length - 1]] ? UNITS[words.pop()] : '';
    // vehicle dynamics: steady_speed_mps_rev025 -> Steady speed at -0.25 (m/s).
    const speed = /^(rev)?(025|05|075|10)$/.exec(words[words.length - 1]);
    const side = /^(left|right)$/.test(words[words.length - 1]);
    if (!unit && words.length > 2 && (speed || side)) {
      const last = words.pop();
      if (UNITS[words[words.length - 1]]) unit = UNITS[words.pop()];
      words.push(side ? last : `at ${speed[1] ? '-' : ''}${speed[2] === '10' ? 1 : `0.${speed[2].slice(1)}`}`);
    }
    let text = words.map((w) => ACRONYMS[w] || w).join(' ');
    for (const [a, b] of Object.entries(SAY)) text = text.replace(a, b);
    text = text[0].toUpperCase() + text.slice(1);
    return unit ? `${text} ${unit}` : text;
  }
  // A number as the pages show it: four figures, no trailing zeros; lists to four decimals.
  function num(v) {
    if (Array.isArray(v)) return v.map((x) => (typeof x === 'number' && Math.abs(x) < 1 ? num(Number(x.toFixed(4))) : num(x))).join(', ');
    if (typeof v !== 'number') return v === null || v === undefined || v === '' ? '-' : String(v);
    if (Number.isInteger(v)) return String(v);
    if (v !== 0 && Math.abs(v) < 1e-5) return v.toExponential(2);
    return String(Number(Math.abs(v) >= 100 ? v.toFixed(1) : v.toPrecision(4)));
  }
  // The value of a file key, in the unit keyLabel names.
  function keyValue(k, v) {
    const by = SCALE[k];
    if (!by) return num(v);
    return num(Array.isArray(v) ? v.map((x) => Number((x * by).toPrecision(3))) : v * by);
  }
  const cap = (s) => (s ? String(s)[0].toUpperCase() + String(s).slice(1) : s);

  let toastTimer = null;
  function toast(text) {
    let el = $('rcn-toast');
    if (!el) {
      el = document.createElement('div');
      el.id = 'rcn-toast';
      el.className = 'rcn-toast';
      el.setAttribute('role', 'status');
      document.body.append(el);
    }
    el.textContent = text;
    el.classList.add('show');
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => el.classList.remove('show'), 2200);
  }

  // A congested link lowers the frame rate instead of building a queue.
  // Pauses while the tab is hidden. img may be off the page (drawn by its onload).
  function frames(img, path, ms) {
    const box = document.createElement('span');
    box.className = 'rcn-pic none';
    img.before(box); box.append(img);
    img.addEventListener('load', () => box.classList.remove('none'));
    img.addEventListener('error', () => box.classList.add('none'));
    (function tick() {
      if (document.hidden) { setTimeout(tick, 250); return; }
      const t = Date.now();
      const done = () => {
        img.removeEventListener('load', done);
        img.removeEventListener('error', done);
        setTimeout(tick, Math.max(20, ms - (Date.now() - t)));
      };
      img.addEventListener('load', done);
      img.addEventListener('error', done);
      img.src = `${path}?${t}`;
    })();
  }

  // A data-tip near the edge of the screen moves in, so all of it shows.
  function placeTip(ev) {
    const el = ev.target.closest && ev.target.closest('[data-tip]');
    if (!el) return;
    const width = parseFloat(getComputedStyle(el, '::after').width) || 240;
    const r = el.getBoundingClientRect(), left = r.left + r.width / 2 - width / 2;
    const room = document.documentElement.clientWidth - width - 4;
    el.style.setProperty('--tip-shift', `${Math.max(4, Math.min(left, room)) - left}px`);
  }
  for (const type of ['pointerover', 'focusin']) document.addEventListener(type, placeTip);

  window.RcnUi = { $, esc, icon, pill, STATUS_ICON, setHtml, store, token, font, toast, frames, keyLabel, keyValue, num, cap };
})();
