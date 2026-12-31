/* Live views of the car's parts, and the controls of its lights and steering,
   for the Car page. Served at /ui/part_views.js by scripts/webui.py; needs
   /ui/ui.js, api.js, charts.js, lidar.js and body3d.js. Readings come from
   api/live (scripts/part_live.py), only while a view is open.

   const view = RcnPartViews.open(box, id, kind)   fills `box`; kind: lidar, camera,
       imu, computer, power, speed, throttle, servo, matrix, leds
   view.close() */
(function () {
  'use strict';
  const { token, font, icon } = RcnUi;
  const { timeChart, legendHtml, recentTicks } = RcnCharts;
  const { post } = RcnApi;
  const XYZ = [['X', 'a'], ['Y', 'b'], ['Z', 'c']];
  const CAMERA_WAIT_MS = 2500;  // the first frame needs a moment after the feed opens
  const WINDOW_S = 30, IMU_WINDOW_S = 10;
  const control = (what, value) => post('api/live/control', { what, value }).catch(() => {});

  // One 3D body for the page: a browser allows few WebGL views.
  let body = null, repaint = () => {};

  // One request at a time; `since` asks for new chart rows only.
  function poller(id, ms, onData) {
    let open = true, since = 0, timer = null;
    async function ask() {
      if (!open) return;
      if (!document.hidden) {
        try {
          const r = await fetch(`api/live?id=${id}&since=${since}`);
          const d = await r.json();
          if (!open) return;
          since = d.now - 0.2;
          onData(d);
        } catch (e) { if (open) onData(null); }
      }
      timer = setTimeout(ask, ms);
    }
    ask();
    return () => { open = false; clearTimeout(timer); };
  }

  // A chart of numbers the car samples: rows [t, v, ...] kept for `seconds`.
  function chart(box, series, seconds, fixed) {
    const el = document.createElement('div');
    el.innerHTML = `<div class="rcn-chart"></div><div class="rcn-legend">${legendHtml(series)}</div>`;
    box.append(el);
    let rows = [];
    return {
      el,
      add(more) {
        const last = rows.length ? rows[rows.length - 1][0] : 0;
        rows.push(...more.filter((r) => r[0] > last));
      },
      draw(now) {
        rows = rows.filter((r) => r[0] >= now - seconds);
        timeChart(el.firstElementChild, now - seconds, now,
          series.map((s, i) => ({ axis: 'l', digits: 2, minSpan: 0.1, unit: '', ...s, pts: rows.map((r) => [r[0], r[i + 1]]) })),
          recentTicks(now, seconds / 5), { gapSec: 2, fixed });
      },
    };
  }

  // A canvas as large as its box, in CSS pixels.
  function fit(canvas) {
    const w = canvas.clientWidth, h = canvas.clientHeight, dpr = window.devicePixelRatio || 1;
    if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
      canvas.width = Math.round(w * dpr); canvas.height = Math.round(h * dpr);
    }
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    return [ctx, w, h];
  }

  function reading(el, pairs) {
    el.innerHTML = pairs.map(([name, v]) => `<span><small>${name}</small> ${v}</span>`).join('');
  }
  const shown = (v, digits, unit) => (v === null || v === undefined ? '-' : `${v.toFixed(digits)}${unit}`);

  // The rays asked for, kept while the page is open.
  const rays = { closest: false, angles: false };
  // The car's own antennas, 0.27 m behind the lidar.
  const ownCar = ([deg, m]) => m < 0.3 && Math.abs(deg) > 150;
  const YELLOW = '#ffec5c';  // apart from the orange scan points
  // Dotted rays every 45 degrees to the edge of the view, named in the lab convention.
  function angleRays({ x, cx, cy, ray, range }) {
    const edge = cx - 34;
    x.setLineDash([3, 7]);
    for (let deg = 0; deg < 360; deg += 45) ray(deg, (range * (edge - 20)) / (cx - 10), YELLOW, 2);
    x.setLineDash([]);
    x.fillStyle = YELLOW;
    x.font = font(20); x.textAlign = 'center'; x.textBaseline = 'middle';
    for (let deg = 0; deg < 360; deg += 45) {
      const a = (deg * Math.PI) / 180;
      x.fillText(`${deg}\u00b0`, cx + Math.sin(a) * edge, cy - Math.cos(a) * edge);
    }
  }

  const KINDS = {
    lidar(box, id) {
      box.innerHTML = `<div class="rcn-zoombox"><canvas class="rcn-canvas" width="640" height="640" role="img" aria-label="Lidar"></canvas>
        <div class="rcn-zoom"><button class="rcn-btn quiet" aria-label="Zoom in">${icon('plus')}</button>
        <button class="rcn-btn quiet" aria-label="Zoom out">${icon('minus')}</button></div></div>
        <div class="pread"></div>
        <div class="pchecks"><label><input type="checkbox" data-ray="closest"> Closest point ray</label>
        <label><input type="checkbox" data-ray="angles"> 45\u00b0 rays</label></div>`;
      const lidar = RcnLidar.view(box.querySelector('canvas'), null, { dots: '--rcn-orange' });
      const [near, far] = box.querySelectorAll('button'), read = box.querySelector('.pread');
      for (const b of box.querySelectorAll('[data-ray]')) {
        b.checked = rays[b.dataset.ray];
        b.onchange = () => { rays[b.dataset.ray] = b.checked; };
      }
      near.onclick = () => lidar.zoom(1 / 1.25);
      far.onclick = () => lidar.zoom(1.25);
      return poller(id, 100, (d) => {
        const scan = (d && d.scan) || [];
        const close = scan.reduce((m, p) => (p[1] < m[1] && !ownCar(p) ? p : m), [0, Infinity]);
        const found = Number.isFinite(close[1]);
        lidar.draw(scan, (api) => {
          if (rays.angles) angleRays(api);
          if (rays.closest && found) api.ray(close[0], close[1], token('--rcn-led-red'), 3);
        });
        reading(read, [['Closest Point', found ? `${close[1].toFixed(2)} m` : 'No reading']]);
      });
    },

    camera(box) {
      box.innerHTML = ['Color', 'Depth'].map((n) => `<figure><img class="rcn-view" alt="${n} camera"><figcaption>${n}</figcaption></figure>`).join('');
      let open = true;
      box.querySelectorAll('img').forEach((img, i) => {
        const words = img.nextElementSibling, name = words.textContent;
        let last = Date.now();
        (function next() {
          if (!open) return;
          if (document.hidden) { last = Date.now(); setTimeout(next, 250); return; }
          const pic = new Image(), started = Date.now();
          pic.onload = () => {
            if (!open) return;
            last = Date.now();
            img.src = pic.src; img.classList.remove('stale'); words.textContent = name;
            setTimeout(next, Math.max(20, 120 - (last - started)));
          };
          pic.onerror = () => {
            if (!open) return;
            if (Date.now() - last > CAMERA_WAIT_MS) { img.classList.add('stale'); words.textContent = `${name}: no reading`; }
            setTimeout(next, 200);
          };
          pic.src = `api/live/${i ? 'depth' : 'color'}.jpg?${started}`;
        })();
      });
      return () => { open = false; };
    },

    imu(box, id) {
      box.innerHTML = `<div class="body3d"><canvas role="img" aria-label="Position of the car"></canvas><div class="read"></div></div>
        <div class="pseg" role="group"></div><div class="pcharts"></div>`;
      const canvas = box.querySelector('canvas'), read = box.querySelector('.read'), charts = box.querySelector('.pcharts');
      let row = null, tab = 'accel', heading = null;
      const xyz = (unit, digits) => XYZ.map(([name, style], i) => ({ name: i ? name : `${name} (${unit})`, style, unit, digits, minSpan: 0.5 }));
      const accel = chart(charts, xyz('m/s\u00b2', 2), IMU_WINDOW_S), gyro = chart(charts, xyz('rad/s', 2), IMU_WINDOW_S);
      const compass = document.createElement('canvas');
      compass.className = 'compass'; compass.setAttribute('role', 'img'); compass.setAttribute('aria-label', 'Compass');
      charts.append(compass);
      const TABS = { accel: ['Accelerometer', accel.el], gyro: ['Gyroscope', gyro.el], mag: ['Magnetometer', compass] };
      const seg = box.querySelector('.pseg');
      seg.innerHTML = Object.entries(TABS).map(([k, [label]]) => `<button class="rcn-btn quiet small" data-tab="${k}">${label}</button>`).join('');
      function pick(k) {
        tab = k;
        for (const b of seg.children) b.setAttribute('aria-pressed', b.dataset.tab === k);
        for (const [key, [, el]] of Object.entries(TABS)) el.hidden = key !== k;
      }
      seg.onclick = (e) => { const b = e.target.closest('[data-tab]'); if (b) pick(b.dataset.tab); };
      pick(tab);
      if (!body) body = RcnBody.create('api/car.glb', () => repaint());
      repaint = paint;
      body.spin(box.querySelector('.body3d'), '.body3d');
      function paint() {
        const [ctx, w, h] = fit(canvas);
        if (row) { body.draw(ctx, w, h, row); read.innerHTML = body.readout(row); return; }
        read.innerHTML = '';
        ctx.fillStyle = token('--rcn-text-muted'); ctx.font = font(14); ctx.textAlign = 'center';
        ctx.fillText('No reading', w / 2, h / 2);
      }
      const stop = poller(id, 50, (d) => {
        row = d && d.body ? [0, ...d.body] : null;
        if (d && d.accel) { accel.add([[d.now, ...d.accel]]); gyro.add([[d.now, ...d.gyro]]); }
        heading = d && d.mag ? d.heading : null;
        paint();
        if (!d) return;
        if (tab === 'accel') accel.draw(d.now);
        else if (tab === 'gyro') gyro.draw(d.now);
        else drawCompass(compass, heading);
      });
      return () => { stop(); repaint = () => {}; };
    },

    computer(box, id) {
      box.innerHTML = '<div class="pread"></div>';
      const load = chart(box, [{ name: 'CPU (%)', style: 'a', unit: '%', digits: 0 }, { name: 'Memory (%)', style: 'b', unit: '%', digits: 0 }], WINDOW_S * 2, { l: [0, 100] });
      return poller(id, 1000, (d) => {
        if (!d) return;
        reading(box.querySelector('.pread'), [['CPU', shown(d.cpu, 0, '%')], ['Memory', shown(d.memory, 0, '%')], ['CPU temperature', shown(d.temp, 1, ' \u00b0C')]]);
        if (d.cpu !== null) load.add([[d.now, d.cpu, d.memory]]);
        load.draw(d.now);
      });
    },

    power(box, id) {
      box.innerHTML = '<div class="pread"></div>';
      const volts = chart(box, [{ name: 'Voltage (V)', style: 'a', unit: 'V', digits: 2 }], WINDOW_S);
      const amps = chart(box, [{ name: 'Current (A)', style: 'a', unit: 'A', digits: 2, minSpan: 0.2 }], WINDOW_S);
      let v = null, a = null;
      return poller(id, 200, (d) => {
        if (!d) return;
        if (d.voltage.length) v = d.voltage[d.voltage.length - 1];
        if (d.current.length) a = d.current[d.current.length - 1];
        const live = v && a && d.now - v[0] < 2 && d.now - a[0] < 2;
        reading(box.querySelector('.pread'), [['Voltage', live ? `${v[1].toFixed(2)} V` : '-'], ['Current', live ? `${a[1].toFixed(2)} A` : '-'], ['Power', live ? `${(v[1] * a[1]).toFixed(1)} W` : '-']]);
        volts.add(d.voltage); amps.add(d.current);
        volts.draw(d.now); amps.draw(d.now);
      });
    },

    speed: (box, id) => single(box, id, 'encoder', { name: 'Linear speed (m/s)', style: 'a', unit: 'm/s', digits: 2, minSpan: 0.2 }),
    throttle: (box, id) => single(box, id, 'motor', { name: 'Speed command (-1 to 1)', style: 'a', digits: 2 }, { l: [-1, 1] }),

    servo(box, id) {
      box.innerHTML = `<canvas class="wheels" role="img" aria-label="Front wheels"></canvas>
        <input type="range" class="steer" min="-100" max="100" step="1" value="0" aria-label="Steering">
        <div class="pread"></div><div class="pnote" role="status"></div>`;
      const canvas = box.querySelector('canvas'), slider = box.querySelector('input'), note = box.querySelector('.pnote');
      let held = false, timer = null, live = false;
      const value = () => slider.valueAsNumber / 100;
      function paint() {
        const [ctx, w, h] = fit(canvas);
        drawFront(ctx, w, h, live || !held ? value() : 0);
        const v = Math.round(value() * 100);
        reading(box.querySelector('.pread'), [['Steering', v ? `${Math.abs(v)}% ${v < 0 ? 'left' : 'right'}` : 'Straight']]);
      }
      const send = () => control('steer', value());
      function hold() { if (held) return; held = true; send(); timer = setInterval(send, 100); }
      function letGo() {
        if (!held) return;
        held = false; clearInterval(timer);
        control('steer', null);
        slider.value = 0; paint();
      }
      slider.addEventListener('pointerdown', hold);
      slider.addEventListener('keydown', (e) => { if (/^(Arrow|Home|End|Page)/.test(e.key)) hold(); });
      slider.addEventListener('input', () => { hold(); paint(); });
      for (const ev of ['pointerup', 'pointercancel', 'change', 'keyup', 'blur']) slider.addEventListener(ev, letGo);
      window.addEventListener('blur', letGo);
      paint();
      const stop = poller(id, 200, (d) => {
        live = !!d && d.source === 'autonomy' && !d.refused;
        note.textContent = !d || d.source === null ? 'No reading'
          : d.refused || (d.source === 'autonomy' ? '' : d.source === 'gamepad' ? 'Release LB on the controller.' : 'Hold RB on the controller to turn the wheels.');
        paint();
      });
      return () => { letGo(); window.removeEventListener('blur', letGo); stop(); };
    },

    matrix(box, id) {
      box.innerHTML = `<div class="dots" role="group" aria-label="Dot matrix">${'<span></span>'.repeat(192)}</div>
        <div class="rcn-tools"><button class="rcn-btn quiet small" data-do="clear">Clear</button>
          <button class="rcn-btn quiet small" data-do="reset">Reset</button></div>
        <form class="ptext"><input type="text" class="rcn-input" maxlength="255" placeholder="Text" aria-label="Text">
          <button class="rcn-btn primary small">Show</button></form>`;
      const dots = [...box.querySelector('.dots').children], cells = new Array(192).fill(0);
      let mine = false;  // the page's own drawing is on the display
      let pen = null;
      const show = (i, v) => { cells[i] = v; dots[i].classList.toggle('on', !!v); };
      const send = sender(() => control('pixels', cells));
      paintable(box.querySelector('.dots'), (i, first) => {
        if (first) pen = 1 - cells[i];
        mine = true; show(i, pen); send();
      });
      box.querySelector('[data-do=clear]').onclick = () => { mine = true; dots.forEach((_, i) => show(i, 0)); send(); };
      box.querySelector('[data-do=reset]').onclick = () => { mine = false; control('pixels', null); };
      box.querySelector('form').onsubmit = (e) => {
        e.preventDefault();
        const text = box.querySelector('form input').value;
        if (text) { mine = false; control('text', text); }
      };
      const stop = poller(id, 100, (d) => { if (d && !mine) dots.forEach((_, i) => show(i, d.pixels ? d.pixels[i] : 0)); });
      return () => { stop(); control('pixels', null); };
    },

    leds(box, id) {
      box.innerHTML = `<div class="leds" role="group" aria-label="LED strip">${'<span></span>'.repeat(84)}</div>
        <div class="rcn-tools"><input type="color" value="#00a0ff" aria-label="Color">
          <button class="rcn-btn quiet small" data-do="fill">Fill</button>
          <button class="rcn-btn quiet small" data-do="rainbow">Rainbow</button>
          <button class="rcn-btn quiet small" data-do="off">Off</button>
          <button class="rcn-btn quiet small" data-do="reset">Reset</button></div>`;
      const leds = [...box.querySelector('.leds').children], colors = leds.map(() => [0, 0, 0]);
      const chosen = () => { const h = box.querySelector('[type=color]').value; return [1, 3, 5].map((i) => parseInt(h.slice(i, i + 2), 16)); };
      let mine = false;
      const show = (i, c) => { colors[i] = c; leds[i].style.background = `rgb(${c.join(',')})`; };
      const send = sender(() => control('leds', colors));
      const all = (f) => { mine = true; leds.forEach((_, i) => show(i, f(i))); send(); };
      leds.forEach((el, i) => { el.title = i === 0 ? 'LED 0, front left' : i === 83 ? 'LED 83, front right' : `LED ${i}`; });
      paintable(box.querySelector('.leds'), (i) => { mine = true; show(i, chosen()); send(); });
      box.querySelector('[data-do=fill]').onclick = () => { const c = chosen(); all(() => c); };
      box.querySelector('[data-do=rainbow]').onclick = () => all(rainbow);
      box.querySelector('[data-do=off]').onclick = () => all(() => [0, 0, 0]);
      box.querySelector('[data-do=reset]').onclick = () => { mine = false; control('leds', null); };
      const stop = poller(id, 200, (d) => { if (d && !mine) leds.forEach((_, i) => show(i, (d.colors && d.colors[i]) || [0, 0, 0])); });
      return () => { stop(); control('leds', null); };
    },
  };

  function single(box, id, feed, series, fixed) {
    box.innerHTML = '';
    const line = chart(box, [series], WINDOW_S, fixed);
    return poller(id, 150, (d) => { if (d) { line.add(d[feed]); line.draw(d.now); } });
  }

  function rainbow(i) {
    const h = (i / 84) * 6, x = 1 - Math.abs((h % 2) - 1);
    const c = [[1, x, 0], [x, 1, 0], [0, 1, x], [0, x, 1], [x, 0, 1], [1, 0, x]][Math.floor(h)];
    return c.map((v) => Math.round(v * 255));
  }

  // At most ten sends a second while drawing, the last one always.
  function sender(send) {
    let timer = null, again = false;
    return function go() {
      if (timer) { again = true; return; }
      send();
      timer = setTimeout(() => { timer = null; if (again) { again = false; go(); } }, 100);
    };
  }

  // A press or a drag over a grid of cells, also by touch: onCell(index, first).
  function paintable(grid, onCell) {
    let last = -1, down = false;
    const at = (e) => {
      const cell = document.elementFromPoint(e.clientX, e.clientY);
      return cell && cell.parentElement === grid ? [...grid.children].indexOf(cell) : -1;
    };
    grid.addEventListener('pointerdown', (e) => {
      const i = at(e);
      if (i < 0) return;
      e.preventDefault(); grid.setPointerCapture(e.pointerId);
      down = true; last = i; onCell(i, true);
    });
    grid.addEventListener('pointermove', (e) => {
      const i = down ? at(e) : -1;
      if (i >= 0 && i !== last) { last = i; onCell(i, false); }
    });
    for (const ev of ['pointerup', 'pointercancel']) grid.addEventListener(ev, () => { down = false; });
  }

  // The car points up; turning left by h moves north h clockwise.
  function drawCompass(canvas, heading) {
    const [c, w, h] = fit(canvas), r = Math.min(w, h) / 2 - 8;
    c.textAlign = 'center';
    if (heading === null) { c.fillStyle = token('--rcn-text-muted'); c.font = font(14); c.fillText('No reading', w / 2, h / 2); return; }
    c.translate(w / 2, h / 2);
    c.strokeStyle = token('--rcn-steel'); c.lineWidth = 2; c.beginPath(); c.arc(0, 0, r, 0, 2 * Math.PI); c.stroke();
    c.fillStyle = token('--rcn-mist'); c.beginPath(); c.moveTo(0, -16); c.lineTo(-7, 9); c.lineTo(7, 9); c.fill();
    c.rotate((heading * Math.PI) / 180);
    c.fillStyle = token('--rcn-orange'); c.beginPath(); c.moveTo(0, -r + 4); c.lineTo(-7, -r + 20); c.lineTo(7, -r + 20); c.fill();
    c.font = font(14, 700); c.fillText('N', 0, -r + 36);
  }

  // The front of the car from above, its wheels turned by the command.
  function drawFront(c, w, h, steer) {
    const x = w / 2, y = h * 0.55, half = Math.min(w * 0.3, 90), long = Math.min(h * 0.6, 60), wide = long * 0.42;
    c.lineCap = 'round'; c.lineWidth = 6; c.strokeStyle = token('--rcn-steel');
    c.beginPath(); c.moveTo(x - half, y); c.lineTo(x + half, y); c.moveTo(x, y); c.lineTo(x, h); c.stroke();
    c.fillStyle = steer ? token('--rcn-orange') : token('--rcn-mist');
    for (const side of [-1, 1]) {
      c.save(); c.translate(x + side * half, y); c.rotate((steer * 30 * Math.PI) / 180);
      c.beginPath(); c.roundRect(-wide / 2, -long / 2, wide, long, 6); c.fill(); c.restore();
    }
  }

  function open(box, id, kind) {
    const close = KINDS[kind](box, id);
    return { close() { close(); box.replaceChildren(); } };
  }

  window.RcnPartViews = { open };
})();
