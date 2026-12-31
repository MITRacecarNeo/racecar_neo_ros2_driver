/* The car's body moved by its IMU, on a canvas: the 3D model of the car, or a
   car of simple solids without one. Served at /ui/body3d.js by scripts/webui.py;
   needs /ui/ui.js, and the page's import map must name "three" (car3d.js).

   const body = RcnBody.create(url, redraw)
     url: the model, loaded at the first draw; redraw() runs once it is there
     body.draw(ctx, w, h, row)    row: [t, roll, pitch, yaw, ax, ay, az, turn],
                                  degrees, m/s^2 without gravity, deg/s
     body.readout(row)            roll, pitch and heading as HTML
     body.spin(root, selector)    a drag inside `selector` turns the view */
(function () {
  'use strict';
  const { token } = RcnUi;

  // In place of the 3D model: a car built of simple solids, meters, x forward, y left, z up.
  const block = (x0, x1, y0, y1, z0, z1, color) => ({ color, pts: [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0], [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]],
    faces: [[3, 2, 1, 0], [4, 5, 6, 7], [0, 1, 5, 4], [2, 3, 7, 6], [1, 2, 6, 5], [3, 0, 4, 7]] });
  // A round solid along y (a wheel) or z (the lidar).
  function round(x, y, z, r, half, along, color) {
    const N = 14, pts = [];
    for (const s of [-half, half]) {
      for (let i = 0; i < N; i++) {
        const a = (2 * Math.PI * i) / N, c = r * Math.cos(a), d = r * Math.sin(a);
        pts.push(along === 'y' ? [x + d, y + s, z + c] : [x + c, y + d, z + s]);
      }
    }
    const ring = [...Array(N).keys()];
    return { color, pts, faces: [[...ring].reverse(), ring.map((i) => i + N), ...ring.map((i) => [i, (i + 1) % N, ((i + 1) % N) + N, i + N])] };
  }
  const WHEEL = [80, 81, 102], CAR = [
    round(-0.16, 0.11, -0.03, 0.055, 0.022, 'y', WHEEL), round(-0.16, -0.11, -0.03, 0.055, 0.022, 'y', WHEEL),
    round(0.16, 0.11, -0.03, 0.055, 0.022, 'y', WHEEL), round(0.16, -0.11, -0.03, 0.055, 0.022, 'y', WHEEL),
    block(-0.22, 0.22, -0.085, 0.085, -0.03, 0.03, [160, 25, 54]),
    block(-0.18, 0.08, -0.07, 0.07, 0.03, 0.075, [227, 227, 235]),
    block(0.22, 0.25, -0.1, 0.1, -0.03, 0.01, [244, 154, 75]),
    round(0.13, 0, 0.055, 0.035, 0.025, 'z', [66, 63, 82]),
  ];

  function create(url, redraw) {
    let view = { az: -2.35, el: 0.5 };
    // null until the first draw, false on a car without a model or a browser without WebGL.
    let model = null;
    function loadModel() {
      if (model !== null) return;
      model = 'loading';
      import('./car3d.js?v={{asset}}').then((m) => m.load(url)).catch(() => false).then((car) => {
        model = car;
        redraw();
      });
    }

    function draw(ctx, w, h, row) {
      loadModel();
      const rad = Math.PI / 180, [, roll, pitch, yaw, ax, ay, az, turn] = row;
      const [cr, sr, cp, sp, cy, sy] = [Math.cos(roll * rad), Math.sin(roll * rad), Math.cos(pitch * rad), Math.sin(pitch * rad), Math.cos(yaw * rad), Math.sin(yaw * rad)];
      // Yaw, then pitch, then roll: the car's axes in the world.
      const world = ([x, y, z]) => {
        const y1 = cr * y - sr * z, z1 = sr * y + cr * z, x2 = cp * x + sp * z1, z2 = -sp * x + cp * z1;
        return [cy * x2 - sy * y1, sy * x2 + cy * y1, z2];
      };
      const [ca, sa, ce, se] = [Math.cos(view.az), Math.sin(view.az), Math.cos(view.el), Math.sin(view.el)];
      const k = Math.min(w, h * 1.25) / 0.75;
      // Screen x and y, and how near the eye a point is.
      const seen = ([x, y, z]) => {
        const u = -sa * x + ca * y, d = ca * x + sa * y;
        return [w / 2 + u * k, h / 2 - (ce * z - se * d) * k, ce * d + se * z];
      };
      const line = (a, b) => { const [p1, p2] = [seen(a), seen(b)]; ctx.moveTo(p1[0], p1[1]); ctx.lineTo(p2[0], p2[1]); };
      const floor = -0.1;
      ctx.strokeStyle = token('--rcn-steel'); ctx.lineWidth = 1; ctx.beginPath();
      for (let g = -4; g <= 4; g++) { line([g * 0.1, -0.4, floor], [g * 0.1, 0.4, floor]); line([-0.4, g * 0.1, floor], [0.4, g * 0.1, floor]); }
      ctx.stroke();
      if (model && model.draw) {
        const car = model.draw(w, h, window.devicePixelRatio || 1, k, view.az, view.el, roll * rad, pitch * rad, yaw * rad);
        if (car) ctx.drawImage(car, 0, 0, w, h); else model = false;
      }
      const solids = (model === false ? CAR : []).map((s) => {
        const src = s.pts.map(world), pts = src.map(seen);
        return { ...s, src, pts, near: pts.reduce((m, v) => m + v[2], 0) / pts.length };
      }).sort((a, b) => a.near - b.near);
      for (const s of solids) {
        for (const face of s.faces) {
          const v = face.map((i) => s.pts[i]);
          const cross = (v[1][0] - v[0][0]) * (v[2][1] - v[0][1]) - (v[1][1] - v[0][1]) * (v[2][0] - v[0][0]);
          if (cross >= 0) continue;  // facing away
          const wv = face.slice(0, 3).map((i) => s.src[i]);
          const e1 = wv[1].map((c, i) => c - wv[0][i]), e2 = wv[2].map((c, i) => c - wv[0][i]);
          const n = [e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]];
          const light = 0.62 + 0.38 * Math.max(0, (0.3 * n[0] + 0.2 * n[1] + 0.93 * n[2]) / (Math.hypot(...n) || 1));
          ctx.fillStyle = `rgb(${s.color.map((c) => Math.round(c * light)).join(',')})`;
          ctx.strokeStyle = ctx.fillStyle; ctx.lineWidth = 0.7;
          ctx.beginPath(); v.forEach((c, i) => (i ? ctx.lineTo(c[0], c[1]) : ctx.moveTo(c[0], c[1]))); ctx.closePath(); ctx.fill(); ctx.stroke();
        }
      }
      const tipTo = (a, b) => {
        const d = Math.atan2(b[1] - a[1], b[0] - a[0]);
        ctx.beginPath(); ctx.moveTo(b[0], b[1]);
        for (const s of [2.6, -2.6]) ctx.lineTo(b[0] + 9 * Math.cos(d + s), b[1] + 9 * Math.sin(d + s));
        ctx.closePath(); ctx.fill();
      };
      // Acceleration from the car's middle: 1 m/s^2 is 5 cm of the drawing.
      const push = Math.hypot(ax, ay, az);
      if (push > 0.3) {
        const s = 0.05 * Math.min(1, 8 / push), a = seen(world([0, 0, 0.08])), b = seen(world([ax * s, ay * s, 0.08 + az * s]));
        ctx.strokeStyle = ctx.fillStyle = token('--rcn-gold'); ctx.lineWidth = 3; ctx.lineCap = 'round';
        ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
        tipTo(a, b);
      }
      // Turning: an arc on the floor, 1 deg/s drawn as 1 degree.
      if (Math.abs(turn) > 3) {
        const sweep = Math.max(-170, Math.min(170, turn)) * rad, arc = [];
        for (let i = 0; i <= 24; i++) { const g = yaw * rad + (sweep * i) / 24; arc.push(seen([0.36 * Math.cos(g), 0.36 * Math.sin(g), floor])); }
        ctx.strokeStyle = ctx.fillStyle = token('--rcn-orange'); ctx.lineWidth = 3;
        ctx.beginPath(); arc.forEach((c, i) => (i ? ctx.lineTo(c[0], c[1]) : ctx.moveTo(c[0], c[1]))); ctx.stroke();
        tipTo(arc[22], arc[24]);
      }
    }

    function readout(row) {
      const [, roll, pitch, yaw] = row, heading = (Math.round(yaw % 360) + 360) % 360;
      return [['Roll', roll.toFixed(1)], ['Pitch', pitch.toFixed(1)], ['Heading', heading]]
        .map(([n, v]) => `<span><small>${n}</small> ${v}\u00b0</span>`).join('');
    }

    function spin(root, selector) {
      let from = null;
      root.addEventListener('pointerdown', (e) => {
        const box = e.target.closest(selector);
        if (box) { from = { x: e.clientX, y: e.clientY, ...view }; box.setPointerCapture(e.pointerId); }
      });
      root.addEventListener('pointermove', (e) => {
        if (!from) return;
        view = { az: from.az - (e.clientX - from.x) * 0.01, el: Math.max(0.05, Math.min(1.5, from.el + (e.clientY - from.y) * 0.01)) };
        redraw();
      });
      for (const ev of ['pointerup', 'pointercancel']) root.addEventListener(ev, () => { from = null; });
    }

    return { draw, readout, spin };
  }

  window.RcnBody = { create };
})();
