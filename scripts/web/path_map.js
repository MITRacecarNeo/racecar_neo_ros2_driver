/* A map of a path: pan, zoom and labels. From the path's start with ahead up
   and a 1 m grid, or on a loaded map as the Mapper shows it.
   Served at /ui/path_map.js by scripts/webui.py; needs /ui/mapview_core.js.

   const map = RcnPathMap.create(canvas, { points, draw, grid })
     points()      every [x, y] (m) to keep in view until the user moves the map
     draw(ctx)     the page's layers, on top of the grid
     grid()        the loaded map (mv.fetchGrid), null for none; may be left out
     map.mv        the RcnMapView; map.draw() redraw; map.center() fit and straighten again
     map.dots(ctx, points, color)          a dot at each point
     map.label(ctx, x, y, text)            upright text beside a canvas point */
(function () {
  'use strict';
  const { token, font } = RcnUi;
  const CLOSEST = 110;  // px per meter until the user zooms in: a scale bar of 1 m

  function create(canvas, { points, draw: layers, grid: loaded = () => null }) {
    let touched = false, shown = null;
    const mv = RcnMapView.create(canvas, { draw: () => draw() });
    mv.view.rot = -Math.PI / 2;  // ahead of the car is up
    for (const ev of ['pointerdown', 'wheel']) canvas.addEventListener(ev, () => { touched = true; });
    canvas.addEventListener('keydown', (e) => {
      const v = mv.view, by = 40 / v.scale, zoom = { '+': 1.3, '=': 1.3, '-': 1 / 1.3 }[e.key];
      const pan = (loaded() ? { ArrowUp: [0, by], ArrowDown: [0, -by], ArrowLeft: [-by, 0], ArrowRight: [by, 0] }
        : { ArrowUp: [by, 0], ArrowDown: [-by, 0], ArrowLeft: [0, by], ArrowRight: [0, -by] })[e.key];
      if (e.ctrlKey || e.metaKey || !(zoom || pan)) return;
      e.preventDefault();
      touched = true;
      if (zoom) v.scale = Math.max(5, Math.min(1000, v.scale * zoom)); else { v.cx += pan[0]; v.cy += pan[1]; }
      draw();
    });

    function fit() {
      if (loaded()) { fitMap(loaded()); return; }
      const all = [[0, 0], ...points()], xs = all.map((p) => p[0]), ys = all.map((p) => p[1]);
      const x0 = Math.min(...xs) - 0.2, x1 = Math.max(...xs) + 0.4, y0 = Math.min(...ys) - 0.2, y1 = Math.max(...ys) + 0.2;
      mv.view.cx = (x0 + x1) / 2; mv.view.cy = (y0 + y1) / 2;
      mv.view.scale = Math.max(5, Math.min(CLOSEST, canvas.clientHeight / (x1 - x0) * 0.9, canvas.clientWidth / (y1 - y0) * 0.9));
    }
    // What is on the map with room around it, or the whole map.
    function fitMap(g) {
      const all = points();
      if (!all.length) { mv.fit(g); mv.view.scale = Math.min(CLOSEST, mv.view.scale); return; }
      const xs = all.map((p) => p[0]), ys = all.map((p) => p[1]), room = 1.5;
      const x0 = Math.min(...xs) - room, x1 = Math.max(...xs) + room, y0 = Math.min(...ys) - room, y1 = Math.max(...ys) + room;
      mv.view.cx = (x0 + x1) / 2; mv.view.cy = (y0 + y1) / 2;
      mv.view.scale = Math.max(5, Math.min(CLOSEST, canvas.clientWidth / (x1 - x0), canvas.clientHeight / (y1 - y0)));
    }
    function grid() {
      const reach = Math.ceil((canvas.clientWidth + canvas.clientHeight) / mv.view.scale / 2) + 1;
      if (reach > 60) return;
      const cx = Math.round(mv.view.cx), cy = Math.round(mv.view.cy);
      for (let i = -reach; i <= reach; i += 1) {
        mv.drawLine([[cx + i, cy - reach], [cx + i, cy + reach]], token('--map-line'), 1);
        mv.drawLine([[cx - reach, cy + i], [cx + reach, cy + i]], token('--map-line'), 1);
      }
    }
    function dots(ctx, list, color) {
      const d = devicePixelRatio;
      for (const p of list) {
        const [x, y] = mv.toScreen(p[0], p[1]);
        ctx.fillStyle = color; ctx.strokeStyle = token('--map-outline'); ctx.lineWidth = d;
        ctx.beginPath(); ctx.arc(x, y, 4.5 * d, 0, 7); ctx.fill(); ctx.stroke();
      }
    }
    function label(ctx, x, y, text) {
      const d = devicePixelRatio;
      ctx.save();
      ctx.translate(x, y); ctx.rotate(-mv.view.rot);
      ctx.font = font(13 * d); ctx.lineJoin = 'round'; ctx.lineWidth = 4 * d; ctx.strokeStyle = token('--map-unknown'); ctx.fillStyle = token('--path-ideal');
      ctx.strokeText(text, 8 * d, -6 * d); ctx.fillText(text, 8 * d, -6 * d);
      ctx.restore();
    }
    function draw() {
      const g = loaded();
      if (g !== shown) {
        shown = g; touched = false;
        mv.view.rot = g ? 0 : -Math.PI / 2;
      }
      if (!touched) fit();
      mv.frame((ctx) => { if (g) mv.drawGrid(g); else grid(); layers(ctx); });
    }
    return { mv, draw, dots, label, center() { touched = false; mv.view.rot = shown ? 0 : -Math.PI / 2; draw(); } };
  }

  window.RcnPathMap = { create };
})();
