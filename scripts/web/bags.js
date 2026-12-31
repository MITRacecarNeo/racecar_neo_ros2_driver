/* The recordings list of Data Review, and helpers Data Capture uses too. Served at /ui/bags.js by
   scripts/webui.py; needs /ui/ui.js. Styles are .rcn-bags in rcn.css.

   const list = RcnBags.mount(el, { open(name), remove(name) })
     fills `el` with the Recordings, Missions and Calibration lists, search and
     pages, from api/bags; `remove` adds Delete beside the largest recordings
     when storage is low.
     list.load()       read again; list.row(name) the row of a recording
   RcnBags.sizeOf(bytes), clock(sec), when(row), post(path, body)
   RcnBags.pager(el, size, draw)   previous, "n of m", next; .slice(rows)
   RcnBags.progressBar(el)         on(true) fills toward the end, on(false) completes */
(function () {
  'use strict';
  const { esc, icon } = RcnUi;
  const PAGE_SIZE = 10;
  const KINDS = [['rec', 'Recordings'], ['mission', 'Missions'], ['cal', 'Calibration']];

  function sizeOf(bytes) {
    let v = bytes || 0, unit = 'B';
    for (const u of ['KB', 'MB', 'GB', 'TB']) { if (v < 1024) break; v /= 1024; unit = u; }
    return unit === 'B' ? `${Math.round(v)} B` : `${v.toFixed(1)} ${unit}`;
  }
  function clock(sec) {
    const s = Math.max(0, Math.floor((sec || 0) + 1e-6)), h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60), r = s % 60;
    const two = (n) => String(n).padStart(2, '0');
    return h ? `${h}:${two(m)}:${two(r)}` : `${m}:${two(r)}`;
  }
  function when(row) {
    const m = /^(\d{4})(\d{2})(\d{2})_(\d{2})(\d{2})/.exec(row.name);
    const d = m ? new Date(+m[1], +m[2] - 1, +m[3], +m[4], +m[5]) : new Date(row.modified * 1000);
    return d.toLocaleString([], { month: 'short', day: 'numeric', hour: '2-digit', minute: '2-digit' });
  }
  async function post(path, body) {
    const res = await fetch(path, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
    return res.json();
  }

  function pager(box, size, draw) {
    box.classList.add('rcn-pager');
    box.innerHTML = `<button class="rcn-btn quiet small prev" aria-label="Previous page">${icon('chevron-down')}</button><span></span>`
      + `<button class="rcn-btn quiet small next" aria-label="Next page">${icon('chevron-down')}</button>`;
    const p = { page: 0, size };
    const [prev, label, next] = box.children;
    prev.onclick = () => { p.page -= 1; draw(); };
    next.onclick = () => { p.page += 1; draw(); };
    p.slice = (rows) => {
      const pages = Math.max(1, Math.ceil(rows.length / p.size));
      p.page = Math.max(0, Math.min(p.page, pages - 1));
      box.hidden = pages < 2;
      label.textContent = `${p.page + 1} of ${pages}`;
      prev.disabled = p.page === 0;
      next.disabled = p.page >= pages - 1;
      return rows.slice(p.page * p.size, (p.page + 1) * p.size);
    };
    return p;
  }

  // The 8080 launch page's bar: fills toward the end while waiting, then completes.
  function progressBar(bar) {
    bar.classList.add('rcn-loadbar');
    bar.innerHTML = '<div></div>';
    bar.hidden = true;
    let timer = null, t0 = 0;
    return (on) => {
      const fill = bar.firstElementChild;
      if (on) {
        if (timer) return;
        bar.hidden = false; fill.style.width = '0'; t0 = Date.now();
        timer = setInterval(() => { fill.style.width = `${Math.round(95 * (1 - Math.exp(-(Date.now() - t0) / 6000)))}%`; }, 200);
      } else if (timer) {
        clearInterval(timer); timer = null;
        fill.style.width = '100%';
        setTimeout(() => { if (!timer) bar.hidden = true; }, 450);
      }
    };
  }

  function mount(el, opts) {
    el.classList.add('rcn-bags');
    el.innerHTML = `<div class="storage" hidden></div>
      <div class="bar">${KINDS.map(([k, label]) => `<button class="rcn-btn quiet small" data-kind="${k}" aria-pressed="${k === 'rec'}">${label}</button>`).join('')}
        <input class="rcn-input" type="search" placeholder="Search" aria-label="Search" autocomplete="off" spellcheck="false"></div>
      <div class="loading" role="progressbar" aria-label="Loading recordings"></div>
      <div class="list"></div><div class="pages"></div>`;
    const at = (sel) => el.querySelector(sel);
    const loading = progressBar(at('.loading'));
    const pages = pager(at('.pages'), PAGE_SIZE, () => { render(); el.scrollIntoView({ block: 'nearest' }); });
    let data = null, kind = 'rec', shown = '';
    const kindOf = (b) => (b.calibration ? 'cal' : b.mission ? 'mission' : 'rec');
    const put = (node, html) => { if (node.innerHTML !== html) node.innerHTML = html; };

    function render() {
      if (!data) return;
      const q = at('input').value.trim().toLowerCase();
      const rows = pages.slice(data.bags.filter((b) => kindOf(b) === kind)
        .filter((b) => !q || `${b.name} ${b.notes} ${b.surface}`.toLowerCase().includes(q)));
      const html = rows.map((b) => `<button class="row" data-name="${esc(b.name)}"${b.recording ? ' disabled' : ''}>
        <span class="nm">${b.recording ? icon('record') : ''}${esc(b.name)}${b.map ? `<span data-tip="${esc(b.map)}">${icon('map')}</span>` : ''}</span>
        <span class="sz">${sizeOf(b.size_bytes)}</span>
        <span class="meta">${esc(when(b))}${b.duration_sec ? ` \u00b7 ${clock(b.duration_sec)}` : ''}</span></button>`).join('')
        || '<p class="rcn-muted">No recordings</p>';
      if (html !== shown) { shown = html; at('.list').innerHTML = html; }
      const sp = data.space || {};
      at('.storage').hidden = !sp.low;
      if (sp.low) {
        put(at('.storage'), `<b>Storage low</b>${(sp.largest || []).map((b) => `<div class="big">
          <button class="row" data-name="${esc(b.name)}"><span class="nm">${esc(b.name)}</span><span class="sz">${sizeOf(b.size_bytes)}</span></button>
          ${opts.remove ? `<button class="rcn-btn quiet small" data-del="${esc(b.name)}">Delete</button>` : ''}</div>`).join('')}`);
      }
    }
    async function load() {
      if (!data) loading(true);
      try {
        const res = await fetch('api/bags');
        if (res.ok) data = await res.json();
      } catch (err) { /* the next load tries again */ } finally { loading(false); }
      render();
    }
    el.addEventListener('click', (e) => {
      const k = e.target.closest('[data-kind]'), del = e.target.closest('[data-del]'), row = e.target.closest('[data-name]');
      if (k) {
        kind = k.dataset.kind; pages.page = 0;
        for (const b of el.querySelectorAll('[data-kind]')) b.setAttribute('aria-pressed', String(b === k));
        render();
      } else if (del) opts.remove(del.dataset.del);
      else if (row && !row.disabled) opts.open(row.dataset.name);
    });
    at('input').addEventListener('input', () => { pages.page = 0; render(); });
    return { load, row: (name) => data && data.bags.find((b) => b.name === name) };
  }

  window.RcnBags = { mount, pager, progressBar, sizeOf, clock, when, post, PAGE_SIZE };
})();
