/* The graph of a Modules program: a box per state, a row per transition, and
   wires from the rows to the states they lead to. Served at /ui/state_graph.js
   by scripts/webui.py; needs /ui/ui.js. Styles are .rcn-graph in rcn.css.

   const g = RcnStateGraph.create(el, { palette, describe, on })
     palette        an element of buttons with data-add="<module>"; a drag or a press adds one
                    and with data-do="<action>", dropped on a box
     describe(s)    {icon, color, values: [[label, html]], rows: [[label, html]], grows, acts};
                    color is a class of the box: '', 'quiet' or 'manual'; acts is
                    [[icon, label, html]], the actions under the rows. Start: only acts
     on             what the user did; the page changes the program and calls show():
       add(module, x, y), move(id, x, y), connect(id, row, to), select(id, row),
       remove(id, dropped)    dropped: a box dragged into the trash can
       cut(id, row)           a wire's delete button
       grow(id)               "+ Transition" on a box
       acts(id)               the names of a box's actions
       takes(what, id)        whether the box can have the action
       attach(what, id)       an action from the palette; id null: it was pressed, not dragged
       act(id, i), moveAct(id, i, to), removeAct(id, i)   a box's action: tap, drag, trash can
       edit(what)             'duplicate', 'cut', 'paste' or 'undo': the buttons at the lower left
     g.show(program)          draw it; ids 'start' and the states' ids
     g.select(id, row, act)   outline a box, and the wire of one of its rows or an action
     g.lock(on)               no changes, only pan, zoom and select
     g.run({id, seconds, from, row} | null)   the running state and the wire that led there
     g.center()               fit the whole program; g.reveal(id) only when a box is out of view
     g.can({duplicate, cut, paste, undo})   which of these buttons work now
     g.free(x, y, h)          the first [x, y] from there down where a box h high fits
     g.tall()                 the view is taller than wide
     g.bottom(id)             the y where a box ends

   A wire is dragged from a socket, or by any place on it, to a box; dropped on
   nothing, it is taken off. A tap on a wire selects its row. */
(function () {
  'use strict';
  const { esc, icon } = RcnUi;
  const MIN = 0.35, MAX = 1.6, STEP = 20, GAP = 64;
  const slip = (e) => (e.pointerType === 'touch' ? 12 : 5);  // px a tap may move

  function create(el, { palette, describe, on }) {
    el.classList.add('rcn-graph');
    el.innerHTML = `<div class="world"><svg aria-hidden="true"></svg><button class="cut" aria-label="Delete transition" title="Delete" hidden>${icon('trash')}</button></div>
      <div class="trash" aria-hidden="true">${icon('trash')}</div><div class="zoom edit">
${[['duplicate', 'copy', 'Duplicate'], ['cut', 'cut', 'Cut'], ['paste', 'paste', 'Paste'], ['undo', 'rotate-left', 'Undo']].map(([k, i, name]) => `      <button class="rcn-btn quiet" data-edit="${k}" aria-label="${name}" title="${name}" disabled>${icon(i)}</button>`).join('\n')}</div><div class="zoom">
      <button class="rcn-btn quiet" data-zoom="0.8" aria-label="Zoom out">${icon('minus')}</button>
      <button class="rcn-btn quiet" data-zoom="1.25" aria-label="Zoom in">${icon('plus')}</button>
      <button class="rcn-btn quiet" data-zoom="0" aria-label="Center" title="Center">${icon('target')}</button></div>`;
    let drag = null, pinch = null;
    const world = el.querySelector('.world'), svg = world.querySelector('svg'), cut = world.querySelector('.cut'), trash = el.querySelector('.trash');
    const view = { x: 0, y: 0, k: 1 };
    let program = { states: [] }, picked = null, pickedRow = null, pickedAct = null, locked = false, now = null, loose = null;

    const box = (id) => world.querySelector(`[data-id="${CSS.escape(id)}"]`);
    const placed = (id) => (id === 'start' ? program.start_at : program.states.find((s) => s.id === id).at) || [0, 0];
    const toWorld = (e) => {
      const r = el.getBoundingClientRect();
      return [(e.clientX - r.left - view.x) / view.k, (e.clientY - r.top - view.y) / view.k];
    };
    function apply() {
      world.style.transform = `translate(${view.x}px, ${view.y}px) scale(${view.k})`;
      el.style.backgroundPosition = `${view.x}px ${view.y}px`;
      el.style.backgroundSize = `${STEP * view.k}px ${STEP * view.k}px`;
    }
    function size() { cut.style.transform = `scale(${1 / view.k})`; wires(); }
    function zoom(by, cx = el.clientWidth / 2, cy = el.clientHeight / 2) {
      const k = Math.max(MIN, Math.min(MAX, view.k * by));
      view.x = cx - (cx - view.x) * k / view.k; view.y = cy - (cy - view.y) * k / view.k; view.k = k;
      apply(); size();
    }
    function center() {
      const all = [...world.querySelectorAll('.node')];
      if (!all.length || !el.clientWidth) return;
      const x0 = Math.min(...all.map((n) => n.offsetLeft)) - 30, x1 = Math.max(...all.map((n) => n.offsetLeft + n.offsetWidth)) + 30;
      const y0 = Math.min(...all.map((n) => n.offsetTop)) - 20, y1 = Math.max(...all.map((n) => n.offsetTop + n.offsetHeight)) + 50;
      const top = 44, high = el.clientHeight - top - (tall() ? 56 : 0);  // free of the page's line, and of the buttons on a narrow screen
      view.k = Math.max(MIN, Math.min(1, el.clientWidth / (x1 - x0), high / (y1 - y0)));
      view.x = (el.clientWidth - (x0 + x1) * view.k) / 2; view.y = top + (high - (y0 + y1) * view.k) / 2;
      if (all.length === 1) { view.x = 24 - x0 - 30; view.y = el.clientHeight / 3 - y0; }  // Start alone: room to its right
      apply(); size();
    }
    // A place to the right of every box; below them on a tall screen.
    const tall = () => el.clientHeight > el.clientWidth;
    function room() {
      const all = [...world.querySelectorAll('.node')];
      if (tall()) return [all[0].offsetLeft + 40, Math.max(...all.map((n) => n.offsetTop + n.offsetHeight)) + 36];
      const last = all.reduce((a, b) => (b.offsetLeft + b.offsetWidth > a.offsetLeft + a.offsetWidth ? b : a));
      return [last.offsetLeft + last.offsetWidth + GAP, last.offsetTop];
    }
    // Fit the program again when a box is out of view.
    function reveal(id) {
      const n = box(id), r = el.getBoundingClientRect(), b = n && n.getBoundingClientRect();
      if (b && (b.left < r.left || b.right > r.right || b.top < r.top || b.bottom > r.bottom)) center();
    }

    // ---- drawing ----
    const socket = (row, to) => `<button class="out${to ? '' : ' open'}" data-row="${row}" tabindex="-1" aria-hidden="true"></button>`;
    const acts = (list) => list.map(([i, k, v], n) => `<div class="act" data-act="${n}">${icon(i)}<span>${esc(k)}</span><b>${v}</b></div>`).join('');
    function node(s) {
      const d = describe(s);
      return `<div class="node ${d.color}" data-id="${esc(s.id)}" tabindex="0" role="button" aria-label="${esc(s.name)}">
        <header><i class="in"></i>${icon(d.icon)}<span class="title">${esc(s.name)}</span><span class="held"></span></header>
        ${d.values.length ? `<div class="values">${d.values.map(([k, v]) => `<div><span>${esc(k)}</span><b>${v}</b></div>`).join('')}</div>` : ''}
        ${d.rows.map(([k, v], i) => `<div class="row" data-row="${i}"><span>${esc(k)}</span><b>${v}</b>${socket(i, s.transitions[i].to)}</div>`).join('')}
        ${d.grows ? `<button class="grow" tabindex="-1">${icon('plus')}Transition</button>` : ''}${acts(d.acts)}</div>`;
    }
    function show(next) {
      program = next;
      const focus = document.activeElement && world.contains(document.activeElement) ? document.activeElement.dataset.id : null;
      for (const n of [...world.querySelectorAll('.node')]) n.remove();
      const first = describe({ id: 'start' }).acts;
      world.insertAdjacentHTML('beforeend', `<div class="node quiet start${first.length ? ' acts' : ''}" data-id="start" tabindex="0" role="button" aria-label="Start"><header><span class="title">Start</span></header>${socket(0, program.start)}${acts(first)}</div>${program.states.map(node).join('')}`);
      for (const n of world.querySelectorAll('.node')) put(n, placed(n.dataset.id));
      mark();
      if (focus && box(focus)) box(focus).focus({ preventScroll: true });
    }
    const put = (n, [x, y]) => { n.style.left = `${x}px`; n.style.top = `${y}px`; };
    function mark() {
      for (const n of world.querySelectorAll('.node')) {
        const id = n.dataset.id;
        n.classList.toggle('picked', id === picked);
        n.classList.toggle('now', !!now && id === now.id);
        n.querySelectorAll('.act').forEach((a, i) => a.classList.toggle('chosen', id === picked && i === pickedAct));
        const held = n.querySelector('.held');
        if (held) held.textContent = now && id === now.id && now.seconds !== null ? `${now.seconds.toFixed(1)} s` : '';
      }
      wires();
    }
    const end = (n) => [n.offsetLeft, n.offsetTop + 16];
    function mouth(n, row) {
      const r = n.querySelector(`.out[data-row="${row}"]`).parentElement;
      return [n.offsetLeft + n.offsetWidth, n.offsetTop + (r === n ? 16 : r.offsetTop + r.offsetHeight / 2)];
    }
    // Ahead: one curve. Back: out to the right, across between or below the boxes, in from the left.
    function curve(from, to, a, b) {
      const [x, y] = from, [u, v] = [to[0] - 9, to[1]];
      if (u > x + 10) { const k = Math.max(24, (u - x) / 2); return `M${x} ${y}C${x + k} ${y} ${u - k} ${v} ${u} ${v}`; }
      const low = a.offsetTop + a.offsetHeight, end = b.offsetTop + b.offsetHeight;
      const m = b.offsetTop > low ? (low + b.offsetTop) / 2 : a.offsetTop > end ? (end + a.offsetTop) / 2 : Math.max(low, end) + 28;
      return `M${x} ${y}C${x + 50} ${y} ${x + 50} ${m} ${(x + u) / 2} ${m}S${u - 50} ${v} ${u} ${v}`;
    }
    function wires() {
      let out = '<defs><marker id="rcn-tip" viewBox="0 0 8 8" refX="6" refY="4" markerWidth="9" markerHeight="9" orient="auto" markerUnits="userSpaceOnUse"><path d="M0 0L8 4L0 8z"/></marker></defs>';
      const line = (d, cls) => `<path class="edge" d="${d}"/><path class="wire ${cls}" d="${d}" marker-end="url(#rcn-tip)"/>`;
      const link = (id, row, d, cls) => `<g class="link" data-from="${esc(id)}" data-row="${row}">${line(d, cls)}<path class="hit" d="${d}"/></g>`;
      const all = [['start', 0, program.start], ...program.states.flatMap((s) => s.transitions.map((t, i) => [s.id, i, t.to]))];
      let hot = '';
      for (const [id, row, to] of all) {
        if (!to || !box(to) || (loose && loose.id === id && loose.row === row)) continue;
        const a = box(id), b = box(to), used = now && now.id === to && now.from === id && now.row === row;
        const chosen = id === picked && row === pickedRow;
        const d = link(id, row, curve(mouth(a, row), end(b), a, b), `${used ? 'used' : ''}${chosen ? ' chosen' : ''}`);
        if (used || chosen) hot += d; else out += d;
      }
      if (loose) {
        const [x, y] = mouth(box(loose.id), loose.row), k = Math.max(24, Math.abs(loose.at[0] - x) / 2);
        hot += line(`M${x} ${y}C${x + k} ${y} ${loose.at[0] - k} ${loose.at[1]} ${loose.at[0]} ${loose.at[1]}`, 'loose');
      }
      svg.innerHTML = out + hot;
      const chosen = locked || loose || (drag && drag.moved) ? null : svg.querySelector('.wire.chosen');
      cut.hidden = !chosen;
      if (!chosen) return;
      // Above the middle, so that the wire stays free to drag; a wire that goes back has room where it turns.
      const long = chosen.getTotalLength(), at = (part) => chosen.getPointAtLength(long * part), [a, z] = [at(0), at(1)];
      const turn = [0.06, 0.1, 0.14, 0.18, 0.22].map(at).reduce((p, q) => (q.x > p.x ? q : p));
      put(cut, z.x > a.x ? [at(0.5).x, at(0.5).y - 36 / view.k] : [turn.x, turn.y]);
    }

    // ---- hands ----
    const pointers = new Map();
    el.addEventListener('pointerdown', (e) => {
      if (e.button || e.target.closest('.zoom, .cut')) return;
      pointers.set(e.pointerId, [e.clientX, e.clientY]);
      if (pointers.size === 2) {
        letGo();
        const [a, b] = [...pointers.values()];
        pinch = { gap: Math.hypot(a[0] - b[0], a[1] - b[1]), mid: [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2] };
        return;
      }
      const n = e.target.closest('.node'), out = e.target.closest('.out'), link = e.target.closest('.link');
      if (e.target.closest('.grow')) return;  // its click
      drag = { x: e.clientX, y: e.clientY, moved: false, node: n, id: n && n.dataset.id, row: null };
      const row = e.target.closest('.row');
      const act = e.target.closest('.act');
      if (row) drag.row = Number(row.dataset.row);
      if (act) { drag.act = Number(act.dataset.act); drag.what = act; }
      if (link) { drag.id = link.dataset.from; drag.row = Number(link.dataset.row); }
      if (link && !locked) drag.wire = drag.row;
      else if (out && !locked) drag.wire = Number(out.dataset.row);
      else if (act && !locked) drag.lifts = true;
      else if (n && !locked) drag.from = placed(drag.id);
      else drag.pan = [view.x, view.y];
      el.setPointerCapture(e.pointerId);
    });
    el.addEventListener('pointermove', (e) => {
      if (!pointers.has(e.pointerId)) return;
      pointers.set(e.pointerId, [e.clientX, e.clientY]);
      if (pinch && pointers.size === 2) {
        const [a, b] = [...pointers.values()], r = el.getBoundingClientRect();
        const gap = Math.hypot(a[0] - b[0], a[1] - b[1]), mid = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2];
        view.x += mid[0] - pinch.mid[0]; view.y += mid[1] - pinch.mid[1];
        zoom(gap / (pinch.gap || 1), mid[0] - r.left, mid[1] - r.top);
        pinch = { gap, mid };
        return;
      }
      if (!drag) return;
      const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
      if (!drag.moved && Math.hypot(dx, dy) < slip(e)) return;
      drag.moved = true;
      if (drag.wire !== undefined) {
        loose = { id: drag.id, row: drag.wire, at: toWorld(e) };
        const over = under(e);
        for (const n of world.querySelectorAll('.node')) n.classList.toggle('over', n === over);
        wires();
      } else if (drag.lifts) {
        if (!drag.ghost) { drag.ghost = lift(drag.what); drag.what.classList.add('lifted'); }
        carry(drag.ghost, e, on.acts(drag.id)[drag.act]);
      } else if (drag.from) {
        drag.at = [drag.from[0] + dx / view.k, drag.from[1] + dy / view.k];
        put(drag.node, drag.at);
        trash.classList.toggle('over', overTrash(e));
        wires();
      } else { view.x = drag.pan[0] + dx; view.y = drag.pan[1] + dy; apply(); }
    });
    const boxAt = (e) => {
      const hit = document.elementFromPoint(e.clientX, e.clientY), n = hit && hit.closest('.node');
      return n && el.contains(n) ? n : null;
    };
    const under = (e) => { const n = boxAt(e); return n && n.dataset.id !== 'start' ? n : null; };
    // An action in the hand: its picture, and the box it would snap onto.
    function lift(from) {
      const ghost = from.cloneNode(true);
      ghost.classList.add('held-act');
      document.body.append(ghost);
      return ghost;
    }
    const taker = (e, what) => { const n = boxAt(e); return n && on.takes(what, n.dataset.id) ? n : null; };
    function carry(ghost, e, what) {
      ghost.style.left = `${e.clientX - 40}px`; ghost.style.top = `${e.clientY - 14}px`;
      const over = taker(e, what);
      for (const n of world.querySelectorAll('.node')) n.classList.toggle('over', n === over);
      trash.classList.toggle('over', overTrash(e));
    }
    function overTrash(e) {
      const r = trash.getBoundingClientRect();
      return e.clientX >= r.left && e.clientX <= r.right && e.clientY >= r.top && e.clientY <= r.bottom;
    }
    function letGo() {
      trash.classList.remove('over');
      if (drag && drag.at) put(drag.node, drag.from);
      if (drag && drag.ghost) { drag.ghost.remove(); drag.what.classList.remove('lifted'); }
      drag = null; loose = null;
      for (const n of world.querySelectorAll('.over')) n.classList.remove('over');
      wires();
    }
    const release = (e) => {
      if (!pointers.delete(e.pointerId)) return;
      if (pinch) { if (!pointers.size) pinch = null; return; }
      if (!drag) return;
      const d = drag, over = d.wire !== undefined && d.moved ? under(e) : null;
      const to = d.ghost && !overTrash(e) ? taker(e, on.acts(d.id)[d.act]) : null;
      letGo();
      if (e.type === 'pointercancel') return;
      if (d.ghost) {
        if (overTrash(e)) on.removeAct(d.id, d.act); else if (to && to.dataset.id !== d.id) on.moveAct(d.id, d.act, to.dataset.id);
      } else if (d.act !== undefined && !d.moved) on.act(d.id, d.act);
      else if (d.wire !== undefined && d.moved) on.connect(d.id, d.wire, over ? over.dataset.id : null);
      else if (d.at && overTrash(e)) { if (d.id !== 'start') on.remove(d.id, true); }
      else if (d.at) on.move(d.id, Math.round(d.at[0]), Math.round(d.at[1]));
      else if (!d.moved) on.select(d.id, d.wire ?? d.row);
    };
    el.addEventListener('pointerup', release);
    el.addEventListener('pointercancel', release);
    el.addEventListener('wheel', (e) => {
      e.preventDefault();
      const r = el.getBoundingClientRect();
      zoom(Math.exp(-Math.max(-60, Math.min(60, e.deltaY)) / 300), e.clientX - r.left, e.clientY - r.top);
    }, { passive: false });
    el.addEventListener('click', (e) => {
      const z = e.target.closest('[data-zoom]'), grow = e.target.closest('.grow');
      if (z) { if (Number(z.dataset.zoom)) zoom(Number(z.dataset.zoom)); else center(); }
      const edit = e.target.closest('[data-edit]');
      if (edit) on.edit(edit.dataset.edit);
      if (e.target.closest('.cut') && !locked) on.cut(picked, pickedRow);
      if (grow && !locked) on.grow(grow.closest('.node').dataset.id);
    });
    el.addEventListener('keydown', (e) => {
      const n = e.target.closest('.node');
      if (e.target === cut && ['Delete', 'Backspace'].includes(e.key)) { e.preventDefault(); on.cut(picked, pickedRow); return; }
      if (!n || e.target !== n || e.ctrlKey || e.metaKey) return;
      const by = { ArrowUp: [0, -STEP], ArrowDown: [0, STEP], ArrowLeft: [-STEP, 0], ArrowRight: [STEP, 0] }[e.key];
      const id = n.dataset.id;
      if (e.key === 'Enter' || e.key === ' ') on.select(id, null);
      else if (by && !locked) on.move(id, placed(id)[0] + by[0], placed(id)[1] + by[1]);
      else if ((e.key === 'Delete' || e.key === 'Backspace') && !locked && id !== 'start') on.remove(id);
      else return;
      e.preventDefault();
    });

    // ---- the palette ----
    let held = null;
    palette.addEventListener('pointerdown', (e) => {
      const b = e.target.closest('[data-add], [data-do]');
      if (!b || locked || e.button) return;
      held = { b, x: e.clientX, y: e.clientY, ghost: null };
      b.setPointerCapture(e.pointerId);
    });
    palette.addEventListener('pointermove', (e) => {
      if (!held || (!held.ghost && Math.hypot(e.clientX - held.x, e.clientY - held.y) < slip(e))) return;
      if (!held.ghost) {
        held.ghost = held.b.cloneNode(true);
        held.ghost.classList.add('held');
        document.body.append(held.ghost);
      }
      if (held.b.dataset.do) { carry(held.ghost, e, held.b.dataset.do); return; }
      trash.classList.toggle('over', overTrash(e));
      held.ghost.style.left = `${e.clientX - 40}px`; held.ghost.style.top = `${e.clientY - 16}px`;
    });
    let dropped = false;
    const drop = (e) => {
      if (!held) return;
      const { b, ghost } = held;
      held = null;
      if (!ghost) return;  // a press: its click adds
      ghost.remove();
      trash.classList.remove('over');
      const what = b.dataset.do, over = what && e.type !== 'pointercancel' && !overTrash(e) ? taker(e, what) : null;
      for (const n of world.querySelectorAll('.over')) n.classList.remove('over');
      dropped = true; setTimeout(() => { dropped = false; }, 0);
      if (what) { if (over) on.attach(what, over.dataset.id); return; }
      const r = el.getBoundingClientRect();
      if (e.type === 'pointercancel' || overTrash(e) || e.clientX < r.left || e.clientX > r.right || e.clientY < r.top || e.clientY > r.bottom) return;
      const [x, y] = toWorld(e);
      on.add(b.dataset.add, Math.round(x - 40), Math.round(y - 16));
    };
    palette.addEventListener('pointerup', drop);
    palette.addEventListener('pointercancel', drop);
    palette.addEventListener('click', (e) => {
      const b = e.target.closest('[data-add], [data-do]');
      if (!b || locked || dropped) return;
      if (b.dataset.do) on.attach(b.dataset.do, null); else on.add(b.dataset.add, ...room().map(Math.round));
    });

    apply();
    return {
      show, center, reveal, tall,
      can(what) { for (const b of el.querySelectorAll('[data-edit]')) b.disabled = !what[b.dataset.edit]; },
      free(x, y, high) {
        const wide = 204, gap = 24, all = [...world.querySelectorAll('.node')];
        for (let hit = true; hit;) {
          hit = all.find((n) => x < n.offsetLeft + n.offsetWidth + gap && x + wide + gap > n.offsetLeft && y < n.offsetTop + n.offsetHeight + gap && y + high + gap > n.offsetTop);
          if (hit) y = hit.offsetTop + hit.offsetHeight + gap;
        }
        return [x, y];
      },
      bottom(id) { const n = box(id); return n ? n.offsetTop + n.offsetHeight : 0; },
      select(id, row = null, act = null) { picked = id; pickedRow = id === 'start' && act === null ? 0 : row; pickedAct = act; mark(); },
      lock(yes) {
        if (yes === locked) return;
        locked = yes;
        el.classList.toggle('locked', yes); palette.inert = yes;
        letGo();
      },
      run(state) {
        if (JSON.stringify(state) === JSON.stringify(now)) return;
        now = state; mark();
      },
    };
  }

  window.RcnStateGraph = { create };
})();
