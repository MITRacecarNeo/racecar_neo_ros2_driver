/* The drive steps still to run, one arrow shape per step. Served at
   /ui/step_queue.js by scripts/webui.py; needs /ui/ui.js and an empty list
   with the class rcn-steps.

   RcnSteps.draw(list, { steps, first, running, left, none })
     steps     [{time, speed, angle, mps, function}]; first: the one to begin with
     running   whether `first` is being run, with `left` seconds to go
     none      the text for an empty list */
(function () {
  'use strict';
  const { esc } = RcnUi;
  const FN_COLORS = ['#4de1e8', '#ff6fcf', '#3ddc84', '#b79cff', '#7fb2ff'];
  // One arrow for a step: it points where the car goes, and is as long as the speed is high.
  const arrow = (s) => {
    const turn = s.speed < 0 ? 180 - s.angle * 60 : s.angle * 60, top = 17 - 14 * Math.max(0.35, Math.abs(s.speed));
    const text = `speed ${s.speed}, angle ${s.angle}`;
    return `<svg viewBox="0 0 34 34" role="img" aria-label="${text}" fill="none" stroke="currentColor" stroke-width="2.6" stroke-linecap="round" stroke-linejoin="round"><circle cx="17" cy="17" r="15.5" stroke="var(--rcn-steel)" stroke-width="1.5"/>${s.speed === 0
      ? '<path d="M13.5 12v10M20.5 12v10"/>'
      : `<g transform="rotate(${turn} 17 17)"><path d="M17 ${34 - top}V${top}M12.5 ${top + 4.5}l4.5-4.5 4.5 4.5"/></g>`}</svg>`;
  };
  const seconds = (t) => `${Number(t.toFixed(2))}s`;

  function draw(list, { steps, first = 0, running = false, left = null, none = 'Empty' }) {
    const names = [...new Set(steps.map((s) => s.function).filter(Boolean))];
    const html = steps.slice(first).map((s, i) => {
      const now = i === 0 && running;
      const color = s.function ? ` style="--fn: ${FN_COLORS[names.indexOf(s.function) % FN_COLORS.length]}"` : '';
      return `<li${now ? ' class="now" aria-current="step"' : ''}${color} title="${s.function ? `${esc(s.function)}: ` : ''}speed ${s.speed} (${s.mps} m/s), angle ${s.angle}"><div class="face">${now ? '<i></i>' : ''}${arrow(s)}<div><div>Step ${first + i + 1}</div><div class="about">${s.function ? `<span class="fn">${esc(s.function)}</span>` : ''}<span class="time">${now ? '' : seconds(s.time)}</span></div></div></div></li>`;
    }).join('') || `<li class="none">${none}</li>`;
    if (list.stepHtml !== html) { list.innerHTML = html; list.stepHtml = html; }
    if (!running || first >= steps.length) return;
    const now = list.firstElementChild, { time } = steps[first];
    now.querySelector('.time').textContent = `${(left === null ? time : left).toFixed(1)}s`;
    now.querySelector('i').style.width = `${100 * (1 - Math.min(1, (left || 0) / time))}%`;
  }

  window.RcnSteps = { draw };
})();
