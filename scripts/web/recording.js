/* Recording banner for every page. Served at /ui/recording.js.

   Asks the home page on 8080 each second whether a bag is being recorded
   (`racecar log`, Data Capture, a Planner mission, a calibration run) and
   shows a banner with the elapsed time while one is. It sits under the
   stall banner; a tap opens Data Capture. */
(function () {
  'use strict';
  const PERIOD_MS = 1000;
  const url = RcnRoute.app('home', 'api/recording');
  let capture = null;
  try { capture = RcnRoute.app('capture', ''); } catch (err) { capture = null; }
  let rec = null;
  let since = null;
  let banner = null;

  function clock(sec) {
    const s = Math.max(0, Math.floor(sec));
    const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60), r = s % 60;
    const two = (n) => String(n).padStart(2, '0');
    return h ? `${h}:${two(m)}:${two(r)}` : `${m}:${two(r)}`;
  }

  function build() {
    banner = document.createElement(capture ? 'a' : 'div');
    banner.className = 'rcn-override';
    banner.id = 'recording-banner';
    banner.setAttribute('role', 'status');
    banner.hidden = true;
    if (capture) {
      banner.href = capture;
      banner.title = 'Open Data Capture';
      banner.style.textDecoration = 'none';
    }
    banner.innerHTML = '<svg class="rcn-icon"><use href="ui/icons.svg?v={{asset}}#record"/></svg><span></span>';
    const stall = document.getElementById('stall-banner');
    const main = document.querySelector('main');
    if (stall) stall.after(banner);
    else if (main) main.prepend(banner);
    else document.body.prepend(banner);
  }

  function render() {
    banner.hidden = !rec;
    if (!rec) return;
    const time = since === null ? '' : ` ${clock((performance.now() - since) / 1000)}`;
    banner.querySelector('span').textContent = `Recording${time}`;
  }

  async function poll() {
    try {
      rec = (await (await fetch(url)).json()).recording || null;
    } catch (err) {
      // 8080 unreachable: nothing to show.
      rec = null;
    }
    if (rec && typeof rec.elapsed_sec === 'number') {
      const at = performance.now() - rec.elapsed_sec * 1000;
      if (since === null || Math.abs(at - since) > 1500) since = at;
    } else since = null;
    render();
  }

  build();
  poll();
  setInterval(poll, PERIOD_MS);
  setInterval(render, 500);
})();
