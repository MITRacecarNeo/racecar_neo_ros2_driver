/* Closed-app screen for the lab dashboards. Served at /ui/lost.js.

   Every 2 s the page asks its own server for a small shared file. Two misses
   in a row (the app was stopped, for example by opening another driving app)
   cover the page with a screen that links back to the apps page on 8080. If
   the server answers again, the page reloads, or with <html data-keep> only
   the screen goes, so what was typed stays. On a page that always runs,
   <html data-always>, a "No contact" bar under the header takes its place. */
(function () {
  'use strict';
  const PERIOD_MS = 2000;
  const MISSES = 2;
  const page = document.documentElement.dataset;
  const name = page.app || 'This app', always = 'always' in page;
  let misses = 0, shown = false;

  function show() {
    if (shown) return;
    shown = true;
    if (always) {
      const bar = document.createElement('div');
      bar.id = 'rcn-lost-bar';
      bar.className = 'rcn-contact';
      bar.setAttribute('role', 'alert');
      bar.textContent = 'No contact';
      document.querySelector('.rcn-header').after(bar);
      return;
    }
    const back = RcnRoute.app('home');
    const el = document.createElement('div');
    el.id = 'rcn-lost';
    el.innerHTML = `<div class="box">
      <img class="rcn-mark" src="ui/brand/mark.png" alt="RACECAR Neo">
      <h2></h2>
      <a class="rcn-btn primary" href="${back}">Back to apps</a></div>`;
    el.querySelector('h2').textContent = `${name} closed`;
    document.body.append(el);
  }

  function hide() {
    shown = false;
    for (const id of ['rcn-lost', 'rcn-lost-bar']) document.getElementById(id)?.remove();
  }

  async function check() {
    try {
      await fetch(`ui/brand/app-icon-32.png?t=${Date.now()}`, { cache: 'no-store' });
      if (shown && !always && !('keep' in page)) { location.reload(); return; }
      if (shown) hide();
      misses = 0;
    } catch (err) {
      if (++misses >= MISSES) show();
    }
  }
  setInterval(check, PERIOD_MS);
})();
