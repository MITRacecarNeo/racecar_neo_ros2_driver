/* The Details button of a lab dashboard: shows and hides the data line under
   the title and the Logs section. Served at /ui/details.js by
   scripts/webui.py; linked in <head> without defer, so that a hidden part is
   never painted.

   The page has <button id="details" aria-pressed="false">, .rcn-meta in its
   header and #logs. Hidden parts go on being filled in. The choice is one
   cookie for all dashboards: a cookie is shared by the car's ports,
   localStorage is not. */
(function () {
  'use strict';
  const NAME = 'racecar_details', YEAR_SEC = 31536000;
  const shown = () => document.cookie.split('; ').includes(`${NAME}=1`);

  function apply(on) {
    document.documentElement.classList.toggle('rcn-brief', !on);
    const button = document.getElementById('details');
    if (button) button.setAttribute('aria-pressed', String(on));
  }

  apply(shown());
  document.addEventListener('DOMContentLoaded', () => {
    apply(shown());
    document.getElementById('details').addEventListener('click', () => {
      const on = document.documentElement.classList.contains('rcn-brief');
      document.cookie = `${NAME}=${on ? 1 : 0}; path=/; max-age=${YEAR_SEC}; SameSite=Lax`;
      apply(on);
    });
  });
  // Changed in another tab.
  document.addEventListener('visibilitychange', () => { if (!document.hidden && navigator.cookieEnabled) apply(shown()); });
})();
