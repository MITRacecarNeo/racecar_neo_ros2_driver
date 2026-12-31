(car) => {
  for (let i = setTimeout(() => {}, 0); i > 0; i--) { clearTimeout(i); clearInterval(i); }  // no refresh over the edits
  const text = (id, s) => { const e = document.getElementById(id); if (e) { const i = e.querySelector('svg'); e.textContent = s; if (i) e.prepend(i); e.hidden = false; } };
  text('host', 'RACECAR Neo'); text('net-pill', 'WiFi'); text('batt-time', '2 h left'); text('batt-power', '17 W avg'); text('overall', 'System OK');
  for (const e of document.querySelectorAll('header *')) if (!e.children.length && /\d:\d\d/.test(e.textContent)) e.textContent = '';
  for (const e of document.querySelectorAll('.app')) e.classList.remove('on', 'running', 'open', 'active');
  for (const e of document.querySelectorAll('main *')) if (!e.children.length && /^Updated/.test(e.textContent.trim())) e.remove();
  const i = new Image(); i.id = 'readme-car'; i.src = car; document.querySelector('main').append(i);
}
