#!/usr/bin/env python3
"""
Write the README graphics (docs/img/*.webp) from the pages in this folder.

    python3 docs/img/src/export.py [overview] [hardware] [quickstart] [apps] [profile]

Without names it writes all of them. Needs Pillow, playwright with WebKit, and the car
model (racecar setup model). `overview` photographs the home page of
the car it runs on, with the network name, battery and clock replaced.
"""

from __future__ import annotations

import io
import mimetypes
from pathlib import Path
import sys
import tempfile
from typing import Any

from PIL import Image
from playwright.sync_api import sync_playwright

SRC = Path(__file__).resolve().parent
OUT = SRC.parent
ROOT = OUT.parent.parent
SITE = 'http://pics.localhost/'
HOME = 'http://127.0.0.1:8080/'
PROFILE = 'http://127.0.0.1:8088/'
VIEWS: dict[str, dict[str, Any]] = {
    'car': {'w': 900, 'h': 780, 'eye': [1.0, 0.62, 1.0], 'zoom': 1.62},
    'car_open': {
        'w': 760, 'h': 1300, 'eye': [1.5, 0.75, 1.2], 'zoom': 1.12,
        'lift': {'deck_top': 0.26, 'deck_bottom': -0.2},
    },
}  # fmt: skip
MODEL = Path('/mnt/nvme/data/models/car/racecar_neo_v2_high.glb')  # racecar setup model
GROUPS = ('core', 'tools', 'dashboards', 'autonomy')
PROFILE_EDIT = """() => {
  for (let i = setTimeout(() => {}, 0); i > 0; i--) { clearTimeout(i); clearInterval(i); }
  document.getElementById('title').textContent = 'racecar-neo-1';
  const shown = { Hostname: 'racecar-neo-1', 'Car number': '1', 'Access point': 'racecar-neo-1' };
  for (const row of document.querySelectorAll('#facts tr')) {
    const [name, value] = row.cells;
    if (['Nickname', 'Driver', 'Firmware'].includes(name.textContent)) row.remove();
    else if (shown[name.textContent]) value.textContent = shown[name.textContent];
  }
  for (const e of document.querySelectorAll('footer, .rcn-footer')) e.remove();
}"""


def answer(shots: Path, route: Any) -> None:
    """Serve this folder, the web app's files, the car model and the pictures made so far."""
    name = route.request.url.removeprefix(SITE).split('?')[0]
    if name == 'model':
        path = MODEL
    elif name.startswith('ui/'):
        path = ROOT / 'scripts' / 'web' / name[3:]
    elif name.startswith('shots/'):
        path = shots / name[6:]
    else:
        path = SRC / name
    if not path.is_file():
        print(f'missing: {name}')
        route.fulfill(status=404)
        return
    kind = 'text/javascript' if path.suffix == '.js' else mimetypes.guess_type(path)[0]
    route.fulfill(body=path.read_bytes(), content_type=kind or 'application/octet-stream')


def save(target: Any, name: str, **options: Any) -> None:
    """Photograph a page or an element into docs/img, small enough for a README."""
    picture = Image.open(io.BytesIO(target.screenshot(**options)))
    picture.save(OUT / f'{name}.webp', quality=88, method=6)


def main() -> int:
    wanted = set(sys.argv[1:]) or {'overview', 'hardware', 'quickstart', 'apps', 'profile'}
    with sync_playwright() as p, tempfile.TemporaryDirectory() as tmp:
        shots = SRC / 'shots' if (SRC / 'shots').is_dir() else Path(tmp)
        browser = p.webkit.launch()
        page = browser.new_page(viewport={'width': 1200, 'height': 1400}, device_scale_factor=2)
        page.route(f'{SITE}**', lambda route: answer(shots, route))
        if wanted & {'overview', 'hardware'}:
            page.goto(f'{SITE}car.html')
            page.wait_for_function('window.ready')
            for name, view in VIEWS.items():
                page.evaluate('(v) => draw(v)', view)
                page.locator('canvas').screenshot(path=shots / f'{name}.png', omit_background=True)
        pages: list[tuple[str, str]] = [
            (n, f'{n}.html') for n in ('hardware', 'quickstart') if n in wanted
        ]
        if 'apps' in wanted:
            pages += [(f'apps-{g}', f'apps.html?group={g}') for g in GROUPS]
        for name, url in pages:
            page.goto(SITE + url)
            page.evaluate('document.fonts.ready')
            page.wait_for_timeout(300)
            save(page.locator('#art'), name, omit_background=True)
        if 'overview' in wanted:
            home = browser.new_page(viewport={'width': 1330, 'height': 850}, device_scale_factor=2)
            # Only looks: nothing but reading requests reach the car.
            home.route(
                f'{HOME}**',
                lambda r: r.continue_() if r.request.method == 'GET' else r.abort(),
            )
            home.route(f'{SITE}**', lambda route: answer(shots, route))
            home.goto(HOME, wait_until='domcontentloaded')
            home.wait_for_timeout(2500)
            networks = [s for s in [home.inner_text('#net-pill').strip()] if s]
            home.add_style_tag(path=SRC / 'home.css')
            home.evaluate((SRC / 'home.js').read_text(), f'{SITE}shots/car.png')
            home.wait_for_timeout(700)
            shown = home.inner_text('body')
            if any(ssid in shown for ssid in networks):
                raise SystemExit('The home page still shows the network name.')
            save(home, 'overview', full_page=True)
        if 'profile' in wanted:
            car = browser.new_page(viewport={'width': 1280, 'height': 800}, device_scale_factor=2)
            car.route(
                f'{PROFILE}**',
                lambda r: r.continue_() if r.request.method == 'GET' else r.abort(),
            )
            car.goto(PROFILE, wait_until='domcontentloaded')
            car.wait_for_function("!document.getElementById('loading')", timeout=30000)
            car.evaluate(PROFILE_EDIT)
            car.wait_for_timeout(1500)
            save(car, 'app-profile')
        browser.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
