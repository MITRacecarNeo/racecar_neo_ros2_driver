"""
Shared by the apps that drive a program (Instructions, Modules).

- Shelf: the program files on the car, the shipped ones and the user's own.
- car_model: the car's speed band and steering table.
- step_rows: drive steps for a page.
"""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path
import re
from typing import Any

from racecar_neo_ros2_driver import car_profile, steering
from racecar_neo_ros2_driver.nav import SpeedMap
from racecar_neo_ros2_driver.nav_bridge_node import DEFAULTS as BAND
from racecar_neo_ros2_driver.nav_bridge_node import speed_map
from racecar_neo_ros2_driver.step_program import Step
import yaml

CONFIG_DIR = Path(__file__).resolve().parents[1] / 'config'
PROGRAM_NAME = re.compile(r'[A-Za-z0-9][A-Za-z0-9 _-]{0,39}')


class Shelf:
    """The programs of one kind: files that end in `suffix`, shipped and in `folder()`."""

    def __init__(self, suffix: str, shipped: Path, folder: Callable[[], Path]) -> None:
        self.suffix = suffix
        self.shipped = shipped
        self.folder = folder

    def files(self) -> dict[str, Path]:
        """Return the stored programs by name; one of the car's own hides a shipped one."""
        found = {}
        for folder in (self.shipped, self.folder()):
            for f in sorted(folder.glob(f'*{self.suffix}')):
                found[f.name.removesuffix(self.suffix)] = f
        return found

    def listed(self) -> list[dict[str, Any]]:
        return [
            {'name': name, 'shipped': f.parent == self.shipped, 'time': f.stat().st_mtime}
            for name, f in sorted(self.files().items(), key=lambda item: item[0].lower())
        ]

    def store(self, name: Any, text: str, replace: bool) -> tuple[int, str]:
        """Store a program; return the HTTP status and the reason for a refusal."""
        if not isinstance(name, str) or not PROGRAM_NAME.fullmatch(name.strip()):
            return (
                400,
                'Use letters, digits, spaces, _ and - in the name, a letter or digit first.',
            )
        name = name.strip()
        if (self.shipped / f'{name}{self.suffix}').exists():
            return 400, 'A program that comes with the car has this name.'
        target = self.folder() / f'{name}{self.suffix}'
        if target.exists() and not replace:
            return 409, 'exists'
        part = target.with_name(f'.{name}.part')
        try:
            part.write_text(text)
            part.replace(target)
        except OSError as e:
            part.unlink(missing_ok=True)
            return 500, f'The car could not save the program: {e.strerror}.'
        return 200, ''

    def delete(self, name: str) -> str:
        """Delete one of the user's programs; return what went wrong."""
        f = self.files().get(name)
        if f is None or f.parent == self.shipped:
            return 'The program is no longer on the car.'
        f.unlink()
        return ''


def car_model() -> tuple[SpeedMap, steering.SteeringTable]:
    """Return the car's speed band and steering table, the stock table until it is calibrated."""
    band = {**BAND, **car_profile.node_params('nav_bridge', 'nav_bridge_node', CONFIG_DIR)}
    throttle = car_profile.node_params('throttle', 'throttle_node', CONFIG_DIR)
    table = steering.load()
    if table is None:
        stock = yaml.safe_load((CONFIG_DIR / 'calibration_stock.yaml').read_text())
        table = steering.from_params(stock['steering']['steering_table'])
    assert table is not None
    return speed_map(band, throttle), table


def step_rows(steps: list[Step], top: float, speeds: SpeedMap) -> list[dict[str, Any]]:
    """Return the steps for a page, with their speed in m/s at the max speed `top`."""
    return [
        {
            'time': s.time,
            'speed': s.speed,
            'angle': s.angle,
            'mps': round(speeds.speed_of(s.speed * top), 2),
            'function': s.function,
            'block': s.block,
        }
        for s in steps
    ]
