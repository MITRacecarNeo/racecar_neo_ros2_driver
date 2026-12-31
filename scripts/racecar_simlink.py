#!/usr/bin/env python3
"""
racecar simlink: connect a simulator to the car.

Usage:
    racecar simlink on       let simulators connect
    racecar simlink off      disconnect them and close the link
    racecar simlink status   whether the link is on, and how many are connected

A connected simulator reads the car's topics, downloads recordings and maps,
and can start, save and stop a map or a recording. It cannot drive the car.
The link is off after a reboot and whenever the Sim Link app is closed.
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import time

from racecar_neo_ros2_driver import apps, simlink, units

APP_WAIT_SEC = 15.0
SWITCH_TIMEOUT_SEC = 40.0


def line(state: dict[str, object]) -> str:
    if not state.get('on'):
        return 'off'
    count = state.get('clients')
    return f'on, {count} simulator{"" if count == 1 else "s"} connected'


def start_app() -> bool:
    """Start the Sim Link app when it is not running; return whether it answers."""
    if simlink.app_request() is not None:
        return True
    unit = units.service(apps.app('simlink')['unit'])
    if subprocess.run([*units.systemctl_argv(), 'start', unit], check=False).returncode != 0:
        return False
    deadline = time.monotonic() + APP_WAIT_SEC
    while time.monotonic() < deadline:
        if simlink.app_request() is not None:
            return True
        time.sleep(0.3)
    return False


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog='racecar simlink',
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument('action', nargs='?', default='status', choices=('on', 'off', 'status'))
    action = parser.parse_args(argv).action

    if action == 'on' and not start_app():
        print('Could not start Sim Link', file=sys.stderr)
        return 1
    if action == 'status':
        state = simlink.app_request()
    else:
        state = simlink.app_request(on=action == 'on', timeout=SWITCH_TIMEOUT_SEC)
    if state is None:
        # The app closes the link when it stops, so no app means off.
        if action == 'on':
            print('Sim Link did not answer', file=sys.stderr)
            return 1
        state = {'on': False}
    if state.get('message'):
        print(state['message'], file=sys.stderr)
    print(f'Sim Link: {line(state)}')
    return 0 if action == 'status' or bool(state.get('on')) == (action == 'on') else 1


if __name__ == '__main__':
    sys.exit(main())
