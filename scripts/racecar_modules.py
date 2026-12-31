#!/usr/bin/env python3
"""
Run a Modules program from the terminal.

Usage:
    python3 scripts/racecar_modules.py check FILE   look for mistakes, without the car
    python3 scripts/racecar_modules.py run FILE     drive it; Ctrl+C stops

FILE is a .modules.json program, or the name of one in config/modules/. The car
moves only while RB is held, or under the 8080 safety override. A released RB
pauses the program; Enter goes on in the same state. Each change of state is
printed with its time and the transition that caused it.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import select
import signal
import sys
import threading
import time
from typing import Any

from racecar_neo_ros2_driver.module_program import checked, ModuleError, SUFFIX
from racecar_neo_ros2_driver.step_runner import DONE, PAUSED, RUNNING, STOPPED

SHIPPED = Path(__file__).resolve().parents[1] / 'config' / 'modules'
POLL_SEC = 0.05


def read(name: str) -> dict[str, Any]:
    """Return a program file's program, ready to run; ModuleError says what is wrong."""
    path = Path(name)
    if not path.is_file():
        path = SHIPPED / (name.removesuffix(SUFFIX) + SUFFIX)
    try:
        program = json.loads(path.read_text())
    except OSError as e:
        raise ModuleError(f'Cannot read {name}.') from e
    except ValueError as e:
        raise ModuleError('The file is not a Modules program.') from e
    try:
        return checked(program)
    except ModuleError as e:
        if e.state is None:
            raise
        names = {s['id']: s.get('name') or s['id'] for s in program['states']}
        where = f'State {names[e.state]}' + ('' if e.row is None else f', transition {e.row + 1}')
        raise ModuleError(f'{where}: {e}') from e


class Report:
    """Prints what the program does, once per change."""

    def __init__(self, program: dict[str, Any]) -> None:
        self.program = program
        self._told = 0.0  # time of the last switch printed
        self._last = ('', False, False)
        self._warned = ''

    def update(self, shown: dict[str, Any]) -> None:
        import modulekit

        def name(number: str) -> str:
            return modulekit.state_name(self.program, number)

        if shown['warning'] != self._warned:
            self._warned = shown['warning']
            print(f'{shown["time"]:7.2f} s  {self._warned}')
        state, blocked, bouncing = self._last
        self._last = (shown['state'], shown['blocked'], shown['bouncing'])
        for s in shown['switches']:
            if s['at'] > self._told:
                self._told = s['at']
                if bouncing and shown['bouncing']:
                    continue
                why = modulekit.transition_name(self.program, s['from'], s['row'])
                print(f'{s["at"]:7.2f} s  {name(s["from"])} -> {name(s["to"])}  ({why})')
        if shown['state'] == RUNNING and state != RUNNING:
            print(f'{shown["time"]:7.2f} s  Running: {name(shown["running"])}')
        if shown['blocked'] != blocked and shown['state'] == RUNNING:
            print(
                f'{shown["time"]:7.2f} s  {"Safety stop." if shown["blocked"] else "Path clear."}'
            )
        if shown['bouncing'] and not bouncing:
            print(f'{shown["time"]:7.2f} s  The states switch back and forth very fast.')
        if shown['state'] == PAUSED and state != PAUSED:
            print(f'{shown["time"]:7.2f} s  Paused. Press Enter to go on.')


def entered() -> bool:
    """Return True once per line entered in the terminal."""
    if not sys.stdin.isatty() or not select.select([sys.stdin], [], [], 0)[0]:
        return False
    return bool(sys.stdin.readline())


def run(program: dict[str, Any], name: str = '') -> int:
    import modulekit
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    import webui

    # ROS stays up after Ctrl+C or a closed terminal until the stop command is out.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for number in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(number, signal.default_int_handler)
    node = modulekit.ModuleNode()
    spinner = threading.Thread(target=webui.ros_spinner(node), daemon=True)
    spinner.start()
    node.nav.start()
    try:
        problem = node.start(program, name)
        if problem:
            print(problem, file=sys.stderr)
            return 1
        print('Hold RB to start.')
        report = Report(program)
        while True:
            time.sleep(POLL_SEC)
            shown = node.shown()
            report.update(shown)
            if shown['state'] in (DONE, STOPPED):
                break
            if entered() and shown['state'] == PAUSED:
                node.play(program)
                print('Hold RB to go on.')
        if shown['state'] == STOPPED:
            reason = modulekit.PROBLEMS.get(shown['reason'], shown['reason'])
            state = modulekit.state_name(program, shown['running'])
            print(f'Stopped in {state}: {shown["driver"] or reason}', file=sys.stderr)
            return 1
        print(f'Program finished. Loop {shown["rate"]:g} Hz.')
        return 0
    except KeyboardInterrupt:
        print(f'\nStopped. Loop {node.rate():g} Hz.')
        return 0
    finally:
        node.close()
        time.sleep(POLL_SEC)  # the last stop command goes out
        webui.ros_shutdown()
        spinner.join(timeout=2.0)


def main() -> int:
    parser = argparse.ArgumentParser(
        description=str(__doc__), formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument('command', choices=('check', 'run'))
    parser.add_argument('file')
    args = parser.parse_args()
    try:
        program = read(args.file)
    except ModuleError as e:
        print(e, file=sys.stderr)
        return 1
    if args.command == 'check':
        print(f'Ready to run: {len(program["states"])} states.')
        return 0
    return run(program, Path(args.file).name.removesuffix(SUFFIX))


if __name__ == '__main__':
    sys.exit(main())
