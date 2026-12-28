"""
The link log: what the connection to a simulator did, one CSV row a second.

The Sim Link app writes it while a client is connected to rosbridge, so data
that arrives late can be put down to the radio, the connection or the load on
the car. One file per time the link is on, in <data root>/dashboards/simlink/,
newest KEEP kept. Columns are in COLUMNS; an unknown value is empty.

unsent_kb is what rosbridge handed to the kernel and the network has not taken
yet. Data waiting inside rosbridge shows in no column.
"""

from __future__ import annotations

from collections.abc import Callable
import csv
from datetime import datetime, UTC
from pathlib import Path
import re
import subprocess
import time
from typing import Any

from racecar_neo_ros2_driver import data_root, simlink

KEEP = 20
COMMAND_TIMEOUT_SEC = 1.0
NAME = 'link_{:%Y%m%d_%H%M%S}.csv'
COLUMNS = (
    'time_utc', 'clients', 'unsent_kb', 'resent', 'rtt_ms', 'interface', 'sent_kbps',
    'received_kbps', 'signal_dbm', 'tx_mbps', 'rx_mbps', 'tx_failed', 'bridge_cpu', 'cpu',
    'cpu_max',
)  # fmt: skip


def run(argv: list[str]) -> str:
    """Return a command's output, or '' when it is missing, slow or fails."""
    try:
        done = subprocess.run(
            argv, capture_output=True, text=True, timeout=COMMAND_TIMEOUT_SEC, check=False
        )
    except (OSError, subprocess.TimeoutExpired):
        return ''
    return done.stdout if done.returncode == 0 else ''


def sockets(text: str) -> list[dict[str, Any]]:
    """Return the connections in `ss -Htin` output: local address, unsent, resent, rtt."""
    out: list[dict[str, Any]] = []
    for line in text.splitlines():
        cols = line.split()
        if line[:1].isspace() and out:
            resent = re.search(r'\bretrans:\d+/(\d+)', line)
            rtt = re.search(r'\brtt:([\d.]+)', line)
            out[-1]['resent'] = int(resent[1]) if resent else 0
            out[-1]['rtt_ms'] = float(rtt[1]) if rtt else None
        elif len(cols) >= 4 and cols[1].isdigit():
            address = cols[2].rsplit(':', 1)[0].strip('[]').removeprefix('::ffff:')
            out.append(
                {
                    'local': address.partition('%')[0],
                    'peer': cols[3],
                    'unsent': int(cols[1]),
                    'resent': 0,
                    'rtt_ms': None,
                }
            )
    return out


def stations(text: str) -> dict[str, float | None]:
    """Return the weakest station of `iw dev NAME station dump` (the car's own AP has several)."""
    best: dict[str, float | None] = {}
    for block in re.split(r'^Station ', text, flags=re.M)[1:]:
        found = {
            key: re.search(rf'^\s*{label}:\s*(-?[\d.]+)', block, re.M)
            for key, label in (
                ('signal_dbm', 'signal'), ('tx_mbps', 'tx bitrate'),
                ('rx_mbps', 'rx bitrate'), ('tx_failed', 'tx failed'),
            )
        }  # fmt: skip
        row = {key: float(m[1]) if m else None for key, m in found.items()}
        signal, weakest = row['signal_dbm'], best.get('signal_dbm')
        if not best or (signal is not None and (weakest is None or signal < weakest)):
            best = row
    return best


def interface_of(address: str) -> str:
    """Return the network interface holding `address`, or ''."""
    import psutil

    for name, addresses in psutil.net_if_addrs().items():
        if any(a.address.partition('%')[0] == address for a in addresses):
            return name
    return ''


def rise(now: float | None, before: float | None) -> float | None:
    """Return how much a counter rose; one that went back (a new connection) reads 0."""
    return None if now is None or before is None else max(0.0, now - before)


class Sampler:
    """Reads the counters; each call gives one row, rates since the call before."""

    def __init__(self, command: Callable[[list[str]], str] = run) -> None:
        self._command = command
        self._interface = ''
        self._at = 0.0
        self._bytes: tuple[int, int] | None = None
        self._resent: dict[str, int] = {}
        self._failed: float | None = None
        self._bridge: Any = None

    def row(self, pid: int | None, now: float) -> dict[str, Any] | None:
        """Return the row for this moment, or None with no client connected."""
        import psutil

        text = self._command(
            ['ss', '-Htin', 'state', 'established', f'( sport = :{simlink.BRIDGE_PORT} )']
        )
        links = sockets(text)
        if not links:
            self._bytes = None
            return None
        interface = interface_of(links[0]['local'])
        if interface != self._interface:
            self._interface, self._bytes, self._failed = interface, None, None
        rtts = [s['rtt_ms'] for s in links if s['rtt_ms'] is not None]
        resent = {s['peer']: s['resent'] for s in links}
        out: dict[str, Any] = {
            'clients': len(links),
            'unsent_kb': round(sum(s['unsent'] for s in links) / 1000, 1),
            'resent': sum(max(0, n - self._resent.get(peer, 0)) for peer, n in resent.items()),
            'rtt_ms': max(rtts, default=None),
            'interface': interface,
        }
        self._resent = resent
        counters = psutil.net_io_counters(pernic=True).get(interface)
        if counters is not None:
            total = (counters.bytes_sent, counters.bytes_recv)
            if self._bytes is not None and now > self._at:
                for key, new, old in zip(
                    ('sent_kbps', 'received_kbps'), total, self._bytes, strict=True
                ):
                    out[key] = round(max(0, new - old) * 8 / 1000 / (now - self._at))
            self._bytes = total
        self._at = now
        if (Path('/sys/class/net') / interface / 'phy80211').exists() and interface:
            radio = stations(self._command(['/usr/sbin/iw', 'dev', interface, 'station', 'dump']))
            failed = radio.get('tx_failed')
            out |= radio | {'tx_failed': rise(failed, self._failed)}
            self._failed = failed
        cores = psutil.cpu_percent(percpu=True)
        out |= {'cpu': round(sum(cores) / len(cores), 1), 'cpu_max': max(cores)}
        out['bridge_cpu'] = self._bridge_cpu(pid)
        return out

    def _bridge_cpu(self, pid: int | None) -> float | None:
        """Return rosbridge's use of one core, in percent."""
        import psutil

        try:
            if self._bridge is None or self._bridge.pid != pid:
                self._bridge = psutil.Process(pid) if pid else None
            return None if self._bridge is None else self._bridge.cpu_percent()
        except psutil.Error:
            self._bridge = None
            return None


class LinkLog:
    """One CSV per time the link is on, opened when the first client connects."""

    def __init__(
        self,
        sampler: Sampler | None = None,
        folder: Callable[[], Path] = lambda: data_root.data_dir('dashboards') / 'simlink',
    ) -> None:
        self._sampler = sampler or Sampler()
        self._folder = folder
        self._file: Any = None
        self._failed = False

    def tick(self, on: bool, pid: int | None) -> None:
        """Write a row while the link is on; a full or lost drive ends this log, not the link."""
        if not on:
            self.close()
            return
        if self._failed:
            return
        row = self._sampler.row(pid, time.monotonic())
        if row is None:
            return
        stamp = datetime.now(UTC)
        try:
            if self._file is None:
                self._open()
            values = {'time_utc': stamp.strftime('%Y-%m-%dT%H:%M:%S.%f')[:-3] + 'Z', **row}
            csv.DictWriter(self._file, COLUMNS).writerow(values)
            self._file.flush()
        except OSError as exc:
            self.close()
            self._failed = True
            print(f'simlink: link log ended: {exc}', flush=True)

    def _open(self) -> None:
        folder = self._folder()
        folder.mkdir(parents=True, exist_ok=True)
        for old in sorted(folder.glob('link_*.csv'))[: -(KEEP - 1)]:
            old.unlink(missing_ok=True)
        path = folder / NAME.format(datetime.now())
        self._file = path.open('a', newline='')
        if not self._file.tell():
            csv.writer(self._file).writerow(COLUMNS)
        print(f'simlink: link log {path}', flush=True)

    def close(self) -> None:
        self._failed = False
        if self._file is not None:
            try:
                self._file.close()
            except OSError:
                pass
            self._file = None
