"""The link log: parsing ss and iw, the rows, and the files."""

import csv

from conftest import load_script
import pytest

load_script('webui')
log = load_script('link_log')

SS = (
    '0      5000   [::ffff:192.168.4.1]:9090  [::ffff:192.168.4.89]:61338\n'
    '\t cubic wscale:8,14 rto:204 rtt:3.812/1.9 ato:40 mss:1448 retrans:1/7 notsent:2000\n'
    '0      0      127.0.0.1:9090      127.0.0.1:5000\n'
    '\t cubic rto:201 rtt:0.05/0.01\n'
)
IW = (
    'Station aa:bb:cc:dd:ee:01 (on wlan1)\n\tsignal:  \t-43 [-43] dBm\n'
    '\ttx bitrate:\t72.2 MBit/s\n\trx bitrate:\t65.0 MBit/s\n\ttx failed:\t601\n'
    'Station aa:bb:cc:dd:ee:02 (on wlan1)\n\tsignal:  \t-71 dBm\n'
    '\ttx bitrate:\t6.5 MBit/s\n\ttx failed:\t9\n'
)


def test_reads_the_connections():
    first, second = log.sockets(SS)
    assert first['local'] == '192.168.4.1' and first['unsent'] == 5000
    assert first['resent'] == 7 and first['rtt_ms'] == 3.812
    assert second['resent'] == 0 and second['rtt_ms'] == 0.05
    assert log.sockets('') == []


def test_reads_the_weakest_station():
    found = log.stations(IW)
    assert found == {'signal_dbm': -71.0, 'tx_mbps': 6.5, 'rx_mbps': None, 'tx_failed': 9.0}
    assert log.stations('') == {}


def test_a_missing_or_failing_command_reads_empty():
    assert log.run(['/no/such/program']) == ''
    assert log.run(['false']) == ''


def test_a_row_counts_since_the_one_before(monkeypatch):
    text = {'ss': SS}
    monkeypatch.setattr(log, 'interface_of', lambda address: 'nic0')
    sampler = log.Sampler(lambda argv: text[argv[0]])
    first = sampler.row(None, 1.0)
    assert first['clients'] == 2 and first['unsent_kb'] == 5.0 and first['rtt_ms'] == 3.812
    text['ss'] = SS.replace('1/7', '1/10')
    assert sampler.row(None, 2.0)['resent'] == 3
    text['ss'] = SS.replace('1/7', '0/2')  # a new connection counts from its start
    assert sampler.row(None, 3.0)['resent'] == 0
    assert set(first) <= set(log.COLUMNS)
    text['ss'] = ''
    assert sampler.row(None, 4.0) is None


class Rows:
    def __init__(self):
        self.next = {'clients': 1, 'rtt_ms': None}

    def row(self, pid, now):
        return self.next


@pytest.fixture
def folder(tmp_path):
    return tmp_path / 'simlink'


def test_writes_while_a_client_is_connected(folder):
    rows = Rows()
    out = log.LinkLog(rows, lambda: folder)
    rows.next = None
    out.tick(True, 1)
    assert not folder.exists()  # no client yet, no file
    rows.next = {'clients': 1, 'rtt_ms': None}
    out.tick(True, 1)
    out.tick(True, 1)
    out.tick(False, None)
    (path,) = folder.glob('*.csv')
    read = list(csv.DictReader(path.open()))
    assert len(read) == 2 and read[0]['clients'] == '1' and read[0]['rtt_ms'] == ''
    assert read[0]['time_utc'].endswith('Z')


def test_keeps_the_newest_files_and_nothing_else_goes(folder):
    folder.mkdir()
    for n in range(25):
        (folder / f'link_20260101_0000{n:02d}.csv').touch()
    (folder / 'notes.csv').touch()
    out = log.LinkLog(Rows(), lambda: folder)
    out.tick(True, 1)
    out.close()
    names = sorted(p.name for p in folder.glob('link_*.csv'))
    assert len(names) == log.KEEP and names[0] == 'link_20260101_000006.csv'
    assert (folder / 'notes.csv').exists()


def test_a_lost_drive_ends_the_log_until_the_link_is_switched(folder, capsys):
    folder.write_text('a file where the folder goes')
    out = log.LinkLog(Rows(), lambda: folder)
    out.tick(True, 1)
    out.tick(True, 1)
    assert capsys.readouterr().out.count('link log ended') == 1
    folder.unlink()
    out.tick(False, None)
    out.tick(True, 1)
    out.close()
    assert list(folder.glob('*.csv'))
