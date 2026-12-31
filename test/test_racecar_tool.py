"""Tests for scripts/racecar-tool.sh (the `racecar` shell function)."""

import os
from pathlib import Path
import re
import subprocess

import pytest

TOOL = Path(__file__).parent.parent / 'scripts' / 'racecar-tool.sh'


def _run(*args):
    """Source the tool in a non-interactive bash and invoke `racecar <args>`."""
    script = f'set +u; source "{TOOL}"; racecar {" ".join(args)}'
    return subprocess.run(
        ['bash', '-c', script],
        capture_output=True,
        text=True,
        timeout=15,
    )


def test_tool_file_exists():
    assert TOOL.is_file()


def test_bash_syntax_clean():
    result = subprocess.run(
        ['bash', '-n', str(TOOL)],
        capture_output=True,
        text=True,
        timeout=5,
    )
    assert result.returncode == 0, f'bash -n failed:\n{result.stderr}'


def test_sourcing_defines_racecar_function():
    script = f'source "{TOOL}" && type -t racecar'
    result = subprocess.run(
        ['bash', '-c', script],
        capture_output=True,
        text=True,
        timeout=5,
    )
    assert result.returncode == 0
    assert result.stdout.strip() == 'function'


@pytest.mark.parametrize('args', [[], ['help'], ['--help'], ['-h']])
def test_help_renders(args):
    result = _run(*args)
    assert result.returncode == 0
    assert 'racecar' in result.stdout
    assert 'Commands' in result.stdout
    expected = (
        'build',
        'test',
        'source',
        'cd',
        'teleop',
        'launch',
        'lint',
        'udev',
        'watchdog',
        'service',
        'setup',
        'library',
        'cleanup',
        'status',
        'eth',
        'wifi',
        'desktop',
    )
    for sub in expected:
        assert sub in result.stdout, f'help missing "{sub}"'


def test_unknown_command_errors():
    result = _run('bogus_subcommand')
    assert result.returncode == 2
    assert 'unknown command' in result.stderr


def test_launch_without_name_errors():
    result = _run('launch')
    assert result.returncode == 2
    assert 'usage:' in result.stderr


def test_clear_is_gone():
    # The Pi-SPI dot-matrix path is gone; the display is Teensy-driven.
    result = _run('clear', '--dmatrix')
    assert result.returncode == 2
    assert 'unknown command' in result.stderr
    assert 'clear_dotmatrix' not in TOOL.read_text()


class TestBuild:
    """`racecar build` clears dangling symlinks left by deleted sources."""

    def _build(self, tmp_path):
        ws = tmp_path / 'ros2_ws'
        pkg = 'racecar_neo_ros2_driver'
        build = ws / 'build' / pkg / 'scripts'
        install = ws / 'install' / pkg / 'lib' / pkg
        other = ws / 'build' / 'sllidar_ros2'
        for d in (build, install, other):
            d.mkdir(parents=True)
        (ws / 'install' / 'setup.bash').write_text('')
        live = tmp_path / 'live.py'
        live.write_text('')
        links = {
            'stale_build': build / 'clear_dotmatrix.py',
            'stale_install': install / 'clear_dotmatrix.py',
            'live': build / 'live.py',
            'other_pkg': other / 'gone.py',
        }
        for name, link in links.items():
            link.symlink_to(live if name == 'live' else tmp_path / 'deleted.py')
        bin_dir = tmp_path / 'bin'
        bin_dir.mkdir()
        colcon = bin_dir / 'colcon'
        colcon.write_text(
            '#!/bin/bash\n'
            f'find "{ws}/build/{pkg}" "{ws}/install/{pkg}" -xtype l > "{tmp_path}/seen"\n'
        )
        colcon.chmod(0o755)
        env = dict(os.environ)
        env.update({'HOME': str(tmp_path), 'PATH': f'{bin_dir}:{env["PATH"]}'})
        result = subprocess.run(
            ['bash', '-c', f'set +u; source "{TOOL}"; racecar build'],
            capture_output=True,
            text=True,
            timeout=15,
            env=env,
        )
        return result, links, (tmp_path / 'seen')

    def test_dangling_links_removed_before_colcon(self, tmp_path):
        result, links, seen = self._build(tmp_path)
        assert result.returncode == 0, result.stderr
        assert not links['stale_build'].is_symlink()
        assert not links['stale_install'].is_symlink()
        assert seen.read_text() == '', 'colcon ran with dangling links still present'

    def test_each_removal_is_printed(self, tmp_path):
        result, links, _ = self._build(tmp_path)
        assert f'removed dangling symlink: {links["stale_build"]}' in result.stdout
        assert f'removed dangling symlink: {links["stale_install"]}' in result.stdout

    def test_live_links_and_other_packages_are_kept(self, tmp_path):
        _, links, _ = self._build(tmp_path)
        assert links['live'].is_symlink()
        assert links['other_pkg'].is_symlink()


def test_cd_changes_pwd_to_package_root():
    # `cd` runs in the caller's shell, not a subshell.
    script = f'set +u; source "{TOOL}"; ' 'racecar cd && pwd'
    result = subprocess.run(
        ['bash', '-c', script],
        capture_output=True,
        text=True,
        timeout=5,
    )
    assert result.returncode == 0
    assert result.stdout.strip().endswith('racecar_neo_ros2_driver')


def test_status_dispatches_to_the_diagnostic():
    # Exit is 0 or 1 depending on the car's health; assert the dispatch only.
    result = _run('status', '--quick', '--section', 'devices')
    assert result.returncode in (0, 1), result.stderr
    assert 'DEVICES' in result.stdout
    assert 'skipped' in result.stdout


def test_status_forwards_flags():
    result = _run('status', '--section', 'nonsense')
    assert result.returncode == 2
    assert 'unknown section' in result.stderr


def test_health_dispatches_to_its_script(tmp_path, monkeypatch):
    stub = tmp_path / 'health.py'
    stub.write_text('import sys; print("health", *sys.argv[1:])\n')
    monkeypatch.setenv('RACECAR_HEALTH_SCRIPT', str(stub))
    result = _run('health', 'power', '--seconds', '5')
    assert result.returncode == 0, result.stderr
    assert result.stdout.strip() == 'health power --seconds 5'


def test_health_in_help_and_completion():
    text = TOOL.read_text()
    assert 'health [step]' in text
    assert 'COMPREPLY=( $(compgen -W "all power link nvme shake poke --seconds --help"' in text


def test_simlink_dispatches_to_its_script(tmp_path, monkeypatch):
    stub = tmp_path / 'simlink.py'
    stub.write_text('import sys; print("simlink", *sys.argv[1:])\n')
    monkeypatch.setenv('RACECAR_SIMLINK_SCRIPT', str(stub))
    assert _run('simlink', 'on').stdout.strip() == 'simlink on'
    text = TOOL.read_text()
    assert 'simlink <action>' in text
    assert 'COMPREPLY=( $(compgen -W "on off status --help"' in text


class TestService:
    def test_default_action_is_status(self):
        result = _run('service')
        assert result.returncode == 0
        assert 'racecar-teleop' in result.stdout

    def test_help_action(self):
        result = _run('service', 'help')
        assert result.returncode == 0
        for action in ('install', 'start', 'stop', 'status', 'logs'):
            assert action in result.stdout

    def test_status_lists_core_and_dashboards(self):
        result = _run('service', 'status')
        assert result.returncode == 0
        assert 'core:' in result.stdout
        assert 'dashboards:' in result.stdout
        for unit in (
            'racecar-teleop',
            'racecar-watchdog',
            'racecar-dashboard',
            'racecar-jupyter',
            'racecar-mapview',
            'racecar-autonomy',
            'racecar-webteleop',
            'racecar-linefollow',
            'racecar-wallfollow',
            'racecar-markerfollow',
            'racecar-carfollow',
            'racecar-instructionfollow',
            'racecar-modules',
            'racecar-camlabel',
            'racecar-terminal',
            'racecar-battery-guard',
        ):
            assert unit in result.stdout, f'status missing {unit}'

    def test_help_lists_the_dashboards(self):
        result = _run('service', 'help')
        assert result.returncode == 0
        assert 'update' not in result.stdout
        for name, port in (
            ('webteleop', '8081'),
            ('linefollow', '8082'),
            ('wallfollow', '8083'),
            ('markerfollow', '8096'),
            ('carfollow', '8094'),
            ('instructionfollow', '8095'),
            ('modules', '8097'),
            ('camlabel', '8085'),
        ):
            assert f'{name}({port})' in result.stdout

    def test_help_lists_core_ports_and_autonomy(self):
        result = _run('service', 'help')
        for name, port in (('dashboard', '8080'), ('jupyter', '8888'), ('mapview', '8084')):
            assert f'{name}({port})' in result.stdout
        assert 'racecar map' in result.stdout

    def test_help_states_the_one_at_a_time_rule(self):
        result = _run('service', 'help')
        assert 'only one runs at a time' in result.stdout

    def test_bare_enable_covers_core_units_only(self):
        # Enabling every dashboard would put three /drive publishers on the
        # mux at boot, so the bare form must not reach them.
        block = TOOL.read_text().split('enable|disable)')[1].split(';;')[0]
        assert 'core_units' in block
        assert 'dash_units' not in block

    def test_starting_a_drive_dashboard_stops_the_others(self):
        block = TOOL.read_text().split('                start)')[1].split(';;')[0]
        assert 'dash_units' in block
        assert 'echo "  stopping $u"' in block

    def test_unit_lists_come_from_the_app_registry(self):
        # One list, config/apps.yaml, serves the status view and the
        # one-at-a-time rule; test/test_apps.py checks what it holds.
        text = TOOL.read_text()
        assert '"$apps_py" list --where exclusive=true --fields unit' in text
        assert '--where exclusive=false --fields unit' in text
        assert 'local -a dash_units=(' not in text
        assert 'drive_units' not in text

    def test_no_retired_dashboard_is_named_anywhere(self):
        text = TOOL.read_text()
        for gone in ('pursuit', 'smartfollow', 'eps'):
            assert not re.search(rf'\b{gone}\b', text), f'{gone} is no longer shipped'

    def test_top_level_help_lists_three_dashboards(self):
        out = _run('help').stdout
        assert 'Dashboards: webteleop, linefollow, wallfollow, carfollow,' in out
        assert '                        markerfollow, instructionfollow, modules, camlabel' in out
        assert "install the lab dashboards' units" in out
        assert 'seven' not in out

    def test_top_level_help_names_the_orchestrator(self):
        out = _run('help').stdout
        assert 'all          setup_all.sh;' in out
        assert '-phase orchestrator' not in out

    def test_rejects_unknown_action(self):
        result = _run('service', 'flambé')
        assert result.returncode == 2
        assert 'unknown action' in result.stderr


class TestSetup:
    """`racecar setup` dispatches to setup_all.sh / setup_networking.sh."""

    def test_no_phase_errors(self):
        result = _run('setup')
        assert result.returncode == 2
        assert 'phases:' in result.stderr

    def test_unknown_phase_errors(self):
        result = _run('setup', 'whatever')
        assert result.returncode == 2
        assert 'unknown phase' in result.stderr

    def test_services_is_a_phase(self):
        assert 'services' in _run('setup').stderr
        text = TOOL.read_text()
        assert 'bash "$pkg_dir/scripts/setup_services.sh" "$@"' in text
        assert (
            'compgen -W "all car services networking realsense model dashboards browser web"'
            in text
        )

    def test_networking_help(self):
        result = _run('setup', 'networking', '--help')
        assert result.returncode == 0
        for flag in (
            '--ssid',
            '--psk',
            '--channel',
            '--ap-addr',
            '--ap-iface',
            '--eth-static',
            '--show',
            '--reset',
        ):
            assert flag in result.stdout

    def test_networking_unknown_flag_errors(self):
        result = _run('setup', 'networking', '--bogus')
        assert result.returncode == 2
        assert 'unknown flag' in result.stderr

    def test_realsense_listed_as_phase(self):
        # Unknown-phase error and no-phase usage should both advertise realsense.
        assert 'realsense' in _run('setup').stderr
        assert 'realsense' in _run('setup', 'nope').stderr

    def test_realsense_help_dispatches_to_flash_script(self):
        # --help hits the flash script's own usage (no hardware needed) and
        # lists its flags. Confirms `racecar setup realsense` wires through.
        result = _run('setup', 'realsense', '--help')
        assert result.returncode == 0
        for flag in ('--check', '--force', '--version', '--serial', '--fw-dir'):
            assert flag in result.stdout

    def test_networking_show_with_no_persisted_file(self, tmp_path, monkeypatch):
        # --show with no $HOME/.config/racecar/networking.env should report
        # "No saved networking overrides" and not invoke the script.
        monkeypatch.setenv('HOME', str(tmp_path))
        result = subprocess.run(
            ['bash', '-c', f'set +u; source "{TOOL}"; racecar setup networking --show'],
            capture_output=True,
            text=True,
            timeout=5,
        )
        assert result.returncode == 0
        assert 'No saved networking overrides. Defaults apply.' in result.stdout

    def test_networking_reset_removes_persisted_file(self, tmp_path, monkeypatch):
        # Stub the (destructive, sudo-using) networking script so the test only
        # exercises the tool's file-clear + dispatch, never the real teardown.
        monkeypatch.setenv('HOME', str(tmp_path))
        monkeypatch.setenv('RACECAR_NETWORKING_SCRIPT', '/dev/null')
        cfg_dir = tmp_path / '.config' / 'racecar'
        cfg_dir.mkdir(parents=True)
        cfg_file = cfg_dir / 'networking.env'
        cfg_file.write_text('RACECAR_AP_SSID="dummy"\n')
        result = subprocess.run(
            ['bash', '-c', f'set +u; source "{TOOL}"; racecar setup networking --reset'],
            capture_output=True,
            text=True,
            timeout=10,
        )
        assert result.returncode == 0
        assert not cfg_file.exists()
        assert 'Cleared' in result.stdout

    def test_networking_reset_disables_ap(self, tmp_path, monkeypatch):
        # --reset must invoke the networking script in reset mode
        # (RACECAR_AP_RESET=1) so it tears down the wlan1 AP.
        monkeypatch.setenv('HOME', str(tmp_path))
        marker = tmp_path / 'reset_marker'
        stub = tmp_path / 'stub.sh'
        stub.write_text(f'#!/bin/bash\necho "reset=${{RACECAR_AP_RESET:-0}}" > "{marker}"\n')
        monkeypatch.setenv('RACECAR_NETWORKING_SCRIPT', str(stub))
        result = subprocess.run(
            ['bash', '-c', f'set +u; source "{TOOL}"; racecar setup networking --reset'],
            capture_output=True,
            text=True,
            timeout=10,
        )
        assert result.returncode == 0
        assert marker.read_text().strip() == 'reset=1'

    def test_networking_apply_no_prompt_noninteractive(self, tmp_path, monkeypatch):
        # Plain apply with no TTY must not block on the car-ID prompt; it runs
        # the (stubbed) script and returns.
        monkeypatch.setenv('HOME', str(tmp_path))
        marker = tmp_path / 'apply_marker'
        stub = tmp_path / 'stub.sh'
        stub.write_text(f'#!/bin/bash\ntouch "{marker}"\n')
        monkeypatch.setenv('RACECAR_NETWORKING_SCRIPT', str(stub))
        result = subprocess.run(
            ['bash', '-c', f'set +u; source "{TOOL}"; racecar setup networking'],
            capture_output=True,
            text=True,
            timeout=10,
            stdin=subprocess.DEVNULL,
        )
        assert result.returncode == 0
        assert marker.exists()

    def test_networking_flag_persists_when_combined_with_show(self, tmp_path, monkeypatch):
        # --show runs after the flags given with it are persisted.
        monkeypatch.setenv('HOME', str(tmp_path))
        result = subprocess.run(
            [
                'bash',
                '-c',
                f'set +u; source "{TOOL}"; '
                'racecar setup networking --ssid=test-ssid --psk=test-pass --show',
            ],
            capture_output=True,
            text=True,
            timeout=5,
        )
        assert result.returncode == 0
        cfg_file = tmp_path / '.config' / 'racecar' / 'networking.env'
        assert cfg_file.exists(), '--show should NOT short-circuit before persistence'
        text = cfg_file.read_text()
        assert 'RACECAR_AP_SSID="test-ssid"' in text
        assert 'RACECAR_AP_PSK="test-pass"' in text
        # And --show output should reflect what was just written.
        assert 'Persisted networking config' in result.stdout
        assert 'test-ssid' in result.stdout

    def test_networking_reset_with_overrides_errors(self, tmp_path, monkeypatch):
        # --reset + --ssid is nonsense; the new value would be lost
        # immediately. Reject rather than do something surprising.
        monkeypatch.setenv('HOME', str(tmp_path))
        result = subprocess.run(
            [
                'bash',
                '-c',
                f'set +u; source "{TOOL}"; ' 'racecar setup networking --ssid=lab-net --reset',
            ],
            capture_output=True,
            text=True,
            timeout=5,
        )
        assert result.returncode == 2
        assert 'cannot be combined' in result.stderr


class TestLibrary:
    """`racecar library` manages racecar_student.pth in user site-packages."""

    @staticmethod
    def _run_isolated(home, *args):
        # Override HOME so site.getusersitepackages() resolves to a tmp dir
        # and ~/jupyter_ws probes a tmp tree. PYTHONUSERBASE pins the user-site
        # path under HOME on systems where it would otherwise resolve elsewhere.
        env_setup = f'export HOME="{home}"; ' f'export PYTHONUSERBASE="{home}/.local"; '
        return subprocess.run(
            [
                'bash',
                '-c',
                f'set +u; {env_setup} source "{TOOL}"; ' f'racecar library {" ".join(args)}',
            ],
            capture_output=True,
            text=True,
            timeout=10,
        )

    def test_no_action_errors(self):
        result = _run('library')
        assert result.returncode == 2
        assert 'usage:' in result.stderr

    def test_help_lists_actions(self):
        result = _run('library', '--help')
        assert result.returncode == 0
        for flag in ('--select', '--list', '--reset', '--status'):
            assert flag in result.stdout

    def test_unknown_flag_errors(self):
        result = _run('library', '--vaporize')
        assert result.returncode == 2
        assert 'unknown flag' in result.stderr

    def test_status_with_no_pth(self, tmp_path):
        # Fresh HOME: no .pth file, friendly hint, exit 0.
        result = self._run_isolated(tmp_path, '--status')
        assert result.returncode == 0
        assert 'No racecar library is currently selected' in result.stdout
        assert '--select' in result.stdout

    def test_list_with_no_jupyter_ws(self, tmp_path):
        result = self._run_isolated(tmp_path, '--list')
        assert result.returncode == 0
        assert 'No ~/jupyter_ws/ directory' in result.stdout

    def test_list_skips_folders_without_racecar_core(self, tmp_path):
        jws = tmp_path / 'jupyter_ws'
        (jws / 'goodlib' / 'library').mkdir(parents=True)
        (jws / 'goodlib' / 'library' / 'racecar_core.py').write_text('')
        (jws / 'badlib').mkdir(parents=True)
        (jws / 'emptylib' / 'library').mkdir(parents=True)
        result = self._run_isolated(tmp_path, '--list')
        assert result.returncode == 0
        assert 'goodlib' in result.stdout
        assert 'badlib' not in result.stdout
        assert 'emptylib' not in result.stdout

    def test_select_writes_pth_file(self, tmp_path):
        jws = tmp_path / 'jupyter_ws'
        libdir = jws / 'mylib' / 'library'
        libdir.mkdir(parents=True)
        (libdir / 'racecar_core.py').write_text('')
        result = self._run_isolated(tmp_path, '--select', 'mylib')
        assert result.returncode == 0, result.stderr
        assert 'Selected library' in result.stdout
        # The .pth file should land somewhere under HOME/.local and contain libdir.
        pth_files = list(tmp_path.rglob('racecar_student.pth'))
        assert len(pth_files) == 1, f'expected one .pth, found {pth_files}'
        assert pth_files[0].read_text().strip() == str(libdir)

    def test_select_with_equals_form(self, tmp_path):
        jws = tmp_path / 'jupyter_ws'
        libdir = jws / 'mylib' / 'library'
        libdir.mkdir(parents=True)
        (libdir / 'racecar_core.py').write_text('')
        result = self._run_isolated(tmp_path, '--select=mylib')
        assert result.returncode == 0, result.stderr
        pth_files = list(tmp_path.rglob('racecar_student.pth'))
        assert len(pth_files) == 1
        assert pth_files[0].read_text().strip() == str(libdir)

    def test_select_rejects_missing_folder(self, tmp_path):
        (tmp_path / 'jupyter_ws').mkdir()
        result = self._run_isolated(tmp_path, '--select', 'ghost')
        assert result.returncode == 2
        assert 'not a folder' in result.stderr

    def test_select_rejects_folder_without_racecar_core(self, tmp_path):
        jws = tmp_path / 'jupyter_ws'
        (jws / 'shell' / 'library').mkdir(parents=True)
        # no racecar_core.py
        result = self._run_isolated(tmp_path, '--select', 'shell')
        assert result.returncode == 2
        assert 'racecar_core.py' in result.stderr

    def test_select_requires_target(self):
        result = _run('library', '--select')
        assert result.returncode == 2
        assert 'requires a folder name' in result.stderr

    def test_reset_removes_pth(self, tmp_path):
        jws = tmp_path / 'jupyter_ws'
        libdir = jws / 'mylib' / 'library'
        libdir.mkdir(parents=True)
        (libdir / 'racecar_core.py').write_text('')
        self._run_isolated(tmp_path, '--select', 'mylib')
        pth_before = list(tmp_path.rglob('racecar_student.pth'))
        assert len(pth_before) == 1
        result = self._run_isolated(tmp_path, '--reset')
        assert result.returncode == 0
        assert 'removed' in result.stdout
        pth_after = list(tmp_path.rglob('racecar_student.pth'))
        assert pth_after == []

    def test_reset_when_nothing_to_remove(self, tmp_path):
        result = self._run_isolated(tmp_path, '--reset')
        assert result.returncode == 0
        assert 'no .pth file to remove' in result.stdout

    def test_status_after_select_reports_path(self, tmp_path):
        jws = tmp_path / 'jupyter_ws'
        libdir = jws / 'mylib' / 'library'
        libdir.mkdir(parents=True)
        (libdir / 'racecar_core.py').write_text('')
        self._run_isolated(tmp_path, '--select', 'mylib')
        result = self._run_isolated(tmp_path, '--status')
        assert result.returncode == 0
        assert 'Current library' in result.stdout
        assert str(libdir) in result.stdout

    def test_list_marks_current_with_asterisk(self, tmp_path):
        jws = tmp_path / 'jupyter_ws'
        for name in ('alpha', 'beta'):
            libdir = jws / name / 'library'
            libdir.mkdir(parents=True)
            (libdir / 'racecar_core.py').write_text('')
        self._run_isolated(tmp_path, '--select', 'beta')
        result = self._run_isolated(tmp_path, '--list')
        assert result.returncode == 0
        lines = [ln for ln in result.stdout.splitlines() if 'beta' in ln]
        assert lines, 'beta missing from --list output'
        assert '*' in lines[0]
        alpha_lines = [ln for ln in result.stdout.splitlines() if 'alpha' in ln]
        assert alpha_lines
        assert '*' not in alpha_lines[0]


class TestCleanup:
    def _cleanup(self, tmp_path, *args):
        """Run `racecar cleanup` with ps listing one fake racecar process; log kill calls."""
        bin_dir = tmp_path / 'bin'
        bin_dir.mkdir()
        ps = bin_dir / 'ps'
        ps.write_text(
            '#!/bin/bash\n'
            'echo "99999 $USER /install/racecar_neo_ros2_driver/lib/'
            'racecar_neo_ros2_driver/pit_node"\n'
        )
        ps.chmod(0o755)
        log = tmp_path / 'kills.log'
        log.touch()
        script = (
            f'set +u; kill() {{ echo "kill $*" >> "{log}"; }}; '
            f'sudo() {{ echo "sudo $*" >> "{log}"; }}; '
            f'source "{TOOL}"; racecar cleanup {" ".join(args)}'
        )
        env = dict(os.environ, PATH=f'{bin_dir}:{os.environ["PATH"]}')
        result = subprocess.run(
            ['bash', '-c', script], capture_output=True, text=True, timeout=15, env=env
        )
        return result, log.read_text()

    def test_dry_run_is_the_default_and_kills_nothing(self, tmp_path):
        result, kills = self._cleanup(tmp_path)
        assert result.returncode == 0, result.stderr
        assert 'pid=99999' in result.stdout
        assert '(dry-run; pass --force to kill)' in result.stdout
        assert kills == ''

    def test_explicit_dry_run_kills_nothing(self, tmp_path):
        result, kills = self._cleanup(tmp_path, '--dry-run')
        assert result.returncode == 0, result.stderr
        assert kills == ''

    def test_reports_both_inventories(self):
        out = _run('cleanup').stdout.lower()
        assert 'racecar processes' in out
        assert 'fastrtps' in out

    def test_help_flag_describes_behavior(self):
        result = _run('cleanup', '--help')
        assert result.returncode == 0
        assert 'dry-run' in result.stdout
        assert '--force' in result.stdout

    def test_rejects_unknown_flag(self):
        result = _run('cleanup', '--burn-it-all')
        assert result.returncode == 2
        assert 'unknown flag' in result.stderr


class TestCompletionInstalled:
    def test_completion_function_defined(self):
        script = f'source "{TOOL}" && type -t _racecar_complete'
        result = subprocess.run(
            ['bash', '-c', script],
            capture_output=True,
            text=True,
            timeout=5,
        )
        assert result.returncode == 0
        assert result.stdout.strip() == 'function'

    def test_complete_command_registered(self):
        script = f'source "{TOOL}" && complete -p racecar'
        result = subprocess.run(
            ['bash', '-c', script],
            capture_output=True,
            text=True,
            timeout=5,
        )
        assert result.returncode == 0
        assert '_racecar_complete' in result.stdout

    def _complete(self, *words):
        line = ' '.join(words)
        script = (
            f'set +u; source "{TOOL}"; '
            f'COMP_WORDS=({line}); COMP_CWORD={len(words) - 1}; '
            '_racecar_complete; printf "%s\\n" "${COMPREPLY[@]}"'
        )
        return subprocess.run(
            ['bash', '-c', script],
            capture_output=True,
            text=True,
            timeout=15,
        ).stdout.split()

    def test_top_level_offers_log(self):
        assert 'log' in self._complete('racecar', '')

    def test_service_actions_drop_update(self):
        assert 'update' not in self._complete('racecar', 'service', '')

    def test_service_units_include_dashboards(self):
        words = self._complete('racecar', 'service', 'start', '')
        for name in ('teleop', 'webteleop', 'linefollow', 'wallfollow'):
            assert name in words

    def test_service_units_include_mapview(self):
        assert 'mapview' in self._complete('racecar', 'service', 'start', '')

    def test_service_units_match_the_registry(self):
        from racecar_neo_ros2_driver import apps, units

        known = {a['unit'] for a in apps.registry()['apps'] if a.get('unit')}
        known |= {*units.CORE, 'racecar-autonomy'}
        words = self._complete('racecar', 'service', 'start', '')
        assert set(words) == {u.removeprefix('racecar-') for u in known}

    def test_service_units_exclude_retired_dashboards(self):
        words = self._complete('racecar', 'service', 'start', '')
        for gone in ('pursuit', 'eps', 'smartfollow'):
            assert gone not in words

    def test_top_level_offers_lint_not_clear(self):
        words = self._complete('racecar', '')
        assert 'lint' in words
        assert 'clear' not in words

    def test_setup_networking_offers_ap_iface(self):
        assert '--ap-iface=' in self._complete('racecar', 'setup', 'networking', '')

    def test_enable_completes_unit_names(self):
        assert 'wallfollow' in self._complete('racecar', 'service', 'enable', '')

    def test_setup_offers_dashboards(self):
        assert 'dashboards' in self._complete('racecar', 'setup', '')

    def test_log_actions(self):
        words = self._complete('racecar', 'log', '')
        for action in ('start', 'stop', 'status', 'list', 'analyze', 'config'):
            assert action in words

    def test_log_start_flags(self):
        words = self._complete('racecar', 'log', 'start', '')
        for flag in ('--topics', '--dir', '--name', '--storage', '--force'):
            assert flag in words


class TestLog:
    """`racecar log` dispatches to scripts/racecar_log.py."""

    def test_status_reports_a_valid_state(self):
        # The car may be recording; accept either state.
        result = _run('log', 'status')
        assert result.returncode == 0
        assert 'not recording' in result.stdout or 'recording ' in result.stdout

    def test_help_lists_actions(self):
        result = _run('log', '--help')
        assert result.returncode == 0
        for action in ('start', 'stop', 'status', 'analyze'):
            assert action in result.stdout

    def test_top_level_help_documents_log(self):
        result = _run('help')
        assert 'log <action>' in result.stdout


class TestWifiCommand:
    """`racecar wifi`: client radio on wlan0; the AP on wlan1 stays untouched."""

    STUB = """#!/bin/bash
printf '%s\\n' "$*" >> "$NMCLI_LOG"
case "$*" in
    "radio wifi")                         echo "${STUB_RADIO:-enabled}" ;;
    "-t -f DEVICE device status")         echo "${STUB_DEVICES:-wlan0}" ;;
    "-t -f NAME con show")                echo "${STUB_SAVED:-}" ;;
    "-t -f NAME,TYPE con show") echo "${STUB_SAVED:+$STUB_SAVED:802-11-wireless}" ;;
    "-t general permissions")
        echo "org.freedesktop.NetworkManager.network-control:${STUB_PERM:-yes}" ;;
    "-g GENERAL.CONNECTION device show wlan0") echo "${STUB_ACTIVE_CON:-}" ;;
    "-g GENERAL.AUTOCONNECT device show wlan0") echo "${STUB_DEV_AUTO:-yes}" ;;
    "-g connection.autoconnect con show "*) echo "${STUB_PROF_AUTO:-yes}" ;;
    *"device wifi list ifname wlan0"*) printf 'EntNet:WPA2 802.1X\\nPskNet:WPA2\\nOpenNet:\\n' ;;
    *) : ;;
esac
"""

    def _wifi(self, tmp_path, *args, stdin=None, **env_extra):
        stub = tmp_path / 'nmcli'
        stub.write_text(self.STUB)
        stub.chmod(0o755)
        log = tmp_path / 'nmcli.log'
        log.touch()
        env = dict(os.environ)
        env.update({'NMCLI_LOG': str(log), 'RACECAR_NMCLI': str(stub)})
        env.update(env_extra)
        script = f'set +u; source "{TOOL}"; racecar wifi {" ".join(args)}'
        result = subprocess.run(
            ['bash', '-c', script],
            capture_output=True,
            text=True,
            timeout=20,
            env=env,
            input=stdin,
        )
        return result, log.read_text()

    def test_help_lists_actions(self, tmp_path):
        result, _ = self._wifi(tmp_path, 'help')
        assert result.returncode == 0
        for action in ('status', 'list', 'connect', 'disconnect'):
            assert action in result.stdout

    def test_rejects_unknown_action(self, tmp_path):
        result, _ = self._wifi(tmp_path, 'bogus')
        assert result.returncode == 2
        assert 'unknown action' in result.stderr

    def test_connect_without_ssid_errors(self, tmp_path):
        result, _ = self._wifi(tmp_path, 'connect')
        assert result.returncode == 2
        assert 'usage:' in result.stderr

    def test_reports_disabled_radio(self, tmp_path):
        result, _ = self._wifi(tmp_path, 'list', STUB_RADIO='disabled')
        assert result.returncode == 3
        assert 'rfkill' in result.stderr

    def test_reports_missing_interface(self, tmp_path):
        result, _ = self._wifi(tmp_path, 'list', STUB_DEVICES='eth0')
        assert result.returncode == 3
        assert 'not present' in result.stderr

    def test_list_is_scoped_to_wlan0(self, tmp_path):
        _, log = self._wifi(tmp_path, 'list')
        scan = [ln for ln in log.splitlines() if 'device wifi list' in ln]
        assert scan, 'no scan issued'
        assert all('ifname wlan0' in ln for ln in scan)

    def test_disconnect_targets_the_device_not_a_connection(self, tmp_path):
        # `nmcli connection down` could match the AP profile by name and drop
        # the link the operator is using. Disconnect must address the device.
        result, log = self._wifi(tmp_path, 'disconnect')
        assert result.returncode == 0, result.stderr
        assert 'device disconnect wlan0' in log
        assert 'connection down' not in log

    def test_saved_profile_brought_up_on_wlan0(self, tmp_path):
        _, log = self._wifi(tmp_path, 'connect', 'HomeNet', STUB_SAVED='HomeNet')
        assert 'connection up HomeNet ifname wlan0' in log

    def test_every_nmcli_call_that_names_an_interface_names_wlan0(self, tmp_path):
        # The guard for the whole command: wlan1 carries the AP, so it must
        # never appear in anything this command generates.
        for args in (['list'], ['status'], ['disconnect'], ['connect', 'HomeNet']):
            _, log = self._wifi(tmp_path, *args, STUB_SAVED='HomeNet')
            assert 'wlan1' not in log, f'`racecar wifi {args[0]}` touched wlan1'

    def test_enterprise_requires_a_verifiable_server(self, tmp_path):
        # An identity with no realm gives nothing to match the RADIUS server
        # against. Refuse rather than hand credentials to any access point
        # broadcasting the SSID.
        result, log = self._wifi(
            tmp_path, 'connect', 'EntNet', '--identity=plainuser', stdin='pw\n'
        )
        assert result.returncode == 2
        assert 'domain-suffix-match' in result.stderr
        assert 'connection add' not in log, 'must not create an unverified profile'

    def test_enterprise_profile_always_validates_the_server(self, tmp_path):
        _, log = self._wifi(
            tmp_path, 'connect', 'EntNet', '--identity=someone@school.edu', stdin='hunter2\n'
        )
        add = next((ln for ln in log.splitlines() if 'connection add' in ln), '')
        assert add, 'no profile created'
        assert '802-1x.domain-suffix-match school.edu' in add
        assert '802-1x.system-ca-certs yes' in add
        assert 'ifname wlan0' in add

    def test_enterprise_ca_cert_override(self, tmp_path):
        _, log = self._wifi(
            tmp_path,
            'connect',
            'EntNet',
            '--identity=someone@school.edu',
            '--ca-cert=/etc/ssl/certs/ca.pem',
            stdin='hunter2\n',
        )
        add = next((ln for ln in log.splitlines() if 'connection add' in ln), '')
        assert '802-1x.ca-cert /etc/ssl/certs/ca.pem' in add
        assert '802-1x.domain-suffix-match school.edu' in add

    def test_connect_rejects_unknown_flag(self, tmp_path):
        result, _ = self._wifi(tmp_path, 'connect', 'PskNet', '--turbo')
        assert result.returncode == 2
        assert 'unknown flag' in result.stderr

    @pytest.mark.parametrize(
        'args,saved',
        [
            (['connect', 'HomeNet'], 'HomeNet'),  # saved profile
            (['connect', 'PskNet', '--psk=hunter2'], ''),
            (['connect', 'OpenNet'], ''),
        ],
    )
    def test_connect_makes_the_network_survive_a_reboot(self, tmp_path, args, saved):
        # A reboot rejoins only with the profile flag set and the device
        # unblocked; nmcli connect guarantees neither.
        _, log = self._wifi(tmp_path, *args, STUB_SAVED=saved)
        ssid = args[1]
        assert (
            f'connection modify {ssid} connection.autoconnect yes' in log
        ), 'profile autoconnect not asserted'
        assert 'device set wlan0 autoconnect yes' in log, 'device autoconnect block not cleared'

    def test_enterprise_profile_is_created_with_autoconnect(self, tmp_path):
        _, log = self._wifi(
            tmp_path, 'connect', 'EntNet', '--identity=someone@school.edu', stdin='hunter2\n'
        )
        add = next((ln for ln in log.splitlines() if 'connection add' in ln), '')
        assert 'connection.autoconnect yes' in add

    def test_status_reports_that_the_link_returns(self, tmp_path):
        result, _ = self._wifi(
            tmp_path,
            'status',
            STUB_ACTIVE_CON='HomeNet',
            STUB_PROF_AUTO='yes',
            STUB_DEV_AUTO='yes',
        )
        assert "after boot: rejoins 'HomeNet'" in result.stdout

    def test_status_names_a_profile_that_will_not_return(self, tmp_path):
        result, _ = self._wifi(
            tmp_path, 'status', STUB_ACTIVE_CON='HomeNet', STUB_PROF_AUTO='no', STUB_DEV_AUTO='yes'
        )
        assert 'will NOT rejoin' in result.stdout
        assert 'autoconnect is off' in result.stdout

    def test_status_names_a_blocked_device(self, tmp_path):
        # Connected now, but a prior disconnect left the device blocked.
        result, _ = self._wifi(
            tmp_path, 'status', STUB_ACTIVE_CON='HomeNet', STUB_PROF_AUTO='yes', STUB_DEV_AUTO='no'
        )
        assert 'will NOT rejoin. Run racecar wifi connect to clear' in result.stdout

    def test_status_after_a_deliberate_disconnect(self, tmp_path):
        result, _ = self._wifi(tmp_path, 'status', STUB_ACTIVE_CON='', STUB_DEV_AUTO='no')
        assert 'disconnected on purpose' in result.stdout

    def test_open_network_is_not_mistaken_for_an_absent_one(self, tmp_path):
        # nmcli reports an empty SECURITY field for an open network. Testing
        # that for emptiness made the "not visible" guard swallow every open
        # SSID and left the open-network branch unreachable.
        result, log = self._wifi(tmp_path, 'connect', 'OpenNet')
        assert result.returncode == 0, result.stderr
        assert 'not visible' not in result.stderr
        assert 'device wifi connect OpenNet ifname wlan0' in log
        assert 'password' not in log, 'an open network must not be given a psk'

    def test_connect_to_invisible_network_errors(self, tmp_path):
        result, _ = self._wifi(tmp_path, 'connect', 'NotBroadcasting')
        assert result.returncode == 4
        assert 'not visible' in result.stderr

    @pytest.mark.parametrize('action', ['connect', 'disconnect'])
    def test_unauthorized_networking_is_named_not_left_to_nmcli(self, tmp_path, action):
        # Without the polkit rule, nmcli fails at the activation call with
        # "Not authorized to control networking" and no remedy. Catch it
        # before anything is prompted for or changed.
        args = [action] + (['HomeNet'] if action == 'connect' else [])
        result, log = self._wifi(tmp_path, *args, STUB_SAVED='HomeNet', STUB_PERM='auth')
        assert result.returncode == 5
        assert 'may not control networking' in result.stderr
        assert 'setup_user_env.sh' in result.stderr
        assert 'connection up' not in log
        assert 'device disconnect' not in log

    def test_authorization_is_not_checked_for_read_only_actions(self, tmp_path):
        # status and list read fine without the permission; refusing them
        # would hide the very diagnosis an unauthorized car needs.
        for args in (['status'], ['list']):
            result, _ = self._wifi(tmp_path, *args, STUB_PERM='auth')
            assert result.returncode == 0, f'`racecar wifi {args[0]}`: {result.stderr}'

    def test_authorized_connect_proceeds(self, tmp_path):
        _, log = self._wifi(tmp_path, 'connect', 'HomeNet', STUB_SAVED='HomeNet', STUB_PERM='yes')
        assert 'connection up HomeNet ifname wlan0' in log


class TestDesktopCommand:
    """`racecar desktop`: reboot-scoped GNOME toggle, enabled by default."""

    STUB = """#!/bin/bash
printf '%s\\n' "$*" >> "$SCTL_LOG"
case "$*" in
    "get-default")   echo "${STUB_DEFAULT:-graphical.target}" ;;
    "is-active graphical.target")
        [ "${STUB_ACTIVE:-graphical}" = "graphical" ] && exit 0 || exit 3 ;;
    "show display-manager.service -p Id --value") echo "${STUB_DM-gdm.service}" ;;
    "is-active gdm.service") echo active ;;
    *) : ;;
esac
"""

    def _desktop(self, tmp_path, *args, **env_extra):
        stub = tmp_path / 'systemctl'
        stub.write_text(self.STUB)
        stub.chmod(0o755)
        log = tmp_path / 'systemctl.log'
        log.touch()
        env = dict(os.environ)
        env.update(
            {
                'SCTL_LOG': str(log),
                'RACECAR_SYSTEMCTL': str(stub),
                'RACECAR_SUDO': '',  # enable/disable are sudo-gated in real use
            }
        )
        env.update(env_extra)
        script = f'set +u; source "{TOOL}"; racecar desktop {" ".join(args)}'
        result = subprocess.run(
            ['bash', '-c', script],
            capture_output=True,
            text=True,
            timeout=20,
            env=env,
        )
        return result, log.read_text()

    def test_help_lists_actions(self, tmp_path):
        result, _ = self._desktop(tmp_path, 'help')
        assert result.returncode == 0
        for action in ('status', 'enable', 'disable'):
            assert action in result.stdout

    def test_rejects_unknown_action(self, tmp_path):
        result, _ = self._desktop(tmp_path, 'sideways')
        assert result.returncode == 2
        assert 'unknown action' in result.stderr

    def test_status_is_the_default_action(self, tmp_path):
        result, _ = self._desktop(tmp_path)
        assert result.returncode == 0, result.stderr
        assert 'default target' in result.stdout

    def test_status_reports_enabled(self, tmp_path):
        result, _ = self._desktop(tmp_path, 'status', STUB_DEFAULT='graphical.target')
        assert 'Desktop is enabled' in result.stdout

    def test_status_reports_disabled(self, tmp_path):
        result, _ = self._desktop(
            tmp_path, 'status', STUB_DEFAULT='multi-user.target', STUB_ACTIVE='multi'
        )
        assert 'Desktop is disabled' in result.stdout

    def test_status_reports_pending_reboot(self, tmp_path):
        # Default says headless but the graphical target is still running:
        # the change is real but has not taken effect yet.
        result, _ = self._desktop(
            tmp_path, 'status', STUB_DEFAULT='multi-user.target', STUB_ACTIVE='graphical'
        )
        assert 'Pending' in result.stdout
        assert 'reboot' in result.stdout.lower()

    def test_status_without_a_display_manager(self, tmp_path):
        result, _ = self._desktop(tmp_path, 'status', STUB_DM='')
        assert 'none installed' in result.stdout

    def test_disable_sets_multi_user_target(self, tmp_path):
        result, log = self._desktop(tmp_path, 'disable', STUB_DEFAULT='graphical.target')
        assert result.returncode == 0, result.stderr
        assert 'set-default multi-user.target' in log

    def test_enable_sets_graphical_target(self, tmp_path):
        result, log = self._desktop(tmp_path, 'enable', STUB_DEFAULT='multi-user.target')
        assert result.returncode == 0, result.stderr
        assert 'set-default graphical.target' in log

    def test_toggle_announces_the_reboot_requirement(self, tmp_path):
        result, _ = self._desktop(tmp_path, 'disable', STUB_DEFAULT='graphical.target')
        assert 'next boot' in result.stdout or 'after a reboot' in result.stdout

    def test_toggle_is_idempotent(self, tmp_path):
        result, log = self._desktop(tmp_path, 'enable', STUB_DEFAULT='graphical.target')
        assert result.returncode == 0
        assert 'already' in result.stdout
        assert 'set-default' not in log, 'no write when already in the target state'

    def test_never_isolates_a_target(self, tmp_path):
        # The toggle is reboot-scoped on purpose: isolating would tear down
        # the session of whoever is sitting at the machine.
        for args, env in (
            (['enable'], {'STUB_DEFAULT': 'multi-user.target'}),
            (['disable'], {'STUB_DEFAULT': 'graphical.target'}),
        ):
            _, log = self._desktop(tmp_path, *args, **env)
            assert 'isolate' not in log

    def test_never_tries_to_enable_the_display_manager(self, tmp_path):
        # gdm.service is `static` (no [Install] section), so enable/disable on
        # it always fails. graphical.target is what pulls it in.
        for args, env in (
            (['enable'], {'STUB_DEFAULT': 'multi-user.target'}),
            (['disable'], {'STUB_DEFAULT': 'graphical.target'}),
        ):
            _, log = self._desktop(tmp_path, *args, **env)
            assert 'enable gdm' not in log
            assert 'disable gdm' not in log


class TestEthCommand:
    """`racecar eth`: eth0 addressing mode; static or DHCP, never both."""

    def test_help_lists_actions(self):
        result = _run('eth', 'help')
        assert result.returncode == 0
        for action in ('status', 'static', 'dynamic'):
            assert action in result.stdout

    def test_rejects_unknown_action(self):
        result = _run('eth', 'sideways')
        assert result.returncode == 2
        assert 'unknown action' in result.stderr

    def test_dispatches_to_setup_eth_script(self, tmp_path):
        # Stub the script so the test never touches netplan.
        stub = tmp_path / 'stub_eth.sh'
        stub.write_text('#!/bin/bash\necho "STUB called with: $*"\n')
        stub.chmod(0o755)
        script = (
            f'set +u; export RACECAR_ETH_SCRIPT="{stub}"; '
            f'source "{TOOL}"; racecar eth static --addr=10.0.0.5/24'
        )
        result = subprocess.run(
            ['bash', '-c', script],
            capture_output=True,
            text=True,
            timeout=15,
        )
        assert result.returncode == 0, result.stderr
        assert 'STUB called with: static --addr=10.0.0.5/24' in result.stdout

    def test_monitor_dispatches_to_the_logger(self):
        # --once samples and exits without looping.
        result = _run('eth', 'monitor', '--once', '--log', '/dev/null')
        assert result.returncode == 0, result.stderr
        assert 'carrier=' in result.stdout

    def test_monitor_listed_in_help(self):
        assert 'monitor' in _run('eth', 'help').stdout

    def test_default_action_is_status(self, tmp_path):
        stub = tmp_path / 'stub_eth.sh'
        stub.write_text('#!/bin/bash\necho "STUB called with: $*"\n')
        stub.chmod(0o755)
        script = f'set +u; export RACECAR_ETH_SCRIPT="{stub}"; ' f'source "{TOOL}"; racecar eth'
        result = subprocess.run(
            ['bash', '-c', script],
            capture_output=True,
            text=True,
            timeout=15,
        )
        assert result.returncode == 0, result.stderr
        assert 'STUB called with: status' in result.stdout


class TestNetworkingAdvice:
    """Neither eth0 nor the AP is a safe session for a networking change."""

    @pytest.mark.parametrize(
        'args', [['setup', 'networking', '--help'], ['eth', 'help'], ['help']]
    )
    def test_advice_is_console_or_wlan0(self, args):
        out = _run(*args).stdout
        assert 'console or over wlan0' in out
        assert 'wired session' not in out
        assert 'from the AP' not in out


class TestLint:
    """`racecar lint`: ruff, black --check and mypy from the package root."""

    STUB = """#!/bin/bash
printf '%s %s %s\\n' "$(basename "$0")" "$PWD" "$*" >> "$LINT_LOG"
case "$(basename "$0")" in
    ruff)  exit "${RUFF_RC:-0}" ;;
    black) exit "${BLACK_RC:-0}" ;;
    mypy)  exit "${MYPY_RC:-0}" ;;
esac
"""

    def _lint(self, tmp_path, tools=('ruff', 'black', 'mypy'), **env_extra):
        bin_dir = tmp_path / 'bin'
        bin_dir.mkdir()
        for tool in tools:
            stub = bin_dir / tool
            stub.write_text(self.STUB)
            stub.chmod(0o755)
        log = tmp_path / 'lint.log'
        log.touch()
        env = dict(os.environ)
        env.update({'RACECAR_LINT_BIN': str(bin_dir), 'LINT_LOG': str(log)})
        env.update(env_extra)
        result = subprocess.run(
            ['bash', '-c', f'set +u; source "{TOOL}"; racecar lint'],
            capture_output=True,
            text=True,
            timeout=15,
            env=env,
        )
        return result, log.read_text().splitlines()

    def test_all_pass(self, tmp_path):
        result, calls = self._lint(tmp_path)
        assert result.returncode == 0, result.stderr
        assert [c.split()[0] for c in calls] == ['ruff', 'black', 'mypy']
        assert 'passed' in result.stdout

    def test_runs_from_the_package_root(self, tmp_path):
        _, calls = self._lint(tmp_path)
        pkg_root = TOOL.parent.parent.name
        for call in calls:
            assert call.split()[1].endswith(pkg_root), call

    def test_invocations(self, tmp_path):
        _, calls = self._lint(tmp_path)
        assert calls[0].endswith(' check .')
        assert calls[1].endswith(' --check .')

    @pytest.mark.parametrize('tool', ['ruff', 'black', 'mypy'])
    def test_any_failure_fails_and_is_named(self, tmp_path, tool):
        result, calls = self._lint(tmp_path, **{f'{tool.upper()}_RC': '1'})
        assert result.returncode == 1
        assert f'failed: {tool}' in result.stderr
        # A failure does not stop the remaining tools from reporting.
        assert len(calls) == 3

    def test_missing_tool_points_at_setup(self, tmp_path):
        result, calls = self._lint(tmp_path, tools=('ruff', 'black'))
        assert result.returncode == 3
        assert 'setup_dev_tools.sh' in result.stderr
        assert calls == []

    def test_listed_in_help(self):
        assert 'lint' in _run('help').stdout


class TestCalibrateCommand:
    """`racecar calibrate` dispatches to scripts/calibration/calibrate.py."""

    def test_status_lists_every_step(self):
        result = _run('calibrate', 'status')
        assert result.returncode == 0, result.stderr
        for step in ('imu', 'mag', 'realsense', 'lidar', 'odom', 'steering', 'dynamics'):
            assert step in result.stdout

    def test_unknown_step_is_a_usage_error(self):
        assert _run('calibrate', 'gps').returncode == 2

    def test_top_level_help_documents_calibrate(self):
        assert 'calibrate [steps]' in _run('help').stdout

    def test_completion(self):
        script = (
            f'set +u; source "{TOOL}"; COMP_WORDS=(racecar calibrate ""); COMP_CWORD=2; '
            '_racecar_complete; printf "%s\\n" "${COMPREPLY[@]}"'
        )
        words = subprocess.run(
            ['bash', '-c', script], capture_output=True, text=True
        ).stdout.split()
        assert {'status', 'check', 'imu', 'mag', 'realsense', 'lidar', 'odom'} <= set(words)
