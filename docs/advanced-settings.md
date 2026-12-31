# Advanced Settings

Settings where the shipped default differs from what an advanced user may
want. Defaults are chosen for a classroom fleet: predictable, recoverable in
the field, and safe for someone who has not read this file. Everything here is
reversible with one command.

Each table's "Safe path" row names the access path to use when changing the
setting cuts your current connection.

Reference for the calibration, health and setup tools follows the settings.

## Contents

- [Ethernet addressing](#ethernet-addressing)
- [Desktop session](#desktop-session)
- [WiFi client](#wifi-client)
- [ROS discovery scope](#ros-discovery-scope)
- [Access point identity](#access-point-identity)
- [RTC trickle charging](#rtc-trickle-charging)
- [Bootloader EEPROM](#bootloader-eeprom)
- [Per-car parameters](#per-car-parameters)
- [Car profile](#car-profile)
- [Foxglove bridge](#foxglove-bridge)
- [Simulator link](#simulator-link)
- [Mapping limits](#mapping-limits)
- [Autonomy gate](#autonomy-gate)
- [FlySky transmitter](#flysky-transmitter)
- [Speed cap](#speed-cap)
- [Battery guard](#battery-guard)
  - [Low-battery shutdown](#low-battery-shutdown)
- [Terminal access from the LAN](#terminal-access-from-the-lan)
- [Golden image preparation](#golden-image-preparation)
- [Calibration tools](#calibration-tools)
- [Health check internals](#health-check-internals)
- [Setup phases](#setup-phases)
- [Manual build and launch](#manual-build-and-launch)
- [Handbook build](#handbook-build)
- [Linters](#linters)

## Ethernet Addressing

| | |
|---|---|
| Default | `static`, `192.168.52.(200 + car number)/24` (`.200` without a number), no gateway |
| Change | `racecar eth dynamic` |
| Revert | `racecar eth static` |
| Safe path | `wlan0`, the AP (`wlan1`), or an HDMI console |

eth0 holds one IPv4 addressing mode at a time; the two are mutually exclusive
because carrying both is what made the static address drop. Static is the
default so a car is reachable at a known IP on a bare switch with no DHCP
server, which is the situation field debugging usually happens in.

The cost of static is that eth0 carries no gateway and no IPv6 default route,
so there is no route to the internet over the wire. A static car reaches the
internet over `wlan0` or not at all. Switch to `dynamic` for `apt`, `git`, or
anything else that needs the network, then switch back.

Changing the mode drops an SSH session arriving over eth0. The command detects
that and asks before applying; `--force` skips the prompt for scripted use.

To check that the static address no longer drops, `racecar eth monitor` logs
the addresses and link state so a drop leaves a record. The
`racecar-eth-monitor.service` unit is the multi-day version; it is not
installed by default and should be disabled once the soak is done.

## Desktop Session

| | |
|---|---|
| Default | enabled (`graphical.target`) |
| Change | `racecar desktop disable` |
| Revert | `racecar desktop enable` |
| Safe path | any; applies on the next boot |

Disabling changes the boot target only. Packages stay installed, so the toggle
works on a car with no network and costs nothing to undo. There is no
immediate variant, so this cannot end a desktop session someone is using.
Disabling frees the memory and CPU the GNOME session holds on a car that is
only reached over SSH.

```sh
racecar desktop             # or: racecar desktop status
racecar desktop disable     # boot to multi-user.target
racecar desktop enable      # boot to graphical.target
```

Changes apply on the **next boot**; `status` reports a pending change when the default and active targets disagree. Packages are never removed, so the toggle works on a car with no network. Scope: [docs/troubleshooting.md](troubleshooting.md#desktop-toggle-scope).

## WiFi Client

| | |
|---|---|
| Default | no saved client profile |
| Change | `racecar wifi connect <ssid>` |
| Revert | `nmcli connection delete <ssid>` |
| Safe path | any; `wlan0` is not the AP |

Only `wlan0` is touched. The AP on `wlan1` is a separate radio and is
unaffected, so joining a network cannot drop an operator connected over the
AP.

A joined network rejoins after every reboot. `racecar wifi disconnect` drops
the link only until the next `connect` or reboot; deleting the profile is what
stops the car rejoining.

Enterprise (802.1X) profiles created by this command always validate the
RADIUS server. If a network needs a certificate or server domain that cannot
be derived from the account's realm, pass `--ca-cert=` and
`--domain-suffix-match=` explicitly rather than disabling validation.

Watch for subnet collisions: a network handing out `10.42.0.0/24` or
`192.168.52.0/24` overlaps the AP subnet or the eth0 static, and
`racecar wifi status` reports the overlap.

## ROS Discovery Scope

| | |
|---|---|
| Default | `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` |
| Change | `export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` |
| Revert | unset it, or start a new shell |
| Safe path | any |

Localhost-only discovery keeps topic traffic off the ALFA dongle, which was
driving CPU spikes. Every node runs on the robot, so nothing on-board loses a
peer.

The cost is that off-robot ROS access does not work: `rviz`, `ros2 topic echo`
and remote nodes on a laptop will not see the robot's topics. Set the variable
to `SUBNET` in the shell for a session that needs it. Changing it in
`setup_user_env.sh` or the systemd units makes it permanent, and gives the CPU
cost back.

The range is set in `launch_teleop.sh`, the
dashboard / watchdog / jupyter units, the lab-dashboard units rendered by
`setup_dashboards.sh`, and the `.bashrc` block written by `setup_user_env.sh`.

## Access Point Identity

| | |
|---|---|
| Default | SSID `racecar-neo-<id>`, PSK `racecar@mit`, channel 6 |
| Change | `racecar setup networking --ssid=NAME --psk=PASS --channel=N` |
| Revert | `racecar setup networking --reset` |
| Safe path | `wlan0` or an HDMI console |

Each car needs a distinct SSID, so the first run prompts for this car's ID.
Values persist to `~/.config/racecar/networking.env` and are replayed on every
later run.

Reconfiguring the AP drops SSH sessions arriving over it, and the eth0 step
can drop a session arriving over eth0 (it asks first).

## RTC Trickle Charging

| | |
|---|---|
| Default | enabled at 3.0 V (`dtparam=rtc_bbat_vchg=3000000`) |
| Change | `RTC_VCHG_UV=0 bash scripts/setup_raspi_config.sh` (removes the `dtparam=rtc_bbat_vchg=` line; charging off) |
| Revert | `bash scripts/setup_raspi_config.sh` (writes the line back at 3.0 V) |
| Safe path | any; applies on the next boot |

Only enable charging for a rechargeable cell such as the official Raspberry Pi
RTC battery (ML2032). Charging a primary CR2032 can make it vent or leak, so
set `RTC_VCHG_UV=0` if a non-rechargeable cell is fitted.

`racecar status` reports the cell voltage; below 2.7 V the clock resets on the
next power cut.

The Pi 5 keeps its clock running across power loss from a coin cell on the
board's RTC connector. Charging of that cell is **disabled by default**, so
without the setting below it drains until the clock resets on every power cut
and `racecar test` fails `TestRTC`.

`setup_raspi_config.sh` writes:

```
dtparam=rtc_bbat_vchg=3000000
```

3.0 V suits the official Raspberry Pi RTC Battery (an ML2032). The setting
takes effect on the next boot; check it with:

```sh
cat /sys/class/rtc/rtc0/charging_voltage    # expect 3000000
cat /sys/class/rtc/rtc0/battery_voltage     # climbs over the following days
```

## Bootloader EEPROM

| | |
|---|---|
| Default | `PSU_MAX_CURRENT=5000`, `POWER_OFF_ON_HALT=1`, `BOOT_UART=1`, `BOOT_ORDER=0xf461` |
| Change | `sudo rpi-eeprom-config --edit`; `RACECAR_EEPROM=0` makes later setup runs leave the EEPROM alone |
| Revert | `bash scripts/setup_raspi_config.sh` (writes the four keys back) |
| Safe path | any; applies on the next boot |

`setup_raspi_config.sh` reconciles four bootloader settings, writing only when
one differs and leaving any other key untouched:

| Setting | Value | Reason |
|---|---|---|
| `PSU_MAX_CURRENT` | `5000` | Raises the total USB peripheral budget from 600 mA to 1.6 A |
| `POWER_OFF_ON_HALT` | `1` | `shutdown` cuts power instead of idling |
| `BOOT_UART` | `1` | Bootloader diagnostics on the UART |
| `BOOT_ORDER` | `0xf461` | SD, then NVMe, then USB, then repeat |

`PSU_MAX_CURRENT` is the one that matters most. The Pi 5 learns what its supply
can deliver by negotiating over USB-PD, and a car powered from a BEC on the 5 V
rail never negotiates at all. Left alone the firmware assumes a 3 A supply and
caps *total* USB peripheral current at 600 mA, which is not enough for the
RealSense D435i, the lidar, and the ALFA dongle together. Symptoms are
peripherals failing to enumerate or dropping out under load, which reads like a
hardware fault.

Confirm the negotiation actually came up empty on a given car with:

```sh
od -An -tx4 --endian=big /proc/device-tree/chosen/power/usbpd_power_data_objects
od -An -tu4 --endian=big /proc/device-tree/chosen/power/max_current
```

All-zero PD objects mean no negotiation happened; `max_current` should still
read `5000` because the EEPROM forced it.

Changes take effect on the next boot. `RACECAR_EEPROM=0` skips the step on a
car not yet configured; it does not undo keys already written (use
`sudo rpi-eeprom-config --edit` for that).

## Per-Car Parameters

| | |
|---|---|
| Default | committed `config/*.yaml`; calibration files hold zeros |
| Change | write `params/<name>.yaml` in the car profile (`~/.config/racecar`), or run a calibration utility; then `racecar service restart teleop` (no build) |
| Revert | remove the file from `params/`, or restore the copy in `history/<stamp>/`; restart teleop |
| Safe path | any |

Each launch file loads the profile's `params/<name>.yaml` after the committed
`config/<name>.yaml`, so its keys win. Launch reads it at start, so a teleop
restart applies a change. The calibration utilities in
`scripts/calibration/` write `lsm9ds1_cal.yaml`, `lsm9ds1_mag_cal.yaml`,
`realsense_cal.yaml`, `frames.yaml` (lidar yaw, camera mount), `odom.yaml`,
`throttle.yaml`, `steering_table.yaml` and `dynamics.yaml` there; see
[Calibration tools](#calibration-tools). The profile sits outside
the driver folder, so a driver update or re-clone keeps it; `racecar profile
export FILE` saves it for a fresh image. See [Car profile](#car-profile).

## Car Profile

The car profile holds this car's settings outside the driver folder, so a
driver update, re-clone, or delete leaves them in place. It lives in
`~/.config/racecar` (`RACECAR_CONFIG_DIR`, else `$XDG_CONFIG_HOME/racecar`).

| File | Holds |
|---|---|
| `car.yaml` | car name, nickname and number, profile version, the car record and the setup checklist (`racecar setup car`), extra names for the apps (`web_hosts`) |
| `params/<name>.yaml` | ROS parameter overrides for `config/<name>.yaml`; calibration writes here |
| `dashboards/<name>.yaml` | lab dashboard tuning |
| `autonomy.conf`, `features.conf`, `networking.env` | autonomy mode, camera and detections choice, network settings |
| `history/<stamp>/` | the previous copy of each file a write replaced |

Launch reads `params/` at start, so a new value applies on the next
`racecar service restart teleop` with no `racecar build`. Per-car YAML left in
the driver folder (`config/*.local.yaml`) is not read; `racecar status` and
the teleop log warn about it.

```sh
racecar profile               # path, car name, files and dates, unused driver-folder files
racecar profile path          # the profile folder only
racecar profile migrate       # move per-car files from the driver folder into the profile
racecar profile export FILE   # write the profile to one .tar.gz
racecar profile import FILE   # read it back; replaced files go to history/
racecar profile check         # warn about each unused driver-folder file
```

`migrate` keeps the driver-folder copy when both exist and moves the profile
copy to `history/`. A `calibration/` folder in the profile is reported where
it differs and moved to `history/`. `setup_all.sh` runs it after the build. An existing car
runs `racecar profile migrate` once after updating the driver. Use `export`
and `import` for an SD card swap or a fresh image.

## Foxglove Bridge

| | |
|---|---|
| Default | off |
| Change | `racecar map foxglove on`, then `racecar map start` or `load` |
| Revert | `racecar map foxglove off`, then the next start or load |
| Safe path | any |

`foxglove_bridge` runs inside the autonomy service and serves the map, scan,
frames, odometry, AMCL particles, and `/autonomy/*` on port 8765, for
Lichtblick (desktop app, works offline) or the Foxglove app (needs an
account and internet). Camera streams are left out, since they can saturate
the access point. A client may publish only `/initialpose`, for the pose
estimate tool; it cannot drive the car. Settings: `config/foxglove.yaml`,
with per-car overrides in the car profile's `params/foxglove.yaml`.

To connect from Lichtblick:

1. Open Lichtblick on a laptop on the car's network.
2. Choose "Open connection", then "Foxglove WebSocket".
3. Enter `ws://<robot>:8765` and connect.
4. Choose "Import layout from file" in the layout menu and pick
   `config/foxglove_layout.json` from this repository (installed under
   `install/racecar_neo_ros2_driver/share/racecar_neo_ros2_driver/config/`).

The layout shows a top-down 3D view of the map, scan, particles, and pose
following the car, a table of `/autonomy/status`, and a plot of the pose.

## Simulator Link

| | |
|---|---|
| Default | off |
| Change | `racecar simlink on`, or the switch in Sim Link |
| Revert | `racecar simlink off`, closing the app, or a reboot |
| Safe path | any |

rosbridge serves the topics in `config/simlink.yaml` on port 9090, without a
password, to anyone on the car's network. The file takes no per-car override:
its closed lists (publish, services, actions, parameters) are what keeps a
client from driving the car, and rosbridge reads an empty list as open.

While the link is on, the Mapper (port 8084) also lets a simulator start, save
and stop a map, start and stop a recording, and download maps and recordings,
again without a password. Packages for download are kept in `cache/link/`
under the data root, the newest three; the folder can be deleted at any time.

## Mapping Limits

| | |
|---|---|
| Default | speed held at the firmware minimum while mapping; steering not limited |
| Change | `mapping_speed_cap` and `mapping_steering_cap` in the car profile's `params/throttle.yaml`; restart teleop |
| Revert | remove the keys, restart teleop |
| Safe path | any |

`throttle_node` applies both while `/autonomy/status` reports mapping, to the
controller and the student library; an optional FlySky transmitter goes to the
Teensy directly and is not limited ([FlySky transmitter](#flysky-transmitter)). `mapping_speed_cap` (0.02) makes every command
drive at the firmware floor of 0.5 m/s. `mapping_steering_cap` (1.0, off)
clips steering before the trim.

The servo response is not linear. On the reference car a steering command of
0.25 drives a curvature of 0.90 to 1.02 /m, 0.5 already 1.85 to 2.05 /m, and
1.0 (full lock) 2.15 to 2.39 /m, so 0.5 limits almost nothing. 0.3 gives a
turning radius of about 0.7 m and cut the turn rate at the 90th percentile
from 65 to 47 deg/s; scans fit the finished map 97.9% within 0.1 m against
94.7% without it, but the walls came out no thinner and a furnished room took
many three-point turns. It suits a large open space. See
docs/troubleshooting.md, "Map quality".

## Autonomy Gate

The controller bumpers govern: LB for manual, RB for autonomy, neither or both
for idle. The safety override on the 8080 page lets `/drive` through with no
controller. An optional FlySky transmitter can hold the gate instead; see
[FlySky transmitter](#flysky-transmitter).

## FlySky Transmitter

A FlySky transmitter is an optional accessory. It can hold the drive gate
instead of the controller bumpers; that is off by default:

```yaml
# ~/.config/racecar/params/mux.yaml  (car profile, loaded after config/mux.yaml)
mux_node:
  ros__parameters:
    rc_authority_enable: true
```

With it enabled and a live transmitter, channel 6 (switch B) selects the mode:
middle idle, up manual (the USB controller still drives; the transmitter is a gate,
not a drive source), down autonomous. The bumpers are ignored while the
transmitter holds the gate. With no transmitter, nothing changes.

Authority is granted only when the link is fresh, every channel is inside the
valid pulse band, it has held continuously for `rc_link_hold_sec`, and the
switch has been seen at middle once since the grant. Any one of those failing
revokes it immediately and hands the gate back to the bumpers.

**Confirm on the bench before enabling.** Which physical switch lands on channel
6 depends on the transmitter's channel assignment, up and down may be mirrored
from what this assumes, and a receiver configured to emit failsafe values with
the transmitter off would look like a live link. Wheels off the ground.

**Mapping.** The mapping speed limit applies to the controller and the student
library. The transmitter drives the Teensy directly and is not limited, so
switch it to slow mode before mapping.

## Speed Cap

| | |
|---|---|
| Default | off (`speed_cap` 1.0) |
| Change | `speed_cap` in the car profile's `params/throttle.yaml`; restart teleop |
| Revert | remove the key, restart teleop |
| Safe path | any |

`throttle_node` clips speed to `speed_cap` for the controller, the student
library, and every other source, at all times. Unlike `max_speed_forward`,
it clips instead of scaling, so a command below the cap drives as before.
With the field firmware (4.0 m/s ceiling), 0.15 holds the car to about
1.0 m/s. While mapping, the lower of `speed_cap` and `mapping_speed_cap`
applies.

## Battery Guard

| | |
|---|---|
| Default | `config/battery.yaml`: 4700 mAh usable, floor 3.55 V per cell (7.1 V on 2S), warning at 15 min left, shutdown at 5 min left, 30 mOhm load correction above 2.3 A |
| Change | `params/battery.yaml` in the car profile, under `battery_guard: ros__parameters:`; then `racecar service restart battery-guard` |
| Revert | remove the key, restart the guard |
| Safe path | any |

Keys:

- `capacity_mah`: charge usable down to the curve's empty point (7.0 V on
  2S). The guard measures the battery in the car as it runs and moves
  toward that value (`learn_*` keys), so this is the starting point.
- `cells`: 0 reads the count from the first voltage; a number forces it.
- `curve_mv`, `curve_pct`, `curve_cells`: charge left against voltage under
  load. The PIT firmware's LED charge bar uses the same table.
- `r_internal_ohm`, `curve_amps`: each reading is raised by
  `r_internal_ohm` times its current above `curve_amps`, the current the
  curve was measured at. Without it, driving reads as charge used and the
  warning comes early. `python3 scripts/battery_curve.py` on a guard log
  fits the drop per amp for another battery.
- `floor_cell_volts`: the countdown starts here whatever the estimate
  says. Higher leaves more margin for the voltage dip while driving.
- `warn_min`, `shutdown_min`, `shutdown_enabled`: minutes left for the
  warning and for the estimate countdown; with `shutdown_enabled: false`
  the estimate only warns.

A lower floor or a disabled guard lets the battery run below its safe
voltage and the Pi brown out.

### Low-Battery Shutdown

`racecar-battery-guard.service` watches the battery from boot and turns the
car off safely before the battery runs flat. It runs on its own, apart from
teleop.

| When | What happens |
|---|---|
| 15 minutes left | A red line on every terminal and in the tmux status bar: "Low battery: 14 min left. Charge or swap the battery." A banner on 8080 and every app page. LOW, BATT, and "!" on the dot matrix. The LED strip flashes orange, then red. |
| 5 minutes left | The same 60 s countdown, with Cancel shutdown on 8080 (once per boot). It also stops on its own when the time left climbs back above 10 minutes for 10 s. |
| Battery at 7.1 V (3.55 V per cell) | A 60 s countdown: "Shutting down in 30 s." on terminals and pages, the seconds left on the dot matrix from 20 s, faster LED flashing. |
| 0 s | "Turning the car off now. Turn off the power switch." SHUT and DOWN on the dot matrix. The guard stops a `racecar log` recording, the driving apps, autonomy (saving a map being built), and teleop, then powers off. |

To see the dot matrix and LED strip sequence without shutting down, run
`python3 scripts/battery_display.py --preview` from the driver folder
(about 70 s).

After a shutdown, turn off the power switch. The PIT board and the halted Pi
still draw about 100 to 200 mA until the switch is off, so the battery keeps
draining. Do not leave the car unattended on battery.

The time left comes from a measured discharge curve of the Gens ace 5000 mAh
2S battery and the current over the last 5 minutes. The PIT firmware's LED
charge bar uses the same curve. The guard reads the cell count at boot and
measures the capacity of the battery in the car as it runs. A sudden drop
the current cannot explain, such as a sagging bench supply, does not count
toward that measurement. The curve was
measured with the car idling; while driving, the guard adds back the
voltage sag for the current above idle (30 mOhm times the extra amps), so
time left holds steady between driving and standing. Tested on full
batteries idle (115 to 121 min) and driving (67 min): within 3 minutes of
the actual time at the 15 and 5 minute marks.

- Status: `/battery/estimate` (`diagnostic_msgs/DiagnosticStatus`, latched,
  1 Hz). `journalctl -u racecar-battery-guard -f` shows the warning,
  countdown, and each shutdown step.
- Log: `<data root>/health/battery/<start>_guard.csv`, one line a second,
  saved line by line.
- Analysis: `python3 scripts/battery_curve.py <log> [<log> ...]` reports
  charge used, capacity, the voltage drop per amp, the curve against the
  charge actually left, and the time-left estimate replayed over the log.
- Settings: `config/battery.yaml`; see [Battery guard](#battery-guard).
- Bench test without powering off: stop the service, run
  `python3 scripts/battery_guard.py --dry-run --floor-cell-volts 4.3` from the
  driver folder, then start the service again. The countdown starts about
  25 s in and the shutdown steps are logged, not run.

## Terminal Access from the LAN

| | |
|---|---|
| Default | logins to the terminal app (port 8086) only from the car's access point |
| Change | `terminal: {allow_lan: true}` in the car profile's `car.yaml`; then `racecar service stop terminal` and open the Terminal tile |
| Revert | remove the key, stop the app, open it again |
| Safe path | any |

The login sends the racecar password over plain HTTP. On the access point,
WPA2 protects it; on a shared LAN anyone on that network can read it. Turn
this on only on a network you trust.

## Golden Image Preparation

Before capturing an image from a car, strip the per-unit identity:

```sh
racecar setup networking --reset     # AP connection and saved car ID
nmcli connection delete <ssid>       # any saved WiFi client profiles
```

Saved client profiles hold credentials. An enterprise profile keeps an account
name and its password in NetworkManager, and both clone onto every car built
from the image, so delete them before capture.

Per-car calibration and tuning live in the car profile, `~/.config/racecar`.
An image carries one car's values to every clone, so remove the profile's
`params/`, `dashboards/` and `history/` before capture or recalibrate each car. `racecar profile export FILE` saves
it first.

## Calibration Tools

Bias and scale are per-board, so each car needs its own calibration run. The
committed `config/lsm9ds1_cal.yaml`, `config/lsm9ds1_mag_cal.yaml`,
`config/realsense_cal.yaml` and `config/frames.yaml` hold the defaults; a car's
own values go in `params/<name>.yaml` in the [car profile](#car-profile),
which the launch files load after the committed file.

The calibration steps for an operator, the ESC program settings, the ESC
throttle calibration, the per-car speed constants and the car record are in
the handbook: [docs/handbook/calibration.md](handbook/calibration.md).

```sh
racecar calibrate status      # profile path, what is calibrated, when, stored values
racecar calibrate             # every step but dynamics, in order, one guided session
racecar calibrate imu lidar   # chosen steps only
racecar calibrate check       # verify each calibration against the live sensors
racecar calibrate stock       # use the stock values; name steps to set only those
racecar calibrate save        # every value in one file, under the data root's calibration/
racecar calibrate load FILE   # load values from a file; name steps to load only those
racecar calibrate imu --verify  # one step: calibrate, restart teleop, check
```

`--verify` runs one step, restarts teleop so the nodes load the new values,
then runs the step's check. After a failed check it asks what to do: repeat
the failed runs (one odometry scale, or only the failed steering commands),
check again, keep the previous values, or use the new ones. Stopping puts the
previous values back. `racecar calibrate stock` writes the stock values
(`config/calibration_stock.yaml`, from the reference car) for `lidar`,
`camera`, `odom`, `steering`, and `dynamics`. The IMUs and the magnetometer
have none, because their offsets differ from chip to chip. Each value is also compared with its
expected range (`config/calibration_expected.yaml`, from the reference car
and each sensor's physical limits): a value outside it is refused before
anything is written, in every mode. The last check result of each step is
kept in `car.yaml` under `calibration:`.

The Calibration page of the Car Profile app (`/calibration`) runs the same:
open a step, compare the car's values with the stock ones, then press
Calibrate, Check, or Use stock values. Follow the instructions in the panel
and answer with its buttons. The panel shows the stage, the time and samples left, how still
the car is while an IMU pose records, each value against its expected range,
the check, and a plot of the run. A tile turns green once its calibration is
checked. A new write to one step does not change the state of another.
Stock values turn green too once their check passes; `dynamics` has no check
and turns green at once.

All values lists every stored value beside the stock ones, saves them on the
car, downloads them, and loads a file from the car or the browser's computer.
A file can be a saved one, the stock table, or a file from the profile's
`params/` or `history/`. Before anything is written, the page shows each step's
values beside the car's. It refuses a step with a missing or unreadable value
or one outside `config/calibration_expected.yaml`. Another car's IMU and
magnetometer values start unselected. A loaded step reads "Not checked" until
its check passes.

Car prep is three commands: `racecar calibrate`, a teleop restart (offered at
the end), then `racecar calibrate check`. At each check's prompt, Enter runs
it, `s` skips it, `b` goes back to the previous check, and `q` stops. A summary at the end lists every criterion of every check with the
measured value, the limit, and PASS, WARN, or FAIL (green, yellow, red on a
terminal, as in `racecar status`; `NO_COLOR` turns it off), with what to do
under each WARN or FAIL; steps skipped or not reached are listed too. The command exits 1
if any check failed. One line per prompt on stdin scripts the whole run.

| Check | Car position | Passes when |
|---|---|---|
| `imu` | Still and level, 3 s | `/imu/lsm9ds1` gravity within 1% of 9.807 m/s^2; gyro under 0.01 rad/s |
| `mag` | One full turn flat on the floor, 25 s, away from large metal | `/mag` traces a circle centered on the turning axis (within 10% of its radius) and round to 5%. Field strength outside 20 to 70 uT is a WARN: a uniform scale error leaves a compass heading unchanged (see docs/troubleshooting.md on `imu.mag_scale`). `/mag/raw` is fitted the same way for contrast |
| `realsense` | Still and level, 3 s | the stored calibration applied to `/imu/realsense` gives gravity within 1%, gyro under 0.01 rad/s |
| `lidar` | Driven forward and back about 1.3 m, parked 2 s before, between, and after | the lidar yaw from the direction of travel within 0.5 deg of `laser_yaw_deg` (warn to 1); each scan match under 30 mm RMS with at least 30% of points matched |
| `odom` | Driven 2 circles and stopped anywhere near the start, then driven straight toward a wall and stopped anywhere short of it; parked 2 s before and after each run | `/odom/integrated` heading within 1% of the lidar's (warn to 3%); distance within 2% of the lidar's (warn to 5%); each scan match under 30 mm RMS with at least 30% of points matched; the scales `pit_node` runs with match `params/odom.yaml` |
| `camera` | On its wheels on a flat floor, 2 m clear ahead; camera on | pitch and roll within 0.5 deg and the case height within 5 mm of `params/frames.yaml` |
| `steering` | Forward/reverse pairs at steering 0 and +/-0.5 from one placement | heading drift at 0 within 5 deg/m (warn to 10); the +/-0.5 legs within 10% (warn to 20%) of `params/steering_table.yaml`; the trim `throttle_node` runs with matches `params/throttle.yaml` |

`racecar calibrate` runs the tools in `scripts/calibration/` in this order:
the hand-held steps first (`imu`, `mag`, `realsense`), then `lidar`, `camera`,
`odom` and `steering` with the car on the floor. `dynamics` measures the car for the
simulator and runs only when named (`racecar calibrate dynamics`); it has no
check.
Each step can be run, skipped (`s`), or gone back from (`b`, to run the previous
step again) at its prompt. Within a tool, every run, pose, or axis offers `b`
the same way to redo the previous one (after releasing RB too early, or
hitting something), and a run that was stopped or failed its measurement is
offered again. At the end it
prints old and new values and offers to restart teleop so the nodes load
them. Run on their own, the tools print the file written and the restart
command instead. Teleop must be running, since the tools read its topics. The tools
also run on their own:

```sh
ros2 run racecar_neo_ros2_driver calibrate_imu.py         # LSM9DS1 accel bias + scale, gyro bias
ros2 run racecar_neo_ros2_driver calibrate_mag.py         # LSM9DS1 hard/soft iron
ros2 run racecar_neo_ros2_driver calibrate_realsense_imu.py   # D435i accel bias + scale, gyro bias
ros2 run racecar_neo_ros2_driver calibrate_lidar.py       # lidar yaw from the direction of travel; the car drives itself while RB is held
ros2 run racecar_neo_ros2_driver calibrate_camera.py      # RealSense mount pitch, roll and height from the floor
ros2 run racecar_neo_ros2_driver calibrate_odom.py        # odometry against the lidar: circles, then a straight run
ros2 run racecar_neo_ros2_driver calibrate_steering.py    # steering trim and curvature table against the lidar; the car drives itself while RB is held
ros2 run racecar_neo_ros2_driver calibrate_dynamics.py    # simulator dynamics; the car drives itself while RB is held
racecar service restart teleop                            # nodes read the values at start
```

| Utility | Reads | Writes | Consumed by |
|---|---|---|---|
| `calibrate_imu.py` | `/imu/lsm9ds1/raw` | `params/lsm9ds1_cal.yaml` | `pit_node` |
| `calibrate_mag.py` | `/mag/raw` | `params/lsm9ds1_mag_cal.yaml` | `pit_node` |
| `calibrate_realsense_imu.py` | `/imu/realsense` | `params/realsense_cal.yaml` | `imu_fusion_node` |
| `calibrate_lidar.py` | `/scan`, `/odom/integrated`, `/motor` (recorded); `/joy` (RB) | `params/frames.yaml` (`laser_yaw_deg`) | `frames.launch.py` |
| `calibrate_camera.py` | `/camera/depth`, `/camera/depth/camera_info`, `/camera/accel/sample`, `/tf` | `params/frames.yaml` (`camera_pitch_deg`, `camera_roll_deg`, `camera_bottom_z_mm`) | `frames.launch.py` |
| `calibrate_odom.py` | `/imu/lsm9ds1`, `/odom/integrated`, `/scan` | `params/odom.yaml` (`odometry.yaw_rate_scale`, `odometry.speed_scale`) | `pit_node` |
| `calibrate_steering.py` | `/scan`, `/odom/integrated`, `/motor` (recorded); `/joy` (RB) | `params/throttle.yaml` (`steering_trim`), `params/steering_table.yaml` | `throttle_node`; `racecar_neo_ros2_driver.steering` |
| `calibrate_dynamics.py` | `/scan`, `/imu/lsm9ds1`, `/odom/integrated`, `/motor`, plus `/encoder/speed`, `/odom`, `/mux_out`, `/imu/fused`, `/battery/voltage`, `/tf` (recorded); `/joy` (RB) | `params/dynamics.yaml` | the simulator (no node reads it) |

Each utility writes the file to the car profile; launch reads it at start,
so a teleop restart applies it with no rebuild. A replaced file is kept under
`history/`. It writes nothing and exits non-zero when the fit fails or it has too little
data.

`calibrate_lidar.py` measures the lidar yaw from the direction the car
travels. From each of three placements the car drives itself while RB is
held: forward 2 s, a pause, then back 2 s, with scans at rest before,
between, and after. `base_link` moves without sideslip, so its chord points
the way `/odom/integrated` says it went (the gyro heading along the path,
which also covers a path whose curvature changes); the scan match gives the
laser's motion in its own frame, and the one laser yaw that lines the two up
is the estimate. Forward legs scatter about 0.14 deg; reverse legs scatter
four times as much (reversing with front steering wanders), so they return
the car and are reported but not counted. The mean of the forward legs is
written as `laser_yaw_deg` when its standard error is 0.15 deg or less;
otherwise the tool asks for another placement, up to six. A leg that does
not move (no reverse from rest, or RB released) is reported. `--analyze
BAG ...` recomputes from recorded placements and writes the same way.
`--check` drives one placement and passes
within 0.5 deg of the configured yaw (warns to 1). `--wall` keeps the older
method: the car squared by hand to a flat wall 0.5 to 2 m ahead (both front
wheel centers the same distance from it), a line fit that should be
perpendicular to x in `base_link`; hand squaring is good to about 1 deg.
`--wall --check` reports that fit without writing, and `--wall-distance-mm`
takes a taped distance from `base_link` to the wall and reports the lidar x
error it implies.

`calibrate_odom.py` has two steps, each skippable, and uses the lidar as the
reference. Each run starts and ends with the car parked for 2 s while the
tool records a scan; scan matching (`scripts/calibration/scan_match.py`,
point-to-line ICP) gives the car's true motion between the two scans, so the
car may stop anywhere. Gyro scale: the car drives 3 circles and stops near
the start. The scan match gives the heading change modulo one turn and the
gyro gives the whole-turn count. A scale outside 0.8 to 1.25 is refused,
since it means `imu.gyro_scale` is wrong (a deg/s-for-rad/s mix-up reads
57x). Speed scale: the car drives at least 2 m straight toward a wall or
furniture 3 to 5 m away. Both steps compare `/odom/integrated` with the
lidar too, and warn when the odometry disagrees with the gyro it integrates.
The scene must stay still between the two scans, and a room works better
than a long corridor. Each step keeps the other's value in
`params/odom.yaml`.

`calibrate_camera.py` measures how the RealSense sits on the car; the lens
and depth calibration is the camera's own, from the factory. With the car on
its wheels on a flat floor, clear 2 m ahead, it fits a plane to the floor in
about 3 s of depth and expresses it at the tripod screw, where the URDF
rotates the camera: the plane's tilt gives `camera_pitch_deg` and
`camera_roll_deg`, its distance `camera_bottom_z_mm`. Yaw keeps its value.
The camera's accelerometer is a cross-check: a difference over 1 deg from the
floor names an unlevel floor or the RealSense IMU calibration. `--check`
passes within 0.5 deg and 5 mm of the file. The camera feature must be on.

`calibrate_steering.py` sets the steering trim, the offset `throttle_node`
adds to every steering command so the car drives straight at steering 0, and
measures the command-to-curvature table. It drives by itself while RB is
held, one pair of legs per steering command at speed 0.25: forward on an
arc, then backing up about the same distance at the same steering, so the
car ends near where it started. Straight first, then the left commands
(0.125, 0.25, 0.375, 0.5, 0.75, 1.0), then the same to the right, in about 3
by 3 m of clear floor. Every run is driven first; between runs you can drive
the car back to its mark with the controller (LB). Then every run is
analyzed, one progress line each, and the runs that could not be measured
are offered to drive again (or `s` finishes without them; the table needs
full lock on both sides). Backing up at tight steering the wheels slip at
the start, so a reverse leg's lidar distance may be well under the
encoder's; the curvature comes from the lidar alone. In each leg
the wheels are set with the car still and the steering never changes, so the
car moves on one arc; the lidar scans at rest before and after give its chord
and heading change, and curvature = 2 sin(heading / 2) / chord per meter
traveled, positive to the left in both directions, with no encoder distance.

The forward legs give the table, written to `params/steering_table.yaml`
(`steering_table.command`, `steering_table.curvature_per_m`, under `/**` so
any node can load it; `racecar_neo_ros2_driver/steering.py` reads it and
converts either way). The reverse legs are written as
`steering_table.curvature_per_m_reverse` only when one differs from forward
by more than 10%. `--fast` adds pairs at speed 0.5 for +/-0.5 and +/-1.0 and
reports how much the curvature changes with speed. The table is refused when the
curvature does not rise with the command, and it is stored in the terms of
the trim written with it. The command that drives straight is the
zero of a line through the runs up to +/-0.25 (at +/-0.5 the curvature
already flattens toward full lock), so no single run decides it. The runs are
kept in `cache/steering_runs.json` under the data root, and `--redo COMMAND`
drives only the named commands again. The new trim is the old one
plus that command; a change under 0.01 (about 5 us of servo pulse, below what
the servo resolves) is not written, and beyond +/-0.2 is refused. It also
prints the command-to-curvature table (radius and bicycle wheel angle per
command). The same runs give the encoder's over-read in turns: with no center
differential the encoder reads the mean of the rear and front axle speeds,
k (1/cos delta - 1) too high, delta the bicycle steering angle. The step fits
k (0.5 for a locked center shaft) against its own straight runs and prints
it; it does not write it. With `odometry.turn_gain` set to k in
`params/odom.yaml`, `pit_node` divides the encoder speed by
1 + k (1/cos delta - 1), with delta from the gyro (atan(wheelbase x yaw
rate / speed), `odometry.wheelbase_m`), above 0.1 m/s. The default 0 turns
the correction off.
`--check` drives the pairs at 0 and +/-0.5: the +/-0.5 legs must match the
table within 10% (warn to 20%), and the drift at 0 within 5 deg/m passes.
Servo and linkage play alone moves the drift by about 3 deg/m (one standard
deviation) between runs. Up to 10 deg/m warns; recalibrate only if it stays.
Beyond 10 deg/m fails as a mechanical fault (servo horn or linkage). The trim `throttle_node` runs with must match the file.

`calibrate_dynamics.py` measures the car for the simulator. It drives nine
fixed runs by itself while RB is held, and releasing RB while it drives stops
the car: straight at speed 0.25, 0.5, 0.75 and 1.0, reverse at 0.25, 0.5 and
1.0 (about 3.5 m of clear floor; reverse keys end in `rev025`, `rev05`,
`rev10`, with a negative steady speed), then right-turn and left-turn circles at full lock at 0.25, each after 0.8 s
straight (about 2.3 by 1.6 m of clear floor). Each run is recorded with
`ros2 bag` under the `racecar log` directory and analyzed: steady speed, time
to 90% of it, and stop distance and time after the command goes to 0 (from
`/odom/integrated`, checked against the lidar between the rest scans; the bag
also holds `/encoder/speed`, `/odom`, `/mux_out`, `/imu/fused`,
`/battery/voltage` and `/tf` for fitting the whole rise and stop); the
rear-axle turning radius per side from chained lidar scan matches, the
Ackermann inner and outer wheel angles (230 mm wheelbase, 178 mm track), the
outer front tire track diameter, and the encoder's over-read in turns; and the
center-to-lock steering time per side from the yaw rate, an upper bound on
the servo, summed for lock to lock. Speeds are normalized commands; their m/s
depends on the firmware ceiling (`config/throttle.yaml`). `--analyze BAG ...`
re-analyzes recorded runs.

`calibrate_imu.py` and `calibrate_realsense_imu.py` walk a 6-position sequence
(each axis up and down). For each accelerometer axis, the readings up and down
give its bias, (up + down) / 2, and its scale, 2 g / (up - down); the node
applies (raw - bias) * scale. A position held wrong shows as a scale outside
0.8 to 1.25, and the tool refuses to write. `calibrate_mag.py` needs rotation about
all three axes and fits an ellipsoid, then plots raw against corrected samples
so you can confirm the sphere closed up.

The values live in the car profile, so a driver update or re-clone keeps
them. Before a fresh image or SD card swap, save them with
`racecar profile export FILE`; see [Car profile](#car-profile).

A car that has never been calibrated runs with zero bias, unit scales and an
identity soft-iron matrix, and nothing is logged to say so. On every new car,
run the full `racecar calibrate`, restart teleop, then run
`racecar calibrate check`. ROS ignores a parameter file whose top-level key
names no running node, without warning; if a calibration appears to have no
effect, check that the key matches the node the launch file starts.

## Health Check Internals

`racecar check` (`scripts/racecar_check.py`, rules in
`racecar_neo_ros2_driver/readiness.py`) runs the parked checks with the car
still, in about 5 seconds: every required calibration done and no failed
check, the IMU at rest (gyro mean under 0.01 rad/s, failing at the
odometry's 2 deg/s stopped gate; gravity within 1%), the odometry holding
still, the lidar's rate and valid share, the board and camera rates from
`/diagnostics`, teleop, and the battery guard's level. `--all` adds
`racecar health power`, `link` and `nvme`. `racecar check drive`
(`scripts/calibration/drive_check.py`) is a short drive with RB held that
rates the odometry and steering values against the lidar; it runs only by
name. Each row that is not OK names
its repair. Results go to `checks/last.json` under the data root, merged
with the checks not run. The Car Profile Checks page (`/checks`) shows every
check by category with its age, grays out a result from before the last restart
or calibration, and runs each one, shake and poke included.

`racecar health` (`scripts/health.py`) checks the power supply and the data
drive over time and saves a report. `racecar status` takes one reading of
each; `racecar health` samples and tests.

```sh
racecar health          # power, link, then nvme
racecar health power    # the Pi's 5 V input for 30 s, throttling, the battery
racecar health link     # the Teensy UART link for 30 s
racecar health nvme     # the data drive: mount, speed, SMART, kernel log
racecar health shake    # shake the car on each axis and tap the deck
racecar health poke     # press and wiggle each connector, one at a time
```

| Step | Checks | FAIL when |
|---|---|---|
| `power` | EXT5V (the Pi's 5 V input) about 140 times a second for 30 s: min, mean, share under 4.75 V; throttle bits before and after; the PMIC under-voltage alarm; the ARM clock; battery voltage and current from `/battery/state` | any sample under 4.75 V; throttling now or during the run; the battery under the guard's floor (3.55 V per cell) |
| `link` | `pit_node`'s Teensy link report for 30 s: frame rate (200 Hz), longest gap, lost frames, CRC failures, skipped bytes, reconnects, Teensy resets, and the totals since teleop started | a gap over 50 ms; a CRC failure, a reconnect, or a Teensy reset during the sample |
| `nvme` | drive on PCIe, mounted at `/mnt/nvme`, the data root on it; a 256 MB write and read back that bypasses the page cache, with MB/s; free space; SMART temperature, wear, media errors, and unsafe shutdowns (a count; the switch makes one); NVMe and PCIe errors in this boot's kernel log | no drive; not mounted; the data root on the SD card; a read-back mismatch; SMART critical warning or media errors; any kernel log error except a late answer ("completion polled"), which warns |

`shake` and `poke` look for a loose contact. Each prompts one step at a
time; Enter starts the step, and it runs for a fixed time (10 s for shake, 5 s
for poke) after a 5 s still step that sets the normal sensor rates. Teleop must
be running. During every step they watch:

| Watch | A fault |
|---|---|
| 5 V input | a sample under 4.75 V |
| Throttling | a throttle bit not set at the start |
| Kernel log | a USB disconnect or reset, under-voltage, an NVMe or PCIe error |
| Data root | a 4 KB write that fails or takes over 1 s (one a second) |
| PIT link | over 50 ms between `/imu/lsm9ds1` stamps (5 ms apart normally); a CRC failure, reconnect, or Teensy reset in `pit_node`'s link report |
| Sensor rates | `/scan` (2 s bins) or a RealSense stream under half its still rate |

A step with a fault FAILs and names it. A late NVMe answer ("completion polled")
only WARNs, in its own row. The report adds an events table with
the time, step, and line of each one. Shake asks you to hold the car with its
wheels off the ground; poke wants it on a stand with the top deck off. The
connectors are in `config/health.yaml`; a car with other wiring puts its own
`poke:` list in the car profile as `params/health.yaml`, which replaces it.

Under 4.85 V, sticky throttle bits from earlier in the boot, a slow drive
(under 100 MB/s write or 150 MB/s read), a lost Teensy frame, skipped bytes,
or a frame rate more than 2.5% off 200 Hz warn.
The battery row needs teleop running; without it the row is skipped.

Each run writes `report.md`, `report.json`, and `samples.csv` (every EXT5V
sample) to `health/<time>/` under the data root. The exit code is 1 when a
check fails.

`pit_node` counts the Teensy link while it runs and reports it on
`/diagnostics` once a second (`pit: teensy link`): frames, the frame rate,
lost frames (from gaps in the Teensy's own timestamps), the longest gap, CRC
failures, bytes skipped while finding a frame, reconnects, and Teensy
resets. `racecar status` has a `teensy link` row from it, and the 8080 Link
chip shows it: yellow for a minute after a lost frame, CRC failure,
reconnect, or reset, red with no report.

`pit_node` also asks the Teensy for its firmware info when it starts, after
a Teensy reset, and once a minute. The 8080 Firmware chip and the `racecar
status` `teensy firmware` row show the version, label, and commit, and the
battery voltage dips the firmware counted since boot with the lowest
voltage.

The firmware stops the motor when it stalls under load: throttle to neutral
until the throttle returns to neutral, then a 2 s cooldown; 3 trips within 60
s lock the motor out for 30 s. The 8080 Stall chip and the `racecar status`
`stall protection` row show the state: yellow when tripped or cooling down,
red during a lockout. While the throttle is held, a banner on every page the
car serves says so and counts down the cooldown or lockout. `/pit/stall`
carries each change. They turn yellow
for a test build (open-loop PWM or ESC calibration), a build with
uncommitted changes, or firmware too old to answer (before 0.9.0). The full
reply is on `/pit/firmware`.

`racecar status` has `ext5v` and `nvme` rows: one EXT5V reading, and the
drive's temperature, wear, and media errors. SMART needs root; setup installs
`/etc/sudoers.d/racecar-nvme` (`scripts/sudoers.d-racecar-nvme`), which allows
`nvme smart-log -o json /dev/nvme0` without a password and nothing else.

On the 8080 home page, the Power chip shows the 5 V input, read once a second
while a page is open, and the lowest reading since the page opened. It warns
under 4.85 V or after a dip earlier in the boot, and turns red under 4.75 V or
on under-voltage now. The Data chip adds the drive's temperature (warns at 70
C, red at 80 C).

## Setup Phases

Fourteen phases, all under `scripts/`:

1. **`setup_ros2.sh`**: ROS2 Jazzy apt repo + message/driver packages (`xacro` and `robot_state_publisher` for the frame tree, slam_toolbox, Nav2 AMCL and map server), `nvme-cli` and `gdisk` for `racecar disk`
2. **`setup_dev_tools.sh`**: build tools, Python hardware libs (`smbus` / `serial` / `spidev`), Pi tools and services the car relies on (`raspi-config`, `rpi-eeprom`, `vcgencmd`, NetworkManager, avahi, polkit, matplotlib), and the pinned linters (`ruff`, `black`, `mypy`) per-user
3. **`setup_user_env.sh`**: joins `dialout` / `i2c` / `spi` / `gpio` / `video` groups; installs the polkit rules in `scripts/polkit/` (NetworkManager for `racecar wifi`, the autonomy unit for `racecar map`, the lab dashboards for the apps page, the teleop restart for Features, restarts of the dashboard, map viewer and battery guard after an update); sources ROS2 + the `racecar` shell tool in `.bashrc` and puts `~/.local/bin` on `PATH`
4. **`setup_raspi_config.sh`**: boot-level configuration: enable I2C, enable SPI, disable serial console (frees the GPIO UART / `ttyAMA0` for the NEO-PIT link; edits the kernel command line file named by `cmdline=` and `os_prefix=` in `config.txt`, and only reports it when that file is absent, as on a car booted from the NVMe), `usb_max_current_enable=1`, enable RTC backup-cell trickle charging (`RTC_VCHG_UV=0` turns it off; see [RTC backup cell](#rtc-trickle-charging)), and reconcile the bootloader EEPROM (`RACECAR_EEPROM=0` skips it; see [Bootloader EEPROM](#bootloader-eeprom))
5. **`setup_udev.sh`**: installs `/etc/udev/rules.d/99-racecar.rules` (stable `/dev/neo-pit-pcb`, `/dev/lidar`)
6. **`setup_dotmatrix.sh`**: `pip install --user luma.led_matrix` (pinned), the font source for the `dotmatrix_node` rasterizer
7. **`setup_coral.sh`**: installs `libedgetpu1-std`, `tflite_runtime`, `pycoral` from vendored `depend/` artifacts; on a Pi 5, also the M.2 card's gasket DKMS driver and the `coral-msi` overlay, so a card fitted after setup works (reboot required)
8. **`setup_realsense.sh`**: installs `realsense2_camera` with the RealSense library it was built against (apt; `racecar status` warns on a mismatch) + the Pi 5 IMU IIO permission fix (script, udev rule, boot service)
9. **`setup_workspace.sh`**: clones `sllidar_ros2` at a pinned commit and runs `colcon build --symlink-install`; `setup_all.sh` then runs `racecar profile migrate` (see [Car profile](#car-profile))
10. **`setup_jupyter.sh`**: `pip install --user jupyterlab` and the library's notebook packages (pinned), creates `~/jupyter_ws/`, links `~/jupyter_ws/data` and `~/jupyter_ws/maps` to the [data root](apps.md#car-data), and installs the [student library and labs](apps.md#student-library-and-labs)
11. **`setup_services.sh`**: installs and enables the core systemd units (`racecar-{data,teleop,watchdog,dashboard,jupyter,mapview,profile,files,battery-guard}.service`), installs the units of autonomy, Terminal, Planner, Data Capture, Data Review and Sim Link disabled, and installs `/etc/profile.d/racecar-data.sh`
12. **`setup_dashboards.sh`**: installs a stopped, disabled `racecar-*` unit for each lab dashboard listed in `config/apps.yaml` and removes units left by retired dashboards (`RACECAR_DASHBOARDS=0` skips it)
13. **`setup_browser.sh`**: the Browser app: Xvfb, x11vnc, noVNC, websockify, and Firefox from Mozilla's APT repository
14. **`setup_web.sh`**: the nginx site that serves every app by name on port 80

A failed phase stops the run and prints the command that resumes there:

```bash
bash scripts/setup_all.sh --from 5      # start at phase 5
bash scripts/setup_all.sh --skip 7,8    # leave out phases 7 and 8
```

Individual phase scripts can be run on their own to re-do or skip steps (e.g. `racecar setup networking` for just the networking phase, `racecar setup services` to reinstall the core units, or `bash scripts/setup_udev.sh` to reinstall the udev rules after a hardware swap).

## Manual Build and Launch

If you'd rather not use the shell tool:

```sh
cd ~/ros2_ws
colcon build --packages-select racecar_neo_ros2_driver --symlink-install
source install/setup.bash
```

```sh
racecar teleop                          # or: ros2 launch racecar_neo_ros2_driver teleop.launch.py
racecar launch realsense                # individual nodes too: RealSense D435i (color + depth + IMU)
racecar launch imu_fusion
racecar launch lidar
racecar launch edgetpu
racecar launch dotmatrix
racecar launch autonomy                 # SLAM beside teleop: mapping by default
racecar launch autonomy mode:=localization map:=NAME   # on maps/NAME in the data root; localizer:=slam_toolbox, pose:=x,y,yaw
```

`autonomy.launch.py` needs teleop running.

RealSense topics, profiles, and known issues: see [docs/specifics/realsense_topics.md](specifics/realsense_topics.md).

For boot-time startup, see [scripts/](../scripts/) for the systemd units and `setup_all.sh`.

Tab completion is registered for subcommands; `racecar launch <TAB>` discovers launch files dynamically, `racecar service <TAB>` offers actions, etc.

The dot matrix self-test is `scripts/dmatrix_patterns.py`. It publishes patterns to `/dotmatrix/pixels`, so `dotmatrix_node` must be running:

```sh
racecar launch dotmatrix                                    # in another shell
python3 ~/ros2_ws/src/racecar_neo_ros2_driver/scripts/dmatrix_patterns.py all
```

Patterns: `all` (default), `checkerboard`, `all-on`, `sweep`, `module-id`, `font`.

## Handbook Build

`docs/handbook/` is the operator handbook: installation, health checks,
calibration, and upgrades, one step at a time. The pages are Markdown in a
small subset that `scripts/handbook.py` renders with no dependencies.

```sh
racecar handbook build          # static HTML in handbook/ under the data root
racecar handbook build DIR      # static HTML in DIR
```

The build refuses a page with Markdown outside the subset (raw HTML, block
quotes, headings past `####`). A heading ending in `{#id}` keeps that anchor
when its text changes; the installation steps use the `racecar setup car`
step names.

## Linters

`racecar lint` runs three checks from the package source root and exits non-zero if any fails:

| Tool | Checks | Scope |
|---|---|---|
| `ruff check` | pycodestyle, pyflakes, bugbear, comprehensions, quotes, pyupgrade | whole package |
| `black --check` | formatting (99 columns, single quotes kept) | whole package |
| `mypy` | types; every function signature must be annotated | `racecar_neo_ros2_driver/`, `launch/`, `scripts/` |

Settings live in `pyproject.toml`; `scripts/dashboards/` and the colcon `build/`, `install/`, `log/` trees are excluded. `setup_dev_tools.sh` installs pinned versions per-user into `~/.local/bin`, and `setup_user_env.sh` puts that directory on `PATH`. To reformat rather than check, run `black .` from the package root.

`racecar test` still runs `ament_flake8` and `ament_pep257` (`test/test_flake8.py`, `test/test_pep257.py`), which own import order and docstring style.
