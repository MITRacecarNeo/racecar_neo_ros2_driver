# Advanced settings

Settings where the shipped default differs from what an advanced user may
want. Defaults are chosen for a classroom fleet: predictable, recoverable in
the field, and safe for someone who has not read this file. Everything here is
reversible with one command.

Each table's "Safe path" row names the access path to use when changing the
setting cuts your current connection.

## Contents

- [Ethernet addressing](#ethernet-addressing)
- [Desktop session](#desktop-session)
- [WiFi client](#wifi-client)
- [ROS discovery scope](#ros-discovery-scope)
- [Access point identity](#access-point-identity)
- [RTC trickle charging](#rtc-trickle-charging)
- [Bootloader EEPROM](#bootloader-eeprom)
- [Per-car parameters](#per-car-parameters)
- [Foxglove bridge](#foxglove-bridge)
- [Simulator link](#simulator-link)
- [Mapping limits](#mapping-limits)
- [Speed cap](#speed-cap)
- [Battery guard](#battery-guard)
- [Terminal access from the LAN](#terminal-access-from-the-lan)
- [Golden image preparation](#golden-image-preparation)

## Ethernet addressing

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

## Desktop session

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

## WiFi client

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

## ROS discovery scope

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

## Access point identity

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

## RTC trickle charging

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

## Bootloader EEPROM

| | |
|---|---|
| Default | `PSU_MAX_CURRENT=5000`, `POWER_OFF_ON_HALT=1`, `BOOT_UART=1`, `BOOT_ORDER=0xf461` |
| Change | `sudo rpi-eeprom-config --edit`; `RACECAR_EEPROM=0` makes later setup runs leave the EEPROM alone |
| Revert | `bash scripts/setup_raspi_config.sh` (writes the four keys back) |
| Safe path | any; applies on the next boot |

`PSU_MAX_CURRENT` is the one that matters. A car fed from a BEC never
negotiates USB-PD, so the firmware assumes a 3 A supply and caps total USB
peripheral current at 600 mA, which is not enough for the RealSense, lidar and
ALFA dongle together.

## Per-car parameters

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
`throttle.yaml`, `steering_table.yaml` and `dynamics.yaml` there; see README
"Sensor calibration". The profile sits outside
the driver folder, so a driver update or re-clone keeps it; `racecar profile
export FILE` saves it for a fresh image. See README "Car profile".

## Foxglove bridge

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

## Simulator link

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

## Mapping limits

| | |
|---|---|
| Default | speed held at the firmware minimum while mapping; steering not limited |
| Change | `mapping_speed_cap` and `mapping_steering_cap` in the car profile's `params/throttle.yaml`; restart teleop |
| Revert | remove the keys, restart teleop |
| Safe path | any |

`throttle_node` applies both while `/autonomy/status` reports mapping, to the
gamepad and the student library; an optional FlySky transmitter goes to the
Teensy directly and is not limited (README, "FlySky transmitter"). `mapping_speed_cap` (0.02) makes every command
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

## Speed cap

| | |
|---|---|
| Default | off (`speed_cap` 1.0) |
| Change | `speed_cap` in the car profile's `params/throttle.yaml`; restart teleop |
| Revert | remove the key, restart teleop |
| Safe path | any |

`throttle_node` clips speed to `speed_cap` for the gamepad, the student
library, and every other source, at all times. Unlike `max_speed_forward`,
it clips instead of scaling, so a command below the cap drives as before.
With the field firmware (4.0 m/s ceiling), 0.15 holds the car to about
1.0 m/s. While mapping, the lower of `speed_cap` and `mapping_speed_cap`
applies.

## Battery guard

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

## Terminal access from the LAN

| | |
|---|---|
| Default | logins to the terminal app (port 8086) only from the car's access point |
| Change | `terminal: {allow_lan: true}` in the car profile's `car.yaml`; then `racecar service stop terminal` and open the Terminal tile |
| Revert | remove the key, stop the app, open it again |
| Safe path | any |

The login sends the racecar password over plain HTTP. On the access point,
WPA2 protects it; on a shared LAN anyone on that network can read it. Turn
this on only on a network you trust.

## Golden image preparation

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
