# Apps

Reference for the home page and the apps on the car. The Mapper and the
Planner are in [navigation.md](navigation.md), and Modules is in
[modules.md](modules.md).

## Contents

- [Home Page](#home-page)
  - [Addresses](#addresses)
  - [App Tiles](#app-tiles)
  - [Driving Source](#driving-source)
  - [Footer](#footer)
  - [Home Shortcut](#home-shortcut)
  - [Features](#features)
  - [Safety Override](#safety-override)
  - [Battery](#battery)
  - [Shut Down](#shut-down)
  - [Overview](#overview)
  - [System Status](#system-status)
- [App Table](#app-table)
- [Dashboards](#dashboards)
- [Car Profile](#car-profile)
- [JupyterLab](#jupyterlab)
  - [Student Library and Labs](#student-library-and-labs)
- [Files](#files)
- [Connections](#connections)
- [Terminal](#terminal)
- [Browser](#browser)
- [Data Capture](#data-capture)
- [Data Review](#data-review)
- [Sim Link](#sim-link)
- [Bag Recording](#bag-recording)
- [Car Data](#car-data)

## Home Page

Once `racecar-teleop.service` is running, browse to the car with no port:
`http://racecar-neo-0.local/`, or an address such as `http://10.42.0.1/` on
the car's access point. It opens the home page (`/home/`, also
`http://<robot>:8080`). `racecar setup web` ends by loading the home page
through each of these addresses.

### Addresses

Every app has a name address on port 80 as well as its port:
the home page is `/home/`, and the [app table](#app-table) lists the others. The names come from the `path` field of `config/apps.yaml`; `racecar setup web` writes the
nginx site after an app is added.

The apps answer only to the car's own addresses: an IP address, `localhost`,
the car's hostname, and the hostname with `.local`. To reach the car by
another name, such as one in your own DNS, list it in the car profile's
`car.yaml` and restart the car:

```yaml
web_hosts: [lab-car-7.school.edu]
```

### App Tiles

One tile per app, in four groups: Core, Tools, Dashboards and Autonomy. Hover over a tile for what it
does. A white border means the app is running. Safety Override and Shut Down are
actions, not apps, and have a burgundy border.

Car Profile, JupyterLab, Files and the Mapper start at boot. The other apps start
when opened, and Clear Apps can stop them.

- Tap a tile to open the app in a new tab. A stopped app is started
  first, and the tab shows a loading bar until the app is ready. Cancel
  closes that tab without opening the app.
- The driving apps (every Dashboards app, and Modules) and autonomy (mapping
  or localization) drive the car, so only one runs at a time. Opening one while
  another runs asks before closing the other; a map being built is saved
  first. The Mapper and the Autonomy feature ask the same way, and
  `racecar map start`, `load`, and `resume` close the driving apps. The
  Planner drives through localization, so opening it leaves autonomy
  running, and loading a map leaves it open.
- Clear Apps, at the top right, frees the CPU. Click it: every running app that does
  not start at boot gets a red border and a cross. Click such an app to stop it, or
  Clear all to stop them all. Click Clear Apps again or press Escape when done.
- Starting and stopping apps from the page needs the permission rule
  that `scripts/setup_user_env.sh` installs.

### Driving Source

One source drives the car at a time: an app, a mission or goal,
a Drive panel, a calibration drive, or a student program. The header shows
which beside the car's name ("Driving: Planner"), and hides it 2 s after the app
stops the car. `racecar status` has a `driving` row. The driving pages show
"X is driving." while another source drives, and their Drive panels gray out. A driving app
does not open while a program, a `racecar nav` goal or a calibration drives. A student program holds the car
from its start to its end, moving or not; a notebook holds it until its kernel
is shut down. A program started while something else holds the car does not
move it: the safety controller drops its commands.

### Footer

Every page the car serves shows the car (`racecar-neo-0 (Bill)`,
or the hostname alone without a nickname), "racecar OS", the driver
version, and the Teensy firmware version at the bottom of the screen.

### Home Shortcut

On every app page, the R logo in the header goes home. It
closes the tab and leaves the 8080 page in front. A tab opened from a
bookmark loads the 8080 page instead.

### Features

Expand it below the apps. Parts of the car that use the most
CPU; turn off what a lab does not need. A white border means on.

- Camera: color and depth. Line Follow, Marker Follow and Camera Label need it;
  opening one with the camera off asks to turn it on.
- Detections: object detection on the camera image. Turning it on also
  turns on the camera. Car Follow needs it.
- Autonomy: mapping or localization. Off stops it (mapping asks to save
  first). On starts the last run again, or opens the map viewer if there
  is none.

Turning the camera or detections on or off asks first, then restarts
teleop. The car stops for about 15 seconds. A running map or localization
stops first and starts again after. Every boot starts with the camera on
and detections off. Needs the permission rule that
`scripts/setup_user_env.sh` installs.

### Safety Override

The Safety Override tile lets programs and lab
dashboards drive with no controller in hand. It asks first. While it is on,
the tile turns red and:

- A red banner shows on this page and on the driving apps. The dot matrix shows AUTO, and the LED strip flashes amber over
  the battery meter's length.
- Holding LB drives from the controller.
- Any other controller button turns it off.
- Turn off in any banner turns it off.
- It stays on while any of those pages is open. It turns off 2 s after the
  last one closes, or after the phone puts them all in the background.

The car may start moving without warning. Do not leave it unattended.

### Battery

The header shows the battery: time left, and average power
over the last 5 minutes. Click the time to switch between percent left,
time left, and the time the car turns off ("until 12:32"). The page
remembers the choice. Both hide until the battery guard has an estimate,
about 30 s after boot.

- With 15 minutes or less left, a red banner shows on this page and on
  every app page.
- During a shutdown countdown the banner counts down each second.
  Cancel shutdown shows when the countdown came from the time estimate.
  It works once per boot. A countdown at 7.1 V cannot be canceled.

See [Low-battery shutdown](advanced-settings.md#low-battery-shutdown).

### Shut Down

The Shut Down tile shuts the car down safely. It asks first.
It stops a recording, the driving apps, autonomy (saving a map being
built), and teleop, then powers off. Turn off the power switch after the
car is off.

### Overview

Expand it to see the car live: color camera, depth camera,
lidar (seen from above, forward up), IMU rotation rates and encoder speed over
the last 30 s, battery voltage and current over the last 30 minutes, and CPU
temperature and RAM in use over the last 2 hours. Hover or tap a chart to read a value.
The camera tiles start paused; Show camera starts them. The lidar, IMU, and
encoder feeds run only while the section is open.
The 2-hour history starts over when the dashboard service restarts.

### System Status

Expand it at the bottom of the page.

- Basic view: indicators grouped as battery, sensors, compute, actuation, and
  autonomy, each with its name, topic rate in Hz, and a status mark. Hover or
  tap an indicator for details. The LED strip shows Off until a program
  drives it.
- Basic view also has a Data indicator: the data root, NVMe or SD card, and
  free space.
- Advanced view: node cards, health (data drive, RTC backup cell, Pi
  under-voltage alarm),
  topic rates, autonomy, and the watchdog log. Clear log hides the lines so
  far; the log file is kept.
- The header shows "System OK", "Check system", "Low battery", or
  "Shutting down".

The page refreshes every 3 s; Refresh at the bottom updates it at once. Topic
rates are measured only while the page is open, so they read "measuring" for
the first few seconds. Health
refreshes every 60 s, since the cell voltage changes over weeks.

## App Table

| App | Group | Address | Port | Starts |
|---|---|---|---|---|
| Car Profile | Core | `/profile/` | 8088 | at boot |
| JupyterLab | Core | `/jupyter/` | 8888 | at boot |
| Files | Core | `/files/` | 8089 | at boot |
| Terminal | Tools | `/terminal/` | 8086 | when opened |
| Browser | Tools | `/browser/` | 8087 | when opened |
| Camera Label | Tools | `/camlabel/` | 8085 | when opened |
| Data Capture | Tools | `/capture/` | 8091 | when opened |
| Data Review | Tools | `/review/` | 8092 | when opened |
| Sim Link | Tools | `/simlink/` | 8093 | when opened |
| Web Teleop | Dashboards | `/webteleop/` | 8081 | when opened |
| Instructions | Dashboards | `/instructionfollow/` | 8095 | when opened |
| Line Follow | Dashboards | `/linefollow/` | 8082 | when opened |
| Wall Follow | Dashboards | `/wallfollow/` | 8083 | when opened |
| Marker Follow | Dashboards | `/markerfollow/` | 8096 | when opened |
| Car Follow | Dashboards | `/carfollow/` | 8094 | when opened |
| Mapper | Autonomy | `/mapper/` | 8084 | at boot |
| Planner | Autonomy | `/planner/` | 8090 | when opened |
| Modules | Autonomy | `/modules/` | 8097 | when opened |

The address needs no port: `http://<robot>/profile/`.

## Dashboards

Eight browser apps in `scripts/dashboards/`, installed as `racecar-*`
systemd units and opened from the [web dashboard](#home-page). Internals:
[dashboards.md](dashboards.md).

| Dashboard | Port | Reads | Publishes |
|---|---|---|---|
| `webteleop` | 8081 | `/camera/color`, `/camera/depth`, `/scan`, `/odom`, `/edgetpu/inference` | `/drive` |
| `linefollow` | 8082 | `/camera/color`, `/odom` | `/drive` |
| `wallfollow` | 8083 | `/scan`, `/odom` | `/drive` |
| `markerfollow` | 8096 | `/camera/color`, `/scan`, `/odom` | `/drive` |
| `carfollow` | 8094 | `/camera/color`, `/edgetpu/inference`, `/scan`, `/odom` | `/drive`; stores uploaded models in `models/detection/` under the [data root](#car-data) |
| `instructionfollow` | 8095 | `/scan`, `/odom/integrated`, `/mux/state` | `/drive`; stores programs in `programs/` under the [data root](#car-data) |
| `modules` | 8097 | `/camera/color`, `/camera/depth`, `/edgetpu/inference`, `/scan`, `/odom/integrated`, `/joy`, `/mux/state`, `/map`, `/autonomy/pose`, `/autonomy/status`, `/nav/state` | `/drive`, `/nav/command`, `/initialpose`, `/dotmatrix/text`, `/led/pixels`; saves pictures in `datasets/camlabel/`, recordings in `bags/`; stores programs in `programs/` under the [data root](#car-data) |
| `camlabel` | 8085 | `/camera/color` | nothing; saves pictures and labels, sorted into datasets, to `datasets/camlabel/` under the [data root](#car-data) |

Install (also runs as phase 12 of `setup_all.sh`):

```bash
racecar setup dashboards          # install the units, stopped and disabled
```

The install also stops, disables and removes the units of the three retired
dashboards (`eps`, `pursuit`, `smartfollow`) if a car still has them.

`webteleop`, `linefollow`, `wallfollow`, `markerfollow`, `carfollow`, `instructionfollow` and `modules`
publish `/drive`, so only one runs at a time. `camlabel` runs alongside any of them.

Run one:

```bash
racecar service start wallfollow   # stops the other /drive publishers first
racecar service status             # core and dashboards, with URLs
racecar service logs wallfollow
racecar service stop wallfollow
```

**One at a time.** They all publish `/drive`, and a second publisher fights the
mux, so `racecar service start` stops the others before starting the one you
asked for. Units install disabled; `racecar service enable <name>` makes one
survive a reboot, and bare `racecar service enable` covers the core units only.

**Safety.** `mux_node` forwards `/drive` only while the RB bumper is held, and
zeroes the output when `/joy` or the active source goes stale. See
[Autonomy gate](advanced-settings.md#autonomy-gate).

**Tuning.** Save in the page writes `dashboards/<name>.yaml` in the
[car profile](advanced-settings.md#car-profile); the shipped `<name>.yaml` keeps the defaults. Expect to
retune `max_mps`, `kp`, `kd`, `lookahead` and the `linefollow` HSV thresholds
per car. Logs go to `dashboards/<name>/` under the [data root](#car-data).

**Detection models.** Car Follow lists the models on the car, loads one while
detections run, and takes uploads. Camera Label downloads the labeled pictures
and links the training notebook, which runs in Google Colab on a computer with
an internet connection. Steps:
`scripts/dashboards/carfollow_dashboard/README.md`, "Model Training".

**Drive programs.** The Instructions app builds a program from drive steps, repeats
and functions, drives it, and draws the real path over the ideal one. Its files
open in modblocks (`.blocks.json`).
Steps: `scripts/dashboards/instructionfollow_dashboard/README.md`.

**Details.** The Details button at the top right of a dashboard shows and hides the
data line under the title and the Logs section. The browser keeps the choice for all
dashboards.

**Modules programs.** The Modules app joins these behaviors into one program: states on
a graph, with transitions such as a marker, a line, a distance or a button between
them, and actions that show text, light the LED strip, save pictures or record data. Steps: `scripts/dashboards/modules_dashboard/README.md`.

## Car Profile

`racecar-profile.service` serves the car's own page on port 8088 from boot:
`http://<robot>:8088`. The home page shows the car in 3D. Tap a part, or pick
it from the list, to see what it is and its live view: the lidar scan, the
cameras, the car's attitude, the computer's load, the battery, or the wheel
speed. The LED strip, the dot matrix and the steering servo can be controlled
there; the motor cannot. Hold RB on the controller to let the page turn the
wheels. Details lists the part's topics and rates, calibration values,
position from `frames.yaml`, and car record entry. The deck buttons hide the
top, middle or bottom deck. The menu leads to the
[handbook](handbook/index.md) pages. The 8080 Core group has its tile.

The Setup page (`/setup`) runs the `racecar setup car` steps from a
browser: a progress bar, and the numbered steps in one column per category.
Continue opens the next open step. A step that needs an earlier one stays
closed until that one is done. A step opens a popup that asks the step's questions, says about how long it takes, runs the
step's command in a pseudo-terminal with its output shown, and passes the
password to sudo when it asks. One step runs at a time, from the page or
the CLI.

The car model is read from `models/car/racecar_neo_v2_high.glb` under the
data root and is not part of the driver. `racecar setup model` installs it, and the
first setup does so too. `racecar setup model http://<address>:8088/model` copies it from
another car. Without it, the page lists the parts
without the 3D view. With no page open, the app holds no ROS subscriptions.

## JupyterLab

`http://<robot>/jupyter/` or `http://<robot>:8888/jupyter/lab` (`:8888/` and
`:8888/lab` lead there): JupyterLab with `import rclpy` working out of the box. Notebooks land in `~/jupyter_ws/`. No token / password by default (the systemd unit assumes the robot's network is trusted).

### Student Library and Labs

Setup installs the student library and labs named in `config/student_library.yaml`:

- The library repo at its pinned tag, read-only in `/opt/racecar-neo/library-<tag>/`. Its `library/` folder is linked at `~/jupyter_ws/racecar-neo/library`.
- The labs repo's `labs/` folder at its pinned tag, in `~/jupyter_ws/racecar-neo/labs`. Setup installs them only when that folder does not exist.

```bash
racecar library install             # pinned library and labs
racecar library install --no-labs   # library only; labs stay as they are
racecar library --status            # selected library, pinned and installed versions
```

`racecar library install` moves an existing labs folder to `~/backups/YYYYMMDD_HHMMSS_racecar-neo-labs-<tag>` before it installs the new one, so a student's work is kept. A library folder that is not the link moves to `~/backups` the same way. Older library tags stay in `/opt/racecar-neo` for rollback. Both need internet.

`racecar library --select <folder>` chooses which library Python imports: `racecar-neo`, or another `~/jupyter_ws` folder with a `library/` and `labs/` pair copied from a computer. The first install selects `racecar-neo` when nothing is selected.

## Files

`racecar-files.service` serves port 8089 (`/files/`) from boot. The Pages
list shows every app, its address, and a green dot when it runs. The file
browser opens `~/jupyter_ws` and the folders it links to (data, maps, the
student library): code with line numbers, Markdown and notebooks rendered,
images, and a download button for any file. It changes nothing.

## Connections

The Connections tile in Core, or Configure in the 8080 network menu, opens
`http://<robot>/home/connections`.

- WiFi (wlan0): on or off, the current network and whether it reaches the
  internet (Online, No internet, Sign-in needed), the visible networks (tap
  one to join), and the saved ones in the order the car tries them (arrows,
  then Save order; the cross forgets one).
- Access point (wlan1): name, channel, address, and Change password (typed
  twice). Every device on the access point disconnects and rejoins with the
  new password. `racecar setup networking` keeps it unless
  `RACECAR_AP_PSK` is set.
- Ethernet (eth0): state and address.
- Devices: everything connected to the car, on the access point or eth0:
  name, address, MAC, interface, signal, and time connected. Edit devices
  gives each one a nickname, kept by MAC in the car profile
  (`~/.config/racecar/devices.yaml`); a device without one shows the name
  it sends, if any.
- Ping test: four pings to google.com; whether they arrive, the average
  time, and the interface used.

A change to the network the browser is on asks first.

## Terminal

Shells on the car in a browser, at `http://<robot>:8086`. Open it from the
Terminal tile in Tools on 8080; the first tap starts it.

**Login.** Use the racecar password. Five wrong tries lock the login for a
minute. A login lasts until Log out, or 30 minutes without use. Logins work
from the car's access point. To log in from another network, add this to
`~/.config/racecar/car.yaml` and restart the app:

```yaml
terminal:
  allow_lan: true
```

The password crosses the network unencrypted, so allow it only on a network
you trust.

**Terminals.** Each new terminal opens in `~/jupyter_ws`. Up to 8 fit on the
page.

- Each terminal's bar: Split right, Split down, Max, Export, and Close.
  Double-click a title to rename it. Drag the gap between two terminals to
  resize them.
- The header: Presets, Reset (closes all but Terminal 1), A- and A+ (text
  size), and Log out.
- The layout is saved on the car. A reload, or the page on another device,
  shows the same terminals, still running. They run until the app stops.

| Shortcut | Action |
|---|---|
| Ctrl+Shift+E | Split right |
| Ctrl+Shift+O | Split down |
| Ctrl+Shift+X | Maximize or restore |
| Ctrl+Shift+W | Close (Chrome keeps this key for closing the window; use Close there) |

**Presets.** A preset is a layout with a command for some terminals, typed
once when it opens. Built in: One terminal, Teleop logs, Car status, and
Four terminals. Save layout as preset keeps your own on the car
(`~/.config/racecar/terminal/presets.json`, up to 20). Export presets and
Import presets move them between cars as a file.

**Export.** Export in a terminal's bar downloads its text. The car keeps a
copy in `<data root>/terminal/`.

**SSH.** Each terminal is a tmux session on its own socket:

```bash
tmux -L racecar-terminal ls                   # rcn-<id> per terminal
tmux -L racecar-terminal attach -t rcn-main   # Ctrl+B, then D, to detach
```

`racecar service stop terminal` stops the app and every terminal.

## Browser

The Browser tile in Tools opens `http://<robot>/browser/` (port 8087): Firefox
running on the car, seen and used from the page. It signs the car in to a lab
WiFi login page, which only works from the car itself. When the Connections
page shows Sign-in needed, its Sign in button opens it.

- Log in with the racecar password, from the car's access point, as for the
  Terminal.
- On a phone, Keyboard opens the phone's keyboard.
- Firefox starts with the first viewer and stops 10 minutes after the last one
  leaves. Clear Apps stops it at once.
- `racecar setup browser` installs it (phase 13 of `setup_all.sh`): Xvfb,
  x11vnc, noVNC, websockify, and Firefox from Mozilla's APT repository (the
  snap cannot open a display in a service). Firefox's policy file blocks
  `file://` pages and `about:config` and turns off updates and telemetry, for
  every Firefox on the car.

## Data Capture

The Data Capture tile in Tools opens `http://<robot>/capture/`, the page form
of `racecar log`.

- Pick what to record under Presets, Sensors and Actuators, or single
  topics under More topics, then Start. More topics also saves the current
  choice as a preset of your own; the cross beside it deletes it. The same
  presets work with `racecar log start --groups` (`racecar log groups`
  lists them, `racecar log preset save|delete` manages them).
- Name, Floor and Recording Notes are saved with the recording (`--surface`
  and `--notes` in `racecar log start`). Floor and Recording Notes can be
  changed while it records. Options holds the storage, compression, file
  splits, a stop time or size, and an exclude pattern.
- While a bag records, from any source, the page shows its time, size, rate,
  free space, time left before the storage limit, files, and the messages and
  rate of each topic. Stop ends it.
- Every page shows a red Recording banner while a bag records.
- Closing the app or Clear Apps does not stop a recording.

## Data Review

The Data Review tile in Tools opens `http://<robot>/review/`. It lists every
bag, newest first, ten to a page, in three lists: Recordings, Missions
(Planner missions) and Calibration, each with its time, length and size. Open
a recording for its tabs:

- Map: the path colored by speed, on the map it ran on, with the car's arrow
  and the mission's numbered waypoints.
- Timeline: when each topic's messages came. Zoom, drag or scroll it; a tap
  moves playback there. Gray bands are the pauses of a Modules recording.
- Plots: tiles you add, remove and pick from a list. Save and Save all give
  PNG images to download or keep in the recording's `plots/` folder.
- Sensors: color camera, depth camera, lidar from above, and the car in 3D,
  tilting and turning with the IMU (drag it to look around). A car without
  its 3D model, or a browser without WebGL, shows a simple shape.
- Mission: legs, pauses and result of a Planner mission.

One playback bar (play, scrub, 1x to 8x) moves every tab to the same moment.

- Topics lists the recording's topics, types, message counts and rates.
- Displays lists every map, plot and sensor view. Those the recording cannot
  show are gray, with the topics they need.
- The expand button fills the window with a tab, plot or sensor; Esc or the
  cross closes it. There, set the two handles and Save range: a new
  recording with all topics or only the view's, or a plot's values as CSV.
- Trim and Split write new recordings and leave the original. Download gives
  the data package (`<bag>.zip` with `manifest.json`).
- Delete removes one recording after a prompt. Nothing is deleted on its own;
  when storage runs low, the list names the largest recordings.

## Sim Link

The Sim Link tile in Tools opens `http://<robot>/simlink/`, which connects a
simulator to the car. One switch turns the connection on; it is off when the
app opens, after a reboot, and once the app is closed.

- A connected simulator reads the car's topics (`ws://<robot>:9090`,
  rosbridge) and its description and map state
  (`http://<robot>:8084/api/v1/`).
- It can start, save and stop a map, with a recording of the run, and start
  and stop a recording. The Mapper says when the simulator does. It cannot
  start a map while something drives or another map is in use.
- It can download recordings and saved maps.
- It cannot drive the car, change a setting, delete anything or see the live
  camera.
- Anyone on the car's network can do the same while the switch is on.
- `racecar simlink on`, `off` and `status` do the same from a terminal.
  `racecar status` has a sim link row.
- While a simulator is connected, the car logs the connection once a second:
  WiFi signal, delays, unsent data and processor load. The newest 20 logs are
  kept in `dashboards/simlink/` in the [data root](#car-data).

## Bag Recording

```bash
racecar log start lap3                     # bag: <timestamp>_lap3
racecar log start lap3 --topics /scan /odom
racecar log start lap3 --groups terrain --surface 'wood floor' --stop-after 5m
racecar log status                         # size, rate, files, topics subscribed
racecar log stop                           # SIGINT, so rosbag2 finalizes
racecar log list
racecar log groups                         # topic groups for --groups
racecar log preset save laps /scan /odom   # a preset of your own; preset delete laps
racecar log note <bag> 'second lap'        # notes; --surface sets the surface
racecar log space                          # free space and the largest bags
racecar log delete <bag>                   # one bag, after a prompt
racecar log trim <bag> --from 10 --to 70   # new bag <bag>_trim with seconds 10 to 70
racecar log trim <bag> --from 10 --to 70 --topics /scan --as corner  # <bag>_corner, one topic
racecar log split <bag> --at 30,90         # new bags <bag>_part1, _part2, _part3
racecar log csv <bag> speed --from 10      # a plot's values as CSV; no plot lists them
racecar log export <bag> --to /media/usb   # data package <bag>.zip with manifest.json
racecar log analyze                        # newest bag: duration, per-topic rates, mission
racecar log config --storage=mcap        # saved defaults; --dir sets a fixed bag folder
```

One recording runs at a time, whether it comes from `racecar log`, the
Planner, or a calibration run. A second start is refused with the name of
the one recording. A recording stops by itself under 2 GB free, or at
`--stop-size` or `--stop-after`. `--split-size` and `--split-time` start a new
file in the same bag. `--compression lz4` compresses MCAP chunks.

Beside the bag's own files, `recording.json` keeps who recorded it, its
groups and topics, the notes and surface, and why it ended.

Bags go to `bags/` under the [data root](#car-data). `--dir` and
`RACECAR_LOG_DIR` override it. `racecar log` names an NVMe that is present
but not set up rather than falling back without a word.

- For your own recordings, give a path under the data root:
  `ros2 bag record -o "$RACECAR_DATA_DIR/bags/my_run" /scan /odom`.
- To copy a recording to your computer, run this on your computer:
  `rsync -av racecar@<ip>:/mnt/nvme/data/bags/my_run .`

Recording every topic pulls in `/camera/color` and `/camera/depth`, roughly
73 MB/s against a sustained SD write near 30 MB/s. `start` refuses on an SD card
unless you pass `--force`, because rosbag2 drops messages rather than blocking:
the bag looks healthy until it is read. Name the topics you need, or
`--exclude '/camera/.*'`.

## Car Data

Everything the car produces goes under one folder, the data root:
`/mnt/nvme/data` when the NVMe is mounted at `/mnt/nvme` and that folder can
be written, else `~/data` on the SD card. Settings never go there; they stay
in the [car profile](advanced-settings.md#car-profile).

| Folder | Holds |
|---|---|
| `bags/` | `racecar log` recordings |
| `images/` | image captures |
| `datasets/` | datasets; `datasets/camlabel/` from the camera label dashboard |
| `maps/` | saved maps (`racecar map`) |
| `slam_eval/` | SLAM validation records |
| `dashboards/<name>/` | lab dashboard logs |
| `health/` | health reports |

```sh
racecar data          # data root, NVMe or SD card, free space, a warning on fallback
racecar data path     # the path only, for scripts
racecar disk          # model, serial, size, partitions, fstab line, health, data root
racecar disk setup    # set up the NVMe at /mnt/nvme
racecar disk format   # erase the NVMe; asks for its serial
racecar disk check    # unmount, e2fsck -f -p, mount again
```

`racecar disk setup` on a blank drive makes one ext4 partition labeled
`racecar-data` and adds an fstab line by UUID with `nofail` and a 45 s device
timeout. It mounts the drive at `/mnt/nvme` and gives you `data/` on it. A
drive mounted at `/data` moves to `/mnt/nvme` with nothing erased, and its
top-level bags move into `data/bags`. Setup then offers to copy `~/data` to
the new root and leaves `~/data` in place. It points `~/jupyter_ws/data` and
`~/jupyter_ws/maps` at the new root, then asks for a reboot. A drive holding
other data, or a blank-looking one with filesystem signatures, is erased only
after you type its serial. A setup that stopped partway can be run again. It
refuses the system drive. `--yes` asks nothing, `--erase SERIAL` allows the
erase, and `--copy` copies `~/data`. Format shows the drive and its contents
and asks you to type its serial. Both refuse while
mapping or recording, and stops the services that write data. `setup_all.sh`
never formats; it prints `racecar disk setup` when an NVMe is present but not
set up. An existing car with the drive at `/data` runs `racecar disk setup`
once.

`racecar-data.service` works out the root once at boot and writes it to
`/run/racecar/data_root`. Services, login shells
(`/etc/profile.d/racecar-data.sh`) and the `racecar` shell tool set
`RACECAR_DATA_DIR` from it. Python code calls
`racecar_neo_ros2_driver.data_root.data_dir(sub)`; the student library has
`rc_utils.get_data_dir(subfolder)`.

A new session (`racecar log start`, `racecar map start`, `load`, `resume`)
refuses when the data root cannot be written, as when the drive drops out
after boot. `racecar status` has a `data root` row: WARN when data falls back
to the SD card while an NVMe is present, or at 80% used or under 10 GB free.
See [docs/troubleshooting.md](troubleshooting.md), "Data drive missing at
boot".
