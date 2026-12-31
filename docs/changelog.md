# Changelog

All notable changes to this project will be documented in this file. The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [0.9.4] - 2026-12-31

Modules, Instructions, Marker Follow and Car Follow, Data Capture and Data Review,
and Sim Link for the simulator.

### Upgrade

From v0.9.3, as the Handbook's Upgrade page shows:

1. Get the release: `git fetch --tags` and `git checkout v0.9.4` in the
   driver folder.
2. Run `bash scripts/setup_all.sh` from the driver folder. It installs the new
   packages (rosbridge), services, permissions and app addresses, corrects the USB
   current setting, and rebuilds the driver.
3. Reboot the car: `sudo reboot`.
4. Run `racecar setup model`. It downloads the 3D car model for Car Profile.
5. Run `racecar setup car status`.

### Added

- Modules programs (`.modules.json`): states that follow a line, walls, a marker, a
  detected object or a drive program, and transitions between them.
  `scripts/racecar_modules.py` checks and runs one from the terminal
  (`docs/modules.md`).
- Modules (Autonomy, port 8097): build such a program on a graph, drive it, and
  see the running state, the switches and the path. Programs are saved on the car or
  downloaded.
- Display on the Modules page: the camera, mask, lidar or steps of the running
  state, or of the clicked one while it is set up, and a line that names each
  transition.
- Code on the Modules page: the program in Python for the student library's
  `racecar_modules`. Download saves the `.py` file.
- Waypoint Follow in Modules: the car drives waypoints on the loaded map with Nav2.
  They are set on the page's map or loaded from a Planner mission. Its transitions
  On Finish and On Waypoint Unreachable are required.
- Transitions On Waypoint Reached, On Localization Loss and On Localization Found.
- Manual Drive in Modules: a state in which the controller drives the car, with a
  choice of stick, trigger or button for each direction.
- Map on the Modules page: load a map, set the car's pose, and see the waypoints,
  the path and the lidar scan on it, and whether the car is localized.
- Details on the dashboards: one button shows and hides the data line under the title
  and the Logs section. They are hidden at first. The choice is kept in the browser and
  counts for all dashboards. The button of the Mapper and the Planner looks the same.
- Actions in Modules: Dot Matrix and LED Strip while a state runs, Capture Image when it
  starts or ends (color, depth or lidar, into a Camera Label dataset), and Record
  Data for the whole run. The recording pauses while RB is released.
- Data Review and `racecar log analyze` show the paused time of a recording and leave
  it out of the topic rates.
- Wall Follow: Mode on the page switches between static and dynamic, and Save
  keeps it. It was set in the file only.
- Marker Follow (Dashboards, port 8096): the car follows an AR marker, 5x5 or
  6x6, any or one ID. It uses the camera without the Coral. Steering, speed and
  stops are the same as in Car Follow (`scripts/followkit.py`).
- Instructions (Dashboards, port 8095): build a drive program from blocks,
  each a time, a speed and an angle, with repeats and named functions. The page
  shows the steps still to run, the ideal path, the real path from odometry, the
  last three runs, and the deviation of the end point drawn on the map.
  Releasing RB pauses the program. The car stops for anything close in the
  direction it drives.
- Code on the Instructions page: the program in Python, as modblocks
  converts it. Download saves what is shown: the blocks file or the Python.
- Drive programs are modblocks files (`.blocks.json`): saved on the car or
  downloaded, and opened from the car or the computer.
- Car Follow (Dashboards, port 8094): the car follows an object found by a
  detection model on the Coral, with a choice of class. It stops at a set
  target size, for anything close ahead on the lidar, and after the target is
  lost for a set time. Speed kp slows it as the target gets closer; 0 is
  constant speed.
- Detection models on the Car Follow page: a list with classes and time per
  picture, upload with a check of the file, and a change of model without a
  restart. The choice is kept in the car profile.
- `edgetpu_node` reads YOLO26, YOLO11, YOLOv8 and YOLOv9-s models compiled for
  the Edge TPU, takes class names from the model, and loads another model when
  `model_path` is set (`racecar_neo_ros2_driver/detection_model.py`).
- Car Follow: a Detections button, the same feature as the Detections tile on
  the home page (8080 `/api/features`). Stop size is shown in pixels.
- Camera Label datasets: named groups of pictures, each with its own labels and
  classes. A Save to list beside Capture picks the dataset; selected pictures,
  labeled or not, move between datasets. Pictures from earlier versions are in
  Unsorted. Datasets are folders in `datasets/camlabel/`.
- Camera Label: Download dataset (one dataset's labeled pictures, labels and
  class names as a ZIP file) and a link to the training notebook.
- `racecar check drive`, and Drive check on the Checks page: one short drive
  rates the odometry and steering values against the lidar and names the
  calibration to repeat. Its verdict counts as both calibrations' check.
- All values on the Calibration page: every calibration value beside the stock
  ones, saved on the car or downloaded, and loaded from a file on the car or
  the computer (`racecar calibrate save`, `racecar calibrate load FILE`). A
  file is checked before anything is written.
- `racecar calibrate stock [steps]`, and Use stock values on the Calibration
  page: one table of stock values for every car
  (`config/calibration_stock.yaml`).
- After a failed calibration check: repeat only the failed runs, check again,
  keep the previous values, or use the new ones.
- One recording at a time: `racecar log`, Planner missions and the steering,
  lidar and dynamics calibrations take a record lease before they record. A
  second start is refused with the name of the one recording
  (`racecar_neo_ros2_driver/record_lease.py`).
- `racecar log start` runs the recording through `scripts/log_supervisor.py`,
  which stops it under 2 GB free and at `--stop-size` or `--stop-after`.
- `racecar log start` options: `--groups` (topic groups, `terrain` added),
  `--compression lz4`, `--split-size`, `--split-time`, `--notes`, `--surface`.
- Data Capture has a Floor field, saved as the recording's surface.
- The Terrain group records `/motor`, the command after the speed cap and trim.
- `racecar log groups`, `note`, `delete`, `space`, and `list --json`.
- `recording.json` in each bag: who recorded it, groups, topics, notes,
  surface, and why it ended.
- A red Recording banner with the elapsed time on every page while a bag
  records, from any source (8080 `/api/recording`, `web/recording.js`).
- Data Capture (Tools, port 8091): start and stop recordings, pick topic
  groups or single topics, and watch time, size, free space, files, and each
  topic's messages and rate. A recording outlives the app.
- Data Review (Tools, port 8092): the recordings in three lists (recordings,
  missions, calibration), ten to a page; and for one, its path on its map with the mission's
  waypoints, a message timeline, plot tiles saved as PNG (downloaded, or kept
  in the recording's `plots/` folder), the mission, trim, split, download as
  a data package, delete, and a low-storage list of the largest bags. One
  playback bar moves every view to the same moment.
- Data Review sensors: color and depth camera frames, the lidar from above,
  and the car's 3D model moved by the IMU (`scripts/bag_sensors.py`). The
  car makes a small copy of the Car Profile model for it on first use
  (`scripts/car_model.py`).
- Data Review topics and displays lists: the recording's topics, and every
  view it can show or the topics that view lacks.
- Data Review expanded view: a tab, plot or sensor fills the window, and a
  time range is saved as a new recording (all topics or the view's) or as CSV.
- Data Review plots: speed tracking, speed error, steering response, yaw
  rate, wheel slip, vibration, tilt, battery, power and energy, localization
  confidence, path tracking error and obstacle clearance
  (`scripts/bag_plots.py`). A recording offers only the charts its topics
  support. A zoomed chart loads the full-rate signals.
- `racecar log trim --topics --as` keeps some topics and names the new bag;
  `racecar log csv` writes a plot's values.
- `racecar log note --map` sets the saved map a recording ran on, for its
  data package.
- `racecar log status` lists each topic's messages and rate while recording.
- `racecar log trim` and `split` write new bags holding time ranges of one,
  with its event log and notes; `export` writes a data package (`.zip` with
  `manifest.json`, the bag folder, and the saved map it ran on);
  `analyze --summary` writes the `summary.json` that Data Review shows
  (`scripts/bag_review.py`).
- Recording groups have a kind (preset, sensor, actuator), shown as the
  Presets, Sensors and Actuators sections of Data Capture; new groups Depth
  camera, IMU, Odometry, Battery, Lights. Presets of your own are saved from
  Data Capture or `racecar log preset save|delete`, in the car profile.
- Sim Link (Tools, port 8093): one switch lets a simulator connect to the car,
  off by default. The simulator reads the car's topics through rosbridge
  (port 9090) and cannot publish, call a service, send a goal or set a
  parameter (`config/simlink.yaml`). `racecar simlink on|off|status`, and a
  sim link row in `racecar status`. Setup installs `ros-jazzy-rosbridge-suite`.
- Sim Link logs its connection once a second while a simulator is connected
  (`dashboards/simlink/`): WiFi signal and rates, unsent and resent data, round
  trip and processor load.
- `/api/v1/info` and `/api/v1/state` on port 8084: the car's description and
  map state for a simulator.
- Sim Link maps and recordings: while the link is on, a simulator can start,
  save and stop a map, start and stop a recording, and download saved maps
  and recordings as data packages (port 8084 `/api/v1`, `scripts/link_api.py`).
  It is refused while something drives or another map is in use, and the
  Mapper says when a simulator started something. Downloads resume.
- `racecar map start NAME --record` records the run; the recording ends when
  mapping does. New recording group Simulator.
- Car Profile, Car page: a click on a part shows its live view beside the
  car: the lidar scan with rays to the closest point and every 45 degrees, the color and depth cameras, the car's attitude with
  acceleration, rotation and compass, CPU, memory and temperature, battery
  voltage and current, wheel speed and the ESC command. The LED strip, the
  dot matrix and the steering servo are controls (`scripts/part_live.py`,
  `scripts/web/part_views.js`). Every steering command carries speed 0.
- `/mux/state`: the source being driven from, the bumpers and the speed caps,
  as JSON on change and twice a second. `/racecar/info`: the car's version,
  frames, calibration and caps, while Sim Link is on.
- `racecar setup model` installs the 3D car model that Car Profile and Data Review show.
  The first setup runs it too.

### Changed

- README: pictures of the car, the setup and the apps, with short tables. The reference
  text moved to `docs/apps.md`, `docs/navigation.md`, `docs/networking.md` and
  `docs/advanced-settings.md`.
- Handbook: a restart after the Ubuntu upgrade, and the measured setup time. The Upgrade
  page runs `setup_all.sh` in place of single steps.
- All pages on a phone: buttons and fields are at least 44 px high (not the graph buttons
  of Modules), nothing is wider than the screen, and Turn off of the safety override stays
  in view. In the Mapper and the Planner the header takes two lines.
- "No contact" shows on Connections, Files and Car Profile when the car does not answer.
  Data Capture and Data Review show the closed screen, and keep what was typed or loaded.
- "No picture" in place of a broken image while a camera view has no frame.
- The safety override comes first of the banners, "<app> is driving." below it.
- Line Follow: State reads Line Found, Line Lost or No Camera Data.
- Clearer outlines of quiet buttons and fields, lighter faint text, and a larger footer.
  Page titles are headings for screen readers.
- Mapper and Planner: the button reads Safety Override, and the scale is beside the open
  Drive panel instead of under it.
- Clear Apps on the home page stops single apps: it marks the running ones in red, and a
  click stops one. Clear all stops them all. The button is at the top right.
- Safety Override and Shut Down have a burgundy border on the home page, since they are not apps.
- Home page header: "Driving: <app>" is beside the car's name and shows only while the app
  drives, not while its page is open. Date and time no longer overlap it, and on a phone
  every item fits, on two lines or three.
- The flash of the safety override covers what a program shows on the LED strip.
  It was the other way around.
- Camera Label page: datasets, pictures and camera side by side, and a separate
  editor with the picture as large as the screen allows. A labeled picture
  opens in the editor and can be labeled again. Save labels opens the next
  picture at once and saves behind the page. One box color per class. A box
  needs a class name; a box without one was saved as `unlabeled`.
- Detections start with the car-only model and run at up to 30 Hz (15 before).
  `rc.vision.get_detections()` therefore reports only cars (`class_id` is
  `car`) until another model is chosen. The COCO model with 90 classes is
  chosen on the Car Follow page.
- Handbook: every page rewritten with the browser steps first and the result to
  look for after each step. The ESC throttle calibration uses the released
  firmware files, and the dynamics calibration after it is optional.
- The gamepad is called the controller in the apps and tools.
- Checks page: the checks by category, each with its result and age; a check
  opens with its last values, how to place the car, and Run. A result from
  before the last restart or calibration is grayed out.
- Steering calibration and its check start the car at one side of the clear
  area. The straight run covers about 2 m, more than the space ahead of a car
  in the middle.
- Setup page: a progress bar with one Continue button, and numbered steps in a
  column per category. A step that needs an earlier one waits for it.
- `racecar setup car` starts with the hardware and the NVMe drive, and its
  calibration step offers the stock values first.
- `racecar disk setup` can erase a drive that holds other data, after its
  serial is typed or the box on the Setup page is checked; it refused such a
  drive before. New options `--yes`, `--erase SERIAL`, `--copy`.
- Calibration tiles on stock values turn green once their check passes, or at
  once for a step without a check.
- Calibration page: icon tiles by group, and a page per step with the car's
  values beside the stock ones.
- Steering calibration drives 13 runs instead of 17 and analyzes each in about
  a sixth of the time. Its trim comes from a line through the runs near
  center, not from one run.
- Steering check limits follow the measured spread: drift within 5 deg/m (warn
  to 10), table within 10% (warn to 20%).
- `racecar library install` and setup install the labs at the tag pinned in
  `config/student_library.yaml`, not the newest commit on `main`.
- Car Profile, Car page: parts are picked on the 3D car or from one list by
  deck, and their descriptions name the exact part. A part's topics,
  calibration and position are under Details.
- Car Profile menu: the Handbook is last, and its pages are listed only while
  it is open.
- Car Profile: one box width on Setup, Calibration and Checks, buttons level
  across a row, short step names, and values in columns with their units. The
  Vehicle dynamics and firmware tables open on a press.
- `racecar log status` shows who records, the file count, and how many of
  the asked topics the recorder subscribed to; while a calibration records it
  says so.
- The Planner's Recording badge is replaced by the shared banner; "Not
  recording" stays.
- 8080 app rows: Tools holds Terminal, Browser, Camera Label, Data
  Capture, Data Review and Sim Link; Web Teleop, Line Follow and Wall Follow move to a new Dashboards
  row.
- `ui/route.js` is versioned by a hash of the app addresses, so a browser
  fetches it again when an app is added; the 8080 launch page could not
  open a new app until its cache expired.
- The recordings list reads each bag's `metadata.yaml` with libyaml and keeps
  a row until its folder changes: 0.6 s for 168 bags, then about 10 ms.
- A recording's size and counts follow it on disk within about a second:
  the recorder's memory cache is about a second of data instead of 100 MiB.
- Bags are listed by the time they were recorded, not by their folder's last
  change, and `racecar log analyze` picks the newest the same way.
- A data package's `created` time is the recording's end, and its files carry
  the recording's date, so packaging it again gives the same file.
- A recording started with a map goes on when the Mapper restarts.
- `racecar log` wording: a refused start names who records, and the mission
  summary counts retries.

### Fixed

- Reset on Web Teleop, Line Follow, Wall Follow, Marker Follow and Car Follow puts back the
  default settings. After a Save it went back to the saved ones, the same as Load.
- Line Follow stops when the camera sends no picture for 0.5 s. It kept driving with the
  last speed and angle.
- Home page: a status reading keeps the keyboard focus when its value changes.
- Error text is a lighter red that is readable on the dark pages.
- Wall Follow: the Error chart stayed empty until the first lidar scan.
- `racecar health nvme` failed until the next restart after one late answer
  from the drive ("timeout, completion polled"). No data is lost, so it warns
  now; real drive errors still fail. Shake and Poke warn the same way in a row
  of their own, and no longer blame the connector of the step it ended in.
- The setup's health step reads the newest result of each check, so a run of one
  check alone, or of Shake or Poke, no longer reopens it.
- NVMe setup: an empty partition table counts as blank, a setup that stopped
  partway can be run again, the format waits for the new partition, and the
  first mount is tried three times.
- NVMe setup: the Reboot step stays open until the car has rebooted, since
  running services keep writing to the SD card until then.
- Calibrating the camera no longer marks the lidar as not checked.
- Steering calibration on a car without measured dynamics backs up the right
  distance.
- Car Profile: the empty box on Calibration is gone, the plots fit a phone,
  Stop leaves Checks when the run ends, the measurements gray out with stock
  geometry, and the details show in a browser without WebGL.
- Car Profile: a topic's first rate reading could be thousands of Hz.
- `racecar log start` with both `--exclude` and topics or groups: the
  recorder refused the pair and quit. The pattern now filters the topics.
- `racecar log start` says so, with the recorder's reason, when the recorder
  quits at once.
- Stopping a map could take 15 s: slam_toolbox can hang while it shuts down.
  It now gets 4 s; the autosave is written before that.
- The Browser stopped starting after Ubuntu's automatic updates replaced
  Mozilla's Firefox with the snap package, which cannot run in the
  Browser's screen. `racecar setup browser` keeps Firefox out of automatic
  updates (`/etc/apt/apt.conf.d/51racecar-firefox`) and installs Mozilla's
  Firefox again. `sudo apt upgrade` still updates it.
- `config.txt` gets `usb_max_current_enable=1`. The earlier name, `usb_max_power_enable`, is
  not a setting of the Pi and is removed.
- The camera setup finds the camera in a fresh terminal.
- The guided setup and `racecar setup realsense` leave a camera with newer firmware as it is.
  `--force` installs the target version.
- Health reports name the board and the driver version. The guided setup and the Checks page
  ignore reports of another car or of an earlier installation.
- The ESC step of the guided setup reads "recorded, throttle calibration <date>". It does not
  check the ESC.
- The Calibration page lists what the last check warned about or failed on.
- The steering check rates the straight run in reverse too. A drift in reverse only warns.
- `racecar status` no longer ends in WARN because the camera or the detections are turned off.
- Shake and Poke take gaps in the Teensy link from `pit_node`'s own report. Messages lost on
  the way to the check no longer fail a step.
- Car Profile stops without an abort, and a closed browser connection leaves no traceback in
  the log.
- `racecar service` suggests every service with the Tab key, and its help names all eight
  core units.

## [0.9.3] - 2026-11-27

Every car on v0.9.2 should upgrade: v0.9.3 closes a gap that let a website
whose name was pointed at the car pass the apps' cross-site checks.

### Upgrade

From v0.9.2, as the Handbook's Upgrade page shows:

1. Get the release: `git fetch --tags` and `git checkout v0.9.3` in the
   driver folder.
2. Run `bash scripts/setup_all.sh` from the driver folder. It installs the
   new packages (Nav2, the web server, the Browser), services and
   permissions, rebuilds the driver, and installs the v0.9.3 student library.
3. Reboot the car: `sudo reboot`.
4. Run `racecar setup car status`.

### Added

- `python3 scripts/battery_display.py --preview` plays the low-battery
  sequence on the dot matrix and LED strip without shutting down.
- One driver at a time (`racecar_neo_ros2_driver/drive_lease.py`): Web
  Teleop, Line Follow, Wall Follow, the Drive panels, Nav2 and dynamics
  calibration take a lease before they publish `/drive`. The second is
  refused with the name of the first; a killed or suspended program frees
  the car within a second.
- The navigator (`nav_server_node`, started with Nav2) runs missions for the
  Planner over `/nav/command` and `/nav/state`. A mission holds the lease
  through pauses, waits and lost localization, and a start while one runs is
  refused. `racecar nav goal`, `move`, `cancel` and `status` go through it.
- `racecar map start`, `load` and `resume` are refused while a mission, a goal,
  a Drive panel or a calibration drives.
- Who drives: in the 8080 header, in a `racecar status` row, and as "X is
  driving." on the driving pages, whose Drive panels gray out. 8080 does not
  open a driving app while a program, a goal or a calibration drives. A
  student program holds the car from its start to its end, and a notebook
  until its kernel is shut down. The safety controller drops a program's
  commands while something else holds the car.
- The navigator drives a student program's goal under the program's own hold
  on the car, and stops it 0.5 s after the program stops answering; two
  programs no longer share the car. For `rc.nav` in the student library.
- A stall banner on every page the car serves (`scripts/web/stall.js`,
  8080 `/api/stall`): yellow while the throttle is held after a stall or
  during the cooldown, red during a lockout, with the seconds left.
- `setup_all.sh --from N` resumes at phase N and `--skip N,M` leaves phases
  out; a failed phase prints the command that resumes there.
- `racecar setup services` runs `setup_services.sh` (the core units).
- `racecar calibrate steering` measures the command-to-curvature table from
  forward/reverse pairs (straight, then left, then right; every run driven
  first, then analyzed, then the failed ones offered again), and writes it to
  `params/steering_table.yaml` in the car profile;
  `racecar_neo_ros2_driver/steering.py` reads it.
- `racecar calibrate camera` (`calibrate_camera.py`): RealSense mount pitch,
  roll and height from the floor plane in the depth image.
- `racecar setup car` (`scripts/car_setup.py`): the guided setup of a new car
  after `setup_all.sh` and its reboot (identity and hostname, hardware, NVMe,
  access point, firmware, ESC, extras, geometry, calibration, health, car
  record, backup). Each step checks the car first and can be marked done;
  the state and the car record are kept in `car.yaml`. The 8080 home page
  keeps the Utilities apps closed until every step is done. The identity
  step also takes an optional nickname or codename (`car.yaml` `nickname`),
  shown by `racecar profile`.
- `racecar setup networking --id=N` sets the car number without the prompt.
- The operator handbook in `docs/handbook/`: an index with the setup order,
  installation (operating system, driver, hardware, every `racecar setup
  car` step), health checks, calibration (sensor calibration, checks, the
  expected spread between runs), and upgrades. `racecar handbook build`
  writes it as static HTML (`scripts/handbook.py`, no dependencies).
- Car Profile app (`scripts/profile_app.py`, `racecar-profile.service`, port
  8088, Core group): the car in 3D with each part's live rate, calibration,
  position and record; the handbook pages; a menu for the car's pages.
  three.js 0.170.0 is vendored in `scripts/web/vendor/three/`. The 8080
  setup note links to it.
- `racecar setup car` prints the handbook link of a step left open.
- Setup page in the Car Profile app (`/setup`, `scripts/profile_setup.html`,
  `scripts/pty_job.py`): tiles for the `racecar setup car` steps; each popup
  asks the step's questions, shows about how long it takes, and runs the
  step's command with its output, passing the password to sudo from the
  page. The 8080 setup note opens it.
- 8080 app groups: Core (Car Profile, JupyterLab, Safety Override, Shut
  Down), Tools (Terminal, web teleop, line follow, wall follow, camera
  label) and Autonomy (Mapper). Clear apps stops every app that does not
  start at boot, the Terminal included; Tools and Autonomy wait for setup.
- Every page's footer names the car: its hostname, and its nickname in
  parentheses when it has one (`racecar-neo-0 (Bill)`).
- Map viewer: Run checks (the parked checks), with Start mapping and Extend
  grayed until they pass; a Drive panel (joystick or pad, as web teleop)
  while mapping or localization runs. `racecar map start` runs the checks
  first and refuses on a FAIL (`--skip-checks` to start anyway).
- Web teleop joystick: phones and tablets drive with a joystick (proportional
  throttle and steering, 10% dead zone); laptops switch to it with Joystick
  mode. `/cmd` takes any value from -1 to 1 (`scripts/web/joystick.js`).
- `racecar check`: the parked checks before mapping or driving
  (calibration, IMU at rest, odometry still, lidar, sensor rates, teleop,
  battery; `--all` adds the power, link and drive checks), each failing row
  with its repair; results in `checks/last.json`.
- Checks page in the Car Profile app (`/checks`): Run all, each check
  alone, and shake and poke as guided steps.
- Calibration page in the Car Profile app (`/calibration`,
  `scripts/profile_calibration.html`): one step at a time; a central panel
  with the stage, time and samples left, a stillness meter for IMU poses,
  each value against its expected range, the check, and a plot of the run
  for every step; tiles turn green when calibrated and checked.
- `racecar calibrate STEP --verify`: calibrate, restart teleop, run the
  step's check; a failed check restores the previous values.
- Calibration values outside their expected range
  (`config/calibration_expected.yaml`) are refused before writing.
- `RACECAR_CAL_PROGRESS` makes the calibration tools write progress events
  (`scripts/calibration/progress.py`); the terminal output is unchanged.
- `racecar setup car STEP --set KEY=VALUE` answers a step's questions;
  one step runs at a time between the page and the CLI.
- The firmware step downloads the pinned release, checks it against
  `SHA256SUMS`, flashes it with `teensy_loader_cli` (up to three tries) and
  waits for the new version. Setup installs `teensy-loader-cli` and PJRC's
  udev rule.
- `racecar status` `realsense library` row: warns when the RealSense
  library differs from the version the camera package was built against,
  with the install command.
- Setup installs the student library at the tag in
  `config/student_library.yaml`, read-only in
  `/opt/racecar-neo/library-<tag>/` and linked at
  `~/jupyter_ws/racecar-neo/library`, and puts the labs repo's `labs/` folder from `main` in
  `~/jupyter_ws/racecar-neo/labs`. `racecar library install` reinstalls
  both, moving existing labs to `~/backups` first; `racecar library
  --status` lists pinned and installed versions.
- Name addresses: every app at `http://<car>/<name>/` on port 80 (`/home/`,
  `/profile/`, `/jupyter/`, `/files/`, `/terminal/`, `/mapper/`, ...), served by
  nginx from the `path` field of `config/apps.yaml`
  (`racecar_neo_ros2_driver/apps.py nginx`). `http://<car>/` with no port,
  by the `.local` name or an IP address, opens the home page. `racecar setup
  web` (`setup_web.sh`, phase 13 of `setup_all.sh`) installs it and checks
  the home page through each address. The port
  addresses keep working; links between apps follow the address in use
  (`scripts/web/route.js`).
- Connections page on the 8080 server (`/connections`,
  `scripts/connections.html`, `scripts/netconfig.py`), from a Core tile and
  Configure in the network menu: WiFi on or off, join (password or
  enterprise account), forget and order the saved networks; a ping test;
  the access point password; eth0 state; the connected devices with MAC,
  interface and signal, and nicknames kept by MAC in the car profile
  (`devices.yaml`). The Files app serves only the workspace, the student
  library and the data root; a workspace link elsewhere is refused. The racecar account may restart the access point
  (`49-racecar-network.rules`, `wifi.share.protected`). Passwords go to NetworkManager over D-Bus,
  never on a command line.
- Navigation: loading a map also starts Nav2 (Smac Hybrid-A* planner with
  Reeds-Shepp moves, Regulated Pure Pursuit with reversing, costmaps from the
  map and the lidar) and `nav_bridge_node`, which drives `/drive` on the
  autonomy source through the steering table and the firmware's speed band.
  `racecar nav goal/move/cancel/status`. `setup_ros2.sh` installs the Nav2
  packages.
- Planner app (`scripts/planner_app.py`, `scripts/planner.html`,
  `racecar-planner.service`, port 8090, Autonomy group): a goal dragged on the
  map, Go, Stop, and Try again; the planned path, distance left, Arrived or
  Could not reach the goal; a Safety override toggle kept alive by the page;
  a Costmap view, subscribed only while on; Load and Set pose as in the
  Mapper, with a save prompt when the Mapper is mapping; the Drive panel.
  It starts when opened and stops with Clear apps. A picked goal shows the
  planned path before Go. Lost localization pauses the goal (Relocalizing):
  the car stops, and the goal continues once localized, until Stop.
- Planner missions (`racecar_neo_ros2_driver/missions.py`): waypoints with a
  heading or any, radius, speed limit and wait; loops (1 to 99, or until
  Stop); Pause, Resume, Skip, Stop, and edits while running; a waypoint Nav2
  cannot reach pauses the mission; every leg previewed before Go; missions
  saved beside their map (`<map>/missions/`); `racecar nav mission
  list/run/stop`. Nav2's success counts only with the car near the waypoint;
  otherwise the waypoint is sent again, up to 10 times. A stall trip pauses
  the mission. Waypoints are red, yellow for the next one, and green once
  reached.
- Mapper and Planner: a Camera panel with the color camera
  (`scripts/web/camera_panel.js`, 8080 `/api/camera.jpg`, one feed for every
  page, only while a panel is open). Mapper: a Safety override button.
- Mission recording: a Record toggle in the Planner's Waypoints panel, off by
  default, with topic groups (`config/mission_data.yaml`); a bag and an event
  log per mission (`mission_data.py`, `mission_recorder.py`); the mission in
  `racecar log analyze`. Stopping the Planner stops the car's goal and
  finishes the bag.
- `scripts/web/mapview_core.js` (`RcnMapView`): the map view shared by the
  Mapper and the Planner.
- `apps.manual_driving_apps()`: the driving apps that `racecar map` closes;
  the Planner is not one of them.
- Browser app (`scripts/browser_app.py`, `racecar-browser.service`, port 8087,
  Tools): Firefox on the car in a virtual screen, seen and used from a page
  (noVNC), to sign the car in to a WiFi login page; the Connections page's
  Sign in button opens it. `racecar setup browser` installs it (phase 13 of
  `setup_all.sh`, now 14 phases) with Firefox from Mozilla's APT repository.
- Files app (`scripts/files_app.py`, `racecar-files.service`, port 8089, Core
  group): the car's pages with their addresses and state, and a read-only
  browser of `~/jupyter_ws` (code highlighted, Markdown and notebooks
  rendered, images shown, any file downloaded).

### Fixed

- Every app on the car refuses a request not addressed to the car itself (an
  IP address, its hostname, `.local`, or `car.yaml` `web_hosts`). A website
  whose name was pointed at the car could otherwise pass the cross-site
  checks.
- The Planner no longer shows a Relocalizing pill beside Not localized.
- The dot matrix shows SHUT for its full second at a battery shutdown; it
  could show 0 and skip to DOWN. Every countdown frame lasts a full second.
- Web teleop, line follow, wall follow, camera label and the map viewer
  refuse POST requests from another site's page (Origin check,
  `webui.AppHandler.refuse_cross_site`).
- 8080 refuses POST requests from another site's page, the safety override
  included (`dashboard.may_post`). The driving and Autonomy pages may call
  `/api/override` from their own ports, and nothing else.
- The safety override banner's Turn off button is no longer under the map
  tools in the Planner.
- The Mapper's Drive panel sends `/drive` only while it is used; an open,
  idle Mapper page no longer sends zeros that stop a car driven by another
  source.
- `setup_realsense.sh` installs the RealSense library with the camera
  package, so an upgrade no longer leaves the library older than the
  package built against it.
- `setup_raspi_config.sh` finds the kernel command line file from
  `config.txt` (`cmdline=`, `os_prefix=`) and reports a missing one instead
  of stopping the setup, so a car booted from the NVMe gets past phase 4.
- `racecar status` gamepad row passes for any joystick (`/dev/input/js*`)
  and names it; it no longer needs the 045e:028e USB ID, so Xbox 360 clones
  pass.
- `racecar status` services rows read installed units through `systemctl
  show`: a stopped or disabled unit (the terminal app between uses) no
  longer reads as "unit not installed".

### Changed

- The LED strip's amber flash during the safety override covers only the
  battery meter's length, as the red meter does with the override off.
- The map viewer is named Mapper; the Turn Off tile is Shut Down.
- 8080 wording: confirms ask only the question; no progress or success
  text where the tiles show it (the tiles gray out while a change runs);
  one line per failure ("Could not start Mapper.") with the cause in the
  log; no shell commands on screen; "No reading" for any missing value;
  "WiFi", "No contact", "Car stalled", "Safety override" used throughout;
  the Refresh button removed (the page updates every 3 s).
- Car Profile wording: part tables show readable labels ("X (mm)",
  "Accelerometer bias") instead of file keys; check results use the tile
  names, whole words and plurals; no loading, waiting or success text where
  the page shows it; one Stop button on Calibration; setup questions without
  "(label)" notes. The command-line tools keep their wording.
- Handbook wording: one instruction per sentence, no reasons attached to
  steps, the 8080 names (Tools and Autonomy, Clear apps), "Car refit" and
  "Rollback" sections.
- Lab app and Mapper wording: the 8080 app names; slider labels instead
  of setting keys ("Angle kp", "Crop top"); state boxes in sentence case;
  tips without mechanics; superscript, micro and degree units; Camera Label key hints in
  the button tips; the Mapper job bar shows only a failure, one line per
  command; check rows worded as on the Car Profile Checks page
  (`racecar_neo_ros2_driver/check_words.py`).
- `racecar setup networking` keeps the access point's password unless
  `RACECAR_AP_PSK` is set.
- The Terminal (and the Browser) accept a phone on the access point that
  reaches the car over IPv6 link-local.
- Pages link relative to their own address (`<base href>`), so they work
  under a name path and on their port. JupyterLab serves under `/jupyter/`
  on port 8888 as well (`--ServerApp.base_url`); `:8888/` and `:8888/lab`
  redirect there (`scripts/jupyter/racecar_jupyter_redirect.py`).
- The apps log the client's address from nginx (`X-Real-IP`, trusted only
  from the car itself); the Terminal's access-point rule uses it.
- eth0's fixed address is `192.168.52.(200 + car number)` (numbers 0 to 54),
  so cars on one switch do not collide; `.200` without a number.
- `racecar calibrate` restarts teleop without sudo.
- `racecar status` reads eth0 with no cable as OK (`no cable`); it warns only
  when a cable is in and eth0 has no address.
- The validation tools (`scan_fit`, `slam_session`) read bags in either
  storage, mcap or sqlite3, from the bag's metadata.
- The watchdog no longer logs a traceback when it is stopped.
- `racecar service restart` runs without sudo. A polkit rule
  (`49-racecar-restart.rules`, installed by `setup_user_env.sh`) lets the
  racecar user restart the dashboard, map viewer and battery guard; teleop
  already had one. Other units ask for the password.
- The 8080 home page draws the battery and safety-override banners with the
  shared `battery.js` and `override.js`, adding its pills, Cancel shutdown,
  Turn Off and the override tile through their hooks.

## [0.9.2] - 2026-11-07

### Added

- A footer at the bottom of every page the car serves: "racecar OS", the
  driver version, and the Teensy firmware version (from 8080 `/api/about`).
  `scripts/webui.py` adds it to each page.
- The R logo in every app page's header goes home: it closes the tab and
  leaves the 8080 page in front, or loads the 8080 page when the browser
  will not close the tab.
- `pit_node` reads the Teensy firmware's info reply at start, after a
  Teensy reset, and once a minute: the whole `key=value` payload latched on `/pit/firmware`, and
  a `pit: firmware` status on `/diagnostics` with the version, label, commit,
  speed control, ESC bounds, and the battery voltage dips since boot. The
  8080 home page has a Firmware chip and `racecar status` a `teensy
  firmware` row; both warn on a test build, an uncommitted build, or
  firmware older than 0.9.0, which does not answer, and list voltage dips.
- Stall protection state from the firmware (telemetry EKF slots): `pit_node`
  latches each change on `/pit/stall` and reports `pit: stall` on
  `/diagnostics`; the 8080 Stall chip and the `racecar status` `stall
  protection` row show normal, tripped, cooldown or lockout and the trips
  since the Teensy booted.

### Changed

- The browser apps (8080 home, web teleop, line follow, wall follow, camera
  label) spin ROS on the EventsExecutor, as the driver nodes do, instead of
  rebuilding a wait set on every message. Web teleop with its page open drops
  from 82% to 56% of a core and keeps up with the full camera rate (about
  46 to 58 fps in place of about 30).
- `racecar calibrate dynamics` drives nine runs: straight at speed 0.25, 0.5,
  0.75 and 1.0, reverse at 0.25, 0.5 and 1.0 (keys `..._rev025` and so on,
  steady speed negative), and the two circles. Each run's bag also records
  `/encoder/speed`, `/odom`, `/mux_out`, `/imu/fused`, `/battery/voltage` and
  `/tf`.
- The low-battery LED flash uses the same orange as the safety override flash
  and the firmware, (255, 110, 0).
- Web teleop and wall follow turn lidar angles by the car's calibrated lidar
  yaw (`laser_yaw_deg`, as the map viewer and 8080 Overview already did)
  instead of a fixed 180 degrees; the old rule (180 minus the raw angle) was
  right only for a yaw of exactly 0 or 180. Helpers in `frames.py`
  (`laser_mount`, `student_deg`, `raw_rad`, `student_scan`); both pages draw
  the scan with `scripts/web/lidar.js`.
- Camera frames on every page decode through one module (`imaging.py`), which
  honors padded image rows. The 8080 Overview depth view uses the lab
  dashboards' ramp and nearest-neighbor scaling, so holes in the depth image
  stay holes.
- Lab dashboards build `/drive` in one place (`labkit.drive_msg`): the speed
  cap and the steering sign.
- The map viewer, 8080 Overview and 8080 monitoring share one rule for
  subscriptions kept open while a page is viewing (`webui.IdleGate`).
- Lab dashboard pages share one page kit (`scripts/web/ui.js`, `api.js`,
  `tune.js`, `logs.js`, and an app-page section in `rcn.css`); the 8080
  home page, launch page, map viewer and terminal use its helpers and POST.
  Save and Load on every lab page confirm with a short message.
- Wall follow tunes with sliders that apply while dragging, like line follow
  and web teleop; the number fields and Apply are gone. Static mode now
  shows `look_angle`. Line follow's `min_area` is a slider too.
- Lab pages stop asking for updates while the tab is hidden and catch up as
  soon as it is shown. A hidden web teleop tab hands the dot matrix and LED
  strip back to the car after about 3 s.
- Lab dashboards share their tuning and run logs (`scripts/labkit.py`). Save
  works the same on all three: values rewritten in place with comments kept,
  and settings the saved file lacks appended (wall follow did this alone;
  web teleop and line follow now do too). Wall follow's `mode` stays
  file-only.
- Every app (8080, map viewer, terminal, lab dashboards) serves through one
  shared base, `scripts/webui.py`: `AppHandler` and `serve()`. All of them now
  keep connections alive (HTTP/1.1), read a request body before handling it
  (bodies over 64 KiB are refused), stop cleanly on SIGTERM, and keep
  spinning ROS after an error; the map viewer's ROS thread no longer ends on
  the first one. Pages link shared files as `?v={{asset}}` and the shared
  scripts reach the home page as `{{home}}`; both are filled in when sent.
- App registry: `config/apps.yaml` lists every browser app (port, unit,
  group, `/drive` publisher, start from 8080), read by
  `racecar_neo_ros2_driver/apps.py`. The 8080 tiles, the driving-app rules of
  `racecar map` and the safe shutdown, every app's port, `racecar service`
  and `setup_dashboards.sh` read it instead of their own lists.
- Lab dashboard units are rendered from one template,
  `scripts/dashboards/racecar-app.service.in`, and now wait for the data
  drive and read its environment like the 8080, 8084 and 8086 units. Run
  `racecar setup dashboards` to update them.
- `pit_node` drops telemetry frames that fail the CRC check (`require_crc`
  now `true` in `config/pit.yaml`); they still count as CRC failures in the
  link report.

### Fixed

- `mux_node` no longer raises when the safety override turns off after it
  was on: rclpy fixes a log call's severity at its first call, and the on and
  off messages shared one call with two severities. A test checks that no
  log call picks its severity at run time.
- Battery guard on a sagging supply: a countdown from the time estimate
  stops when the time left climbs back above `shutdown_min` plus 5 minutes
  for 10 s (judged on the last 10 s of readings); the floor countdown still
  always finishes. The capacity learner leaves out a drop in charge that the
  current drawn cannot explain (over 5 points between two readings) until
  the charge comes back, so a supply sag no longer halves the capacity and
  the time left.
- Odometry drops a sample with a non-finite speed, yaw rate or time; one NaN
  held the integrated pose at NaN until teleop restarted. `pit_node` warns
  when it drops one.

- Battery guard: the CSV log is written from its own thread. A stalled data
  drive (an NVMe sync can block for 30 s) held up the guard's whole loop, so
  `/battery/estimate` stopped and the 8080 battery pills disappeared until it
  recovered; the warning and shutdown checks waited too. The shutdown record
  waits at most 2 s before the power off.
- 8080 dashboard: its ROS thread spins once at a time and survives an error.
  A rate subscription destroyed when the last page closed could land while
  the executor built its wait set; the error ended the thread, and the
  battery, rates, and every other ROS input stayed stale until the service
  restarted.
- 8080 battery pills hide when the page loses contact with the car, and a tab
  brought back from the background updates at once, so old figures never read
  as current.
- `racecar health` reads the battery floor from the same settings as the
  battery guard (`battery.load_config`); it read the source tree's copy while
  the guard read the installed one. `scripts/battery_curve.py` uses it too.
- `racecar log` and the 8080 feature choice keep their files in the car
  profile (`RACECAR_CONFIG_DIR`, `XDG_CONFIG_HOME`), like the rest of the
  car's settings. `launch_teleop.sh` reads the features after the ROS
  overlay. `racecar log config` saves through a rename.
- `racecar health shake` flags the same NVMe and PCIe kernel errors as
  `racecar health nvme`; it missed failed commands, buffer I/O errors, and
  link resets.
- 8080 Autonomy tile follows `RACECAR_AUTONOMY_CONF` when it reads the last
  run.
- Wall follow (8083) serves requests in parallel, like the other apps; one
  slow client held up the page's polling.
- Lab dashboard READMEs: saved tuning lives in the car profile, not
  `<name>.local.yaml`; retired dashboards dropped from the conflict lists.

## [0.9.1] - 2026-10-26

### Added

- Low-battery warning and safe shutdown: `scripts/battery_guard.py`, run
  by `racecar-battery-guard.service` from boot, apart from teleop. It
  estimates charge and time left from a measured discharge curve of the
  Gens ace 5000 mAh 2S battery (`racecar_neo_ros2_driver/battery.py`,
  `config/battery.yaml`), reads the cell count at boot, and measures the
  capacity of the battery in the car as it runs. Warns at 15 minutes
  left. At 7.1 V (3.55 V per cell, 30 s median) it counts down 60 s, then
  stops a recording, the driving apps, autonomy, and teleop, and powers
  off (`scripts/safe_shutdown.py`, `scripts/polkit/49-racecar-power.rules`).
  The countdown also starts at 5 minutes left (`shutdown_enabled`), and
  that one can be canceled once. Load correction: each reading is raised by
  30 mOhm times its current above 2.3 A, the idle current the curve was
  measured at (`r_internal_ohm`, `curve_amps`). Publishes `/battery/estimate`; logs a CSV under
  `<data root>/health/battery/`.
- Low-battery messages: a red line on every terminal of the car's user and
  in the tmux status bar, with the shell prompt redrawn after it
  (`scripts/battery_alert.py`); LOW / BATT / "!", the seconds left, and
  SHUT / DOWN on the dot matrix, and orange and red flashing on the LED
  strip (`scripts/battery_display.py`).
- `pit_node` inputs `/dotmatrix/alert` and `/led/alert`, shown ahead of the
  user's frames and the override flash while fresh.
- 8080 home page: battery time left (click for percent or the time the car
  turns off) and average power in the header, "Low battery" and "Shutting
  down" in the status pill, a countdown banner with Cancel shutdown, and a
  Turn Off tile in Core (`POST /api/shutdown`). `GET /api/battery`;
  `/ui/battery.js` shows the banner on the map viewer, the launch page, and
  the lab dashboards.
- `speed_cap` in `throttle.yaml`: speed clipped for every source at all
  times, 1.0 (off) by default; about 0.15 with the field firmware holds the
  car to about 1.0 m/s. The lowest active cap wins while mapping.

- Terminal app on port 8086 (`scripts/terminal.py`,
  `racecar-terminal.service`): a shell on the car in the browser, behind the
  racecar password (PAM, `/etc/pam.d/racecar-terminal`). Each terminal is a tmux
  session on its own socket (`tmux -L racecar-terminal`), so it survives a
  reload and can be attached from SSH; new terminals start in `~/jupyter_ws`.
  Logins come from the access point only unless `car.yaml` sets
  `terminal: {allow_lan: true}`. Split, resize, maximize, close, and Reset;
  Ctrl+Shift+E, O, X, and W; the layout is saved on the car, so a reload or
  another device shows the same terminals. Presets with start commands
  (four built in, the car's own saved, export and import), and Export of a
  terminal's text. Opened from the Terminal tile in Core, which replaces
  the Terminator placeholder. `ttyd` and `python3-pampy` join the setup
  packages; setup turns off the package's own `ttyd.service`.
- 8080 header: the car's date, time, and zone, and a network pill with a
  menu of every interface, its network, and address.
- `racecar status` rows for the battery guard and the terminal app;
  `racecar service status` lists both.
- `racecar health` (`scripts/health.py`): `power` samples EXT5V for 30 s
  and checks throttling, the PMIC alarm, the ARM clock, and the battery
  against the guard's floor; `nvme` checks the drive's mount and the data
  root, writes and reads back 256 MB, and reads free space, SMART (new
  unsafe shutdowns since the last report, counted, not warned), and kernel log errors. Each run
  saves `report.md`, `report.json`, and `samples.csv` under
  `<data root>/health/`; exit 1 on a FAIL.
- `scripts/battery_curve.py`: guard logs (joined across a restart) and
  capture CSVs to charge, capacity, the voltage drop per amp, the curve
  against the charge left, and the estimate replayed and scored at 15 and 5
  minutes, with `--r-internal` for a candidate value.
- Teensy link statistics: `pit_node` counts frames, CRC failures (always,
  not only with `require_crc`), lost frames from gaps in the Teensy's
  timestamps, bytes skipped while finding a frame, reconnects, and Teensy
  resets (`racecar_neo_ros2_driver/pit_link.py`), and publishes them on
  `/diagnostics` once a second from its reader thread. `racecar health
  link`, a `teensy link` row in `racecar status`, and a Link chip on 8080
  read them.
- `racecar health shake` and `poke` (`scripts/health_watch.py`): timed steps
  (each axis shaken and the deck tapped; each connector in
  `config/health.yaml` pressed and wiggled) while the 5 V input, throttling,
  USB, under-voltage, NVMe and PCIe errors in the kernel log, a data-root
  write each second, gaps over 50 ms in the PIT stream, and the `/scan` and
  RealSense rates are watched. Each fault is charged to its step. The car
  profile's `params/health.yaml` replaces the connector list.
- `racecar status` rows `ext5v` (one reading against 4.75 V and 4.85 V)
  and `nvme` (temperature, wear, media errors).
- `scripts/sudoers.d-racecar-nvme`, installed by `setup_user_env.sh` after a
  `visudo` check: `nvme smart-log -o json /dev/nvme0` without a password,
  for `racecar status`, `racecar health`, and `racecar disk`.
- `sysinfo.read_pmic_rails()`, `read_ext5v()`, `read_nvme_temp()`, and
  `read_nvme_smart()`.

### Changed

- Driver CPU at idle from about 1.15 cores to 0.29: `pit_node`,
  `imu_fusion_node`, `mux_node`, and `throttle_node` spin on rclpy's
  `EventsExecutor` (`racecar_neo_ros2_driver/spin.py`); `pit_node` skips
  telemetry topics with no subscriber (a new subscriber gets data within
  about 2 s, at the full rate) and computes the protocol CRC with
  `binascii.crc_hqx`; `imu_fusion_node` decodes only the newest sample of
  each source at its publish rate. Topics, rates, and messages are unchanged.
- The PIT frame rate on 8080 and in `racecar status` comes from `pit_node`'s
  link report instead of counting `/imu/lsm9ds1`; the six PIT topics are
  checked against 200 Hz (the firmware's telemetry timer) with an 80 percent
  floor.
- `pit_protocol.scan_for_packet` returns the bytes before a frame's magic on
  their own call, so every discarded byte is counted.
- 8080 Power chip: the Pi's 5 V input, read once a second while a page is
  open, with the lowest reading since the page opened; under-voltage and
  throttling now. An under-voltage alarm from earlier in the boot warns
  instead of showing red. The Data chip adds the drive's temperature; both
  it and the RTC chip refresh every 15 s instead of 60 s.
- 8080 hover tips end without a period.
- The lab dashboards in `scripts/dashboards/` (web teleop, line follow,
  wall follow, camera label) are held to the package's lint rules: flake8,
  pep257, ruff, black, and mypy (typed signatures). Only the retired
  dashboards kept on some cars stay excluded. `racecar lint` passes on the
  whole package again (black formatting, typing fixes in the calibration
  tools, `racecar disk`, the dashboard, and the sensor overview).

## [0.9.0] - 2026-10-24

### Added

- Data root: everything the car produces (bags, maps, sessions, captures,
  datasets, dashboard logs, health reports) goes under `/mnt/nvme/data` when
  the NVMe is set up, else `~/data`
  (`racecar_neo_ros2_driver/data_root.py`). `racecar-data.service` records
  it at boot; `RACECAR_DATA_DIR` in the units, login shells, and the
  `racecar` tool; `racecar data [path]`; a `data root` row in `racecar
  status` and a Data indicator on 8080. A new recording or map run refuses
  when the root cannot be written.
- `racecar disk` (`scripts/racecar_disk.py`): `status`, `setup` (a blank
  drive, or one mounted at `/data`, moved to `/mnt/nvme` without erasing;
  offers to copy `~/data`), `format` (type the serial), `check` (e2fsck).
  fstab line with a 45 s device timeout. `setup_ros2.sh` installs
  `nvme-cli` and `gdisk`.
- Car profile: this car's settings in `~/.config/racecar`, outside the
  driver folder (`racecar_neo_ros2_driver/car_profile.py`). Calibration
  writes `params/<name>.yaml`; launch reads it at launch, so a new value
  applies on a teleop restart with no rebuild; lab dashboard tuning is in
  `dashboards/<name>.yaml`; a replaced file is kept under `history/`.
  `racecar profile` (show, `path`, `migrate`, `export FILE`, `import FILE`,
  `check`); `setup_all.sh` runs `migrate`; teleop launch warns about unused
  files; a `car profile` row in `racecar status`.
- Features on the 8080 dashboard: Camera, Detections, and Autonomy tiles.
  The camera and detections are teleop subsystems; a change restarts teleop
  with the new set (`scripts/features.py`, `~/.config/racecar/features.conf`,
  reset each boot; `scripts/polkit/49-racecar-teleop.rules`). Autonomy stops
  (mapping asks to save first) or resumes the last run. Opening Line follow
  or Camera label with the camera off asks to turn it on.
- `racecar map resume`: start the last mapping or localization run again.
- Map viewer Clear trail button (`POST /api/trail/clear`).
- Autonomy and the driving apps (Web Teleop, Line Follow, Wall Follow) run
  one at a time. Opening a driving app on 8080 stops autonomy, saving a
  mapping run first; starting mapping or localization (map viewer, Autonomy
  tile, `racecar map start`, `load`, `resume`) closes the driving apps. Each
  page asks first (`GET /api/driving` on the map viewer).
- Safety-controller override on the 8080 dashboard: a toggle, with a
  warning, that lets `/drive` through `mux_node` with no controller. The 8080
  page and the web teleop, line follow, and wall follow pages
  (`scripts/web/override.js`) keep it alive and show its banner; it ends 2 s
  after the last of them closes, on Turn off, or on any controller button
  except LB (which still drives). `/mux/override` (session
  number) and `/mux/override_active` (latched); `override_timeout_sec` in
  `config/mux.yaml`. A red banner, the AUTO glyph, and an amber flashing LED
  strip show it is on.
- `racecar map` (`scripts/racecar_map.py`, logic in `scripts/map_control.py`):
  `start NAME [--from SAVED [--pose x,y,yaw]] [--force]`, `save`, `stop`,
  `load NAME [--pose x,y,yaw | --global] [--localizer]`, `recover`, `status`,
  `list`, `info`, `foxglove on|off`. Start and load write
  `~/.config/racecar/autonomy.conf` through a rename, restart
  `racecar-autonomy.service`, and wait for `/autonomy/status` to report the new
  session; they refuse when teleop is not running. `load` starts from
  `last_pose.yaml`, then the map's recorded start pose, then the origin.
  `--pose` takes negative values without `=`. Exit codes 0 ready, 1 failed,
  2 usage. Completion for actions and map names.
- `autonomy.launch.py` `extend:=STEM`: a mapping run that loads a saved pose
  graph at `pose` and keeps mapping into `map` (`AUTONOMY_FROM` in the mode
  file).
- `meta.yaml` records `start_pose` (the car's pose when the map was begun),
  `last_change` (the last scan added), and `extended_from`; resumed and
  extended runs carry them over.
- `scripts/setup_jupyter.sh` creates `~/data/maps` and links
  `~/jupyter_ws/maps` to it.
- `autonomy_node` sends AMCL's start pose again on `/initialpose` with a
  spread (`start_spread_xy_m` 0.25, `start_spread_yaw_deg` 10 in
  `config/autonomy.yaml`) once AMCL is up, so the scan corrects a start
  pose given as a parameter (which AMCL takes with no spread); `localized`
  waits for it. Autosaves give `map_saver_cli` 10 s to receive the map,
  report its error, and skip a timed autosave within 10 s of another.
- `localized` hysteresis: localization becomes localized at 0.6 of the
  spread limits and stops above them (`autonomy.Limits.enter_fraction`).
  A localization run that stops unlocalized flags `last_pose.yaml`
  (`localized_at_stop: false`); `racecar map start --from` then needs
  `--pose`, and `load` warns.
- `autonomy.launch.py` gives `foxglove_bridge` 2 s to stop after SIGINT and
  again after SIGTERM; with a client connected it can ignore SIGINT, which
  took 15 s of the unit's stop.

- `racecar-autonomy.service`, installed by `setup_services.sh` but not
  enabled: SLAM on top of teleop (`After=`, `BindsTo=`, `PartOf=` teleop),
  its mode from `~/.config/racecar/autonomy.conf` through
  `scripts/launch_autonomy.sh` and `scripts/autonomy_args.py`; `ExecStop`
  autosaves through `/autonomy/autosave` (`scripts/autonomy_stop.py`);
  `Restart=always` with a start limit, and a restart with the same session
  resumes mapping from the autosave (`resume:=` in `autonomy.launch.py`,
  `mapping_pose.yaml` each second). `foxglove:=true` (`AUTONOMY_FOXGLOVE=1`)
  adds `foxglove_bridge` with `config/foxglove.yaml` (view only, no camera
  streams, `/initialpose` the one client topic).
  `scripts/polkit/49-racecar-autonomy.rules`, installed by
  `setup_user_env.sh`, lets the `racecar` user start, stop, and restart that
  unit without sudo.
- `autonomy_node`, started by `autonomy.launch.py` in every mode: the SLAM
  interface `/autonomy/pose` (20 Hz, map frame), `/autonomy/status`
  (transient local; `localized` from `map -> odom`, a scan within 0.5 s, and
  the localizer's pose spread), `/autonomy/save_map` and `/autonomy/autosave`
  (pose graph, `.pgm`/`.yaml`, `meta.yaml`); autosave every 60 s while
  mapping, `last_pose.yaml` every 5 s while localized; `mode: off` on exit.
  `config/autonomy.yaml`. `autonomy.launch.py` takes `map:=` for mapping,
  `session:=`, and `pose:=global` (AMCL searches the whole map).
- `throttle_node` clips speed to `mapping_speed_cap` (0.02, the firmware's
  floor) while `/autonomy/status` reports mapping, and lifts it on any other
  mode. `mapping_steering_cap` clips steering the same way, before the trim;
  1.0 (off) by default.
- `launch/autonomy.launch.py`, run beside teleop (`racecar launch
  autonomy`): `mode:=mapping` runs slam_toolbox (async); `mode:=localization
  map:=NAME` runs AMCL with map_server, or the slam_toolbox localizer with
  `localizer:=slam_toolbox`; `pose:=x,y,yaw` sets the start pose (default the
  map origin). Each under a Nav2 lifecycle manager. Configs
  `slam_mapping.yaml`, `slam_localization.yaml`, `amcl.yaml` (base_link,
  laser range 0.3 to 12 m past the antenna self-returns; scan matching
  weighted toward the odometry: `angle_variance_penalty` 0.03,
  `distance_variance_penalty` 0.1, floors 0.5 and 0.3; AMCL odometry noise
  `alpha1` to `alpha4` 0.02 and laser `sigma_hit` 0.1, `z_hit` 0.9, `z_rand`
  0.1 in place of the Nav2 defaults), each with a
  `.local.yaml` override. Maps live in `~/data/maps/<name>/`
  (`racecar_neo_ros2_driver/maps.py`, `RACECAR_MAP_ROOT`).
- `/autonomy/global_localization` (`std_srvs/Trigger`): with AMCL, search the
  whole map, as `pose:=global` does at start; the search ends once AMCL's
  spread has widened and then narrowed within the limits.
- `slam_session.py` keys `e` (a timed note in `events.csv` and the report)
  and `g` (the global search); `status.csv` gains `pose_sd_deg`; a taped
  file's `point X Y` line sets the car point the tape was measured from.
- `localized` in localization also needs the live scan to fit the map:
  `autonomy_node` scores `fit_beams` (180) returns `fit_rate_hz` (2) times a
  second against `/map` (share within 0.1 m of a wall, averaged over 2 s);
  it drops under `localized_min_fit` (0.5) and returns at
  `localized_enter_fit` (0.65). A car carried to another spot no longer
  reports `localized` at the old pose. `/autonomy/status` gains `scan_fit`.
- Web map viewer on port 8084 (`scripts/mapview.py`, `mapview.html`,
  `racecar-mapview.service`): the live map with the car's pose, trail, and
  scan; mode, localized, scan fit, and a throttled or hot warning; start
  (or extend, with the car's position dragged onto the saved map), save,
  stop, load, and keep through `racecar map`; set pose by dragging; Find me.
  No JavaScript libraries; the page never drives the car. Subscriptions
  exist only while a browser polls (0.1% of a core idle, 6.6% polled).
- `map_control.map_rows`: the map list as data, shared by `racecar map list`
  and the viewer.
- `racecar status` autonomy section: the unit's state, and while it runs the
  pose rate, mode and map, localized, scan fit, spread, and saves.
- Dashboard (8080) Autonomy card from `/autonomy/status`, with a link to the
  map viewer.
- `racecar service` lists `racecar-mapview` with the core units and shows
  each unit's address and the autonomy unit; `setup_services.sh` installs and
  enables the map viewer.
- `config/foxglove_layout.json`: a Lichtblick layout (top-down map, scan,
  particles, and pose; status table; pose plot), installed with the config.
- The lab dashboards (webteleop, linefollow, wallfollow) ship in
  `scripts/dashboards/` and are tracked here; `setup_dashboards.sh` installs
  their units without cloning. Saved tuning goes to `<name>.local.yaml`
  (gitignored), logs to `~/data/dashboards/<name>/`. Internals in
  `docs/dashboards.md`; tests in `test/test_dashboard_*.py`.
- `edgetpu_node` pauses inference while mapping (`pause_while_mapping`);
  `racecar status` reads the Coral row as paused.
- Docs: map quality, localization state, and localizer choice in
  `docs/troubleshooting.md`; Foxglove bridge and mapping limits in
  `docs/advanced-settings.md`; map viewer and mapping steps in README.
- `slam_session.py replay` writes `map_odom.csv` and, with `--autonomy`,
  `status.csv`, and reports how long `localized` disagreed with the scan
  fit.
- `scripts/validation/live_fit.py` (a parked car's localized pose against
  the live scan and the best fit around it) and `compare_maps.py` (an
  extended map's walls against the map it came from, with an overlay).
- `scripts/validation/slam_session.py`: a SLAM test session in one terminal.
  It stops the teleop service and starts teleop (EdgeTPU off, camera on or
  off), the autonomy launch, `foxglove_bridge` limited to the SLAM topics
  (`foxglove_validation.yaml`), a bag of the SLAM topics, and a load
  recorder, each logging to `~/data/slam_eval/sessions/<time>-<mode>-<name>/`.
  Keys while driving: mark a pose, save the map, time a save (the longest gap
  in `/pose` while slam_toolbox serializes), quit. On quit it stops them in
  order, saves a mapping run, and writes `report.md` (load, map size and
  cells, odometry correction from the bag, loop lines, timed saves, marks,
  storage) and `map.png`. Saves go through `/autonomy/save_map`;
  `--edgetpu on` keeps the EdgeTPU running for load tests. It warns below 10 GB free or above 80% used and
  refuses to start below 3 GB. `replay SESSION TAG --set key=value` runs a
  mapping bag through slam_toolbox with parameter overrides on its own ROS
  domain and writes a map and report per variant; localization runs replay
  through AMCL or the slam_toolbox localizer (`--localizer`) on the run's map,
  so both score on the same drive. `scan_fit.py` scores how far scan points
  land from the map's walls at the localizer's pose (median, share within
  100 mm, worst stretch); session and replay reports include it.
- `scripts/validation/slam_eval.py`: `save NAME` (pose graph and
  `.pgm`/`.yaml`), `load` (CPU per node, all-core busy, SoC temperature,
  throttling, ARM clock, to a CSV), `mark LABEL` (map pose with the car
  stopped on a floor mark), `report` (repeat-visit spread and distances
  against taped pairs), `quality` (occupied, free, and unknown cells of a
  saved map). Records go to `~/data/slam_eval/`.
- `package.xml` runs on `slam_toolbox`, `nav2_amcl`, `nav2_map_server`,
  `nav2_lifecycle_manager`, and `std_srvs`.
- `setup_ros2.sh` installs `ros-jazzy-slam-toolbox`,
  `ros-jazzy-nav2-map-server`, `ros-jazzy-nav2-amcl`, and
  `ros-jazzy-nav2-lifecycle-manager`.
- `calibrate_odom.py`, the `odom` step of `racecar calibrate`, referenced to
  the lidar: each run is bracketed by two scans at rest, and scan matching
  gives the car's true motion, so the car may stop anywhere. Gyro yaw scale
  from 3 circles (heading modulo one turn from the lidar, turn count from the
  gyro; a scale outside 0.8 to 1.25 is refused as an `imu.gyro_scale`
  error); encoder speed scale from a straight drive of at least 2 m toward a
  wall. Writes `odom.local.yaml` (`odometry.yaw_rate_scale`,
  `odometry.speed_scale`) and warns when `/odom/integrated` disagrees with the
  gyro it integrates. `--check`: `/odom/integrated` against the lidar over 2
  circles (within 1%, warn to 3%) and a straight drive (within 2%, warn to
  5%), with a scan-match quality gate, and the scales `pit_node` is running
  compared with `odom.local.yaml` (FAIL when teleop was not restarted).
  `calibrate_common.write_local_yaml(merge=True)` keeps a file's other
  parameters.
- Turning correction in the integrated odometry: with no center differential
  the encoder reads the mean of the rear and front axle speeds, so `pit_node`
  divides it by 1 + k (1/cos delta - 1), delta from the gyro (atan(wheelbase
  x yaw rate / speed)), above 0.1 m/s and capped at `odometry.max_steer_deg`.
  New per-car parameters `odometry.turn_gain` (default 0, off) and
  `odometry.wheelbase_m` (0.230). The steering step fits k from its curved
  runs against its straight runs and prints it; k is set by hand in
  `odom.local.yaml`.
- `calibrate_lidar.py` measures the lidar yaw from the direction of travel:
  from three placements the car drives itself forward and back while RB is
  held, and each forward leg's scan match gives the yaw that lines the
  laser's motion up with the direction `/odom/integrated` says the car went.
  Reverse legs return the car and are reported, not counted. The mean is
  written to `frames.local.yaml` when its standard error is 0.15 deg or
  less, otherwise another placement is asked for. `--check` drives one
  placement (within 0.5 deg, warn to 1); `--analyze` recomputes from
  recorded placements. The hand-squared wall method moves to `--wall`. The
  shared driver holds RB from the first move to the last, through pauses.
- `calibrate_steering.py`, the `steering` step of `racecar calibrate`: the
  car drives one constant-steering arc per command (0, +/-0.25, +/-0.5,
  +/-1.0) by itself while RB is held; curvature comes from the lidar rest
  scans before and after (2 sin(heading / 2) / chord), and the drift at 0
  over the slope near center (+/-0.25) gives the command that drives
  straight. Writes `steering_trim` to `throttle.local.yaml` unless the change
  is below the servo's resolution (0.01), and prints the command-to-curvature
  table. `--check`: straight drift within 1 deg/m; up to 5 deg/m warns and
  names servo and linkage play; beyond fails as a mechanical fault; and the
  trim in use.
- `throttle_node` parameter `steering_trim` (default 0), added to every
  steering command after `max_steering` and clamped, so every source drives
  straight at steering 0.
- `calibrate_dynamics.py`, the `dynamics` step of `racecar calibrate` (no
  check; runs only when named): measures the car for the simulator. The car drives five fixed runs
  by itself while RB is held (straight at speed 0.25, 0.5, 1.0; right-turn
  and left-turn circles at full lock at 0.25, run separately for small
  spaces), each recorded as a bag and analyzed: steady speed, time to 90%,
  stop distance and time; turning radius per side from chained lidar scan
  matches (deskewed with the odometry), Ackermann inner and outer wheel
  angles, outer front tire track diameter, encoder over-read in turns;
  center-to-lock steering time per side from the yaw rate, summed for lock
  to lock. RB is required only while the car is commanded to move. Writes
  `config/dynamics.local.yaml`; `--analyze` re-analyzes recorded runs.
- Calibration prompts offer `b` to redo the previous step: between steps in
  `racecar calibrate` and `racecar calibrate check`, and within each tool for
  its runs (odometry, steering, dynamics), IMU poses, and magnetometer axes.
  A run stopped by releasing RB, or whose measurement fails, is offered again
  instead of being dropped. Shared loop: `calibrate_common.run_sequence()`.
- `racecar calibrate status` shows one block per step: name, state, date,
  backup state, and the stored values. On a terminal the state is green when
  calibrated and backed up, yellow when the backup is missing or differs or
  dynamics is not measured, and red when a sensor runs on its committed
  defaults.
- `config/throttle.yaml` documents how a normalized speed becomes m/s in the
  firmware (floor 0.5 m/s, ceiling 1.0 m/s indoors and 4.0 m/s in the field).
- `scripts/calibration/scan_match.py`: 2D point-to-line ICP with trimmed
  correspondences (numpy, scipy KD-tree), scan helpers shared with
  `calibrate_lidar.py`, and pose algebra between the laser and `base_link`.
  `python3-scipy` added to `package.xml`.
- `scripts/analyze_odom.py`: judges odometry test runs from bags
  recorded with `racecar log` (`/odom/integrated`, `/odom`, `/motor`):
  `circle` (heading closure within 5 deg of 360), `straight --tape-m`
  (distance within 5%, either direction, with heading drift in deg/m),
  `turn --radius-m` (encoder over-read against laps x 2 pi R, curvature,
  steering command), and `cpu --baseline` (live `pit_node` CPU, under 10%
  added). Output in the `racecar calibrate check` PASS/WARN/FAIL format.
- Integrated odometry in `pit_node`.
  `racecar_neo_ros2_driver/odometry.py` integrates each telemetry frame's
  encoder speed and gyro yaw rate as a unicycle at `base_link`, re-estimates
  the gyro bias while the wheels are stopped (heading held meanwhile), and
  holds the pose across input gaps. `pit_node` publishes TF
  `odom -> base_link` and `/odom/integrated` at 50 Hz, stamped with the
  sample time; settings in `config/odom.yaml` (`odometry.*`), loaded by
  `pit.launch.py`. A separate node measured 35% of a core (15.7% under the
  `EventsExecutor`, 11.1% with one subscription); the publishing alone costs
  3.3%, so it runs inside `pit_node`, which already holds the decoded data.
  The reader thread publishes on a running 20 ms deadline: a 50 Hz rclpy
  timer took `pit_node` from 52.5% to 67.3% of a core, the reader thread to
  60.3%. `/odom` is unchanged.
- Telemetry stamped with the Teensy's sample time.
  `racecar_neo_ros2_driver/teensy_clock.py` maps each frame's
  `micros()` onto ROS time: it unwraps the signed 32-bit counter (35.8 min
  wrap), takes the offset as the minimum of receive minus Teensy time over a
  10 s window (the least-delayed frame), never steps backwards, and restarts
  when the two clocks disagree by more than 0.5 s (a Teensy reset, a
  reconnect, a Pi clock step). `pit_node` stamps `/imu/lsm9ds1`,
  `/imu/lsm9ds1/raw`, `/mag`, `/mag/raw` and `/odom` with it in place of the
  Pi receive time, which jittered by up to 17 ms because the serial link
  delivers frames in bursts. `use_teensy_stamps: false` in `pit.yaml` goes
  back to receive time.
- `racecar calibrate`:
  `scripts/calibration/calibrate.py` runs the calibration tools in order (IMU,
  magnetometer, RealSense IMU, lidar yaw), each run or skipped at a prompt,
  then prints old and new values, copies the changed `.local.yaml` files to
  `~/.config/racecar/calibration/`, and offers a teleop restart.
  `racecar calibrate status` lists each calibration's date and backup state.
- `racecar calibrate check`: each tool's `--check` against the live sensors,
  the last step of car prep. `calibrate_imu.py` and
  `calibrate_realsense_imu.py` check gravity within 1% and gyro under
  0.01 rad/s at rest. `calibrate_mag.py --check` fits `/mag` from one flat
  turn to a circle about the turning axis: off-center under 10% of the
  radius (hard iron), round to 5% (soft iron), with `/mag/raw` fitted
  alongside for contrast; field strength outside 20 to 70 uT warns. Each
  check writes its criteria (measured, limit, PASS/WARN/FAIL/INFO, advice) to
  a JSON report (`--report`), and `racecar calibrate check` ends with a
  summary of every criterion, colored green, yellow, and red on a terminal
  as in `racecar status` (`NO_COLOR` opts out), and lists steps skipped or
  not reached. The lidar wall angle passes within 0.5 deg, warns to 2 deg
  (hand-squaring precision), and fails beyond. Prompts
  read one line at a time, so a scripted run (one line per prompt) completes.
- `docs/troubleshooting.md`: the magnetometer reads about 2.07x Earth's field
  on the reference car, matching a +/-8 versus +/-4 gauss sensitivity
  mismatch; heading is unaffected.
- Accelerometer scale for both IMUs. `calibrate_imu.py` and
  `calibrate_realsense_imu.py` fit per-axis bias and scale from the six
  orientations and refuse a position held wrong; `pit_node`
  (`accelerometer.scale`) and `imu_fusion_node` (`realsense_accel_scale`)
  apply (raw - bias) * scale, unit by default. On the reference car the
  RealSense read gravity as 9.03 m/s^2 (8% low).
- Watchdog restart policy. A 60 s startup
  grace, until a node's topic has been seen once, stops the restart storm in
  which the watchdog's first poll, run before DDS discovery listed teleop's
  topics, killed and relaunched every node (8 of 88 log sessions on the
  reference car). Restarts back off 30, 60, 120, 240 s and stop after 5 that
  do not hold 60 s of health (`gave_up`), re-armed by replugging the device,
  recovery, or a teleop restart. Logs on state changes with a 10 min reminder
  in place of a warning every 5 s poll; one appended `restart_<node>.log` per
  node. `launch_teleop.sh` records its launch arguments so subsystems
  disabled with `<name>_enable:=false` are not restarted. One `/proc` scan per
  poll replaces seven `pgrep` calls.
- `watchdog_state.json` in the session log directory, read through
  `sysinfo.read_watchdog_state()`: `racecar status` adds a `watchdog nodes`
  row and the dashboard's node cards show give-ups, missing devices, and
  restarts.
- Static frame tree.
  `urdf/racecar_neo.urdf.xacro` defines `base_link` (floor under the rear axle
  midpoint), `laser` (yaw 180 deg), `imu_link` (labels the optical-axis IMU
  data), `camera_bottom_screw_frame`, and `camera_link`, which joins the
  RealSense driver's own subtree. Offsets come from `config/frames.yaml` in
  millimeters and degrees, with per-car keys in `frames.local.yaml`, loaded by
  `racecar_neo_ros2_driver/frames.py`. `launch/frames.launch.py` runs
  `robot_state_publisher` with respawn (5 retries); `teleop.launch.py`
  includes it behind `frames_enable`. Values are measured on a reference
  car except the lidar x position and the ride height, which are CAD values;
  the IMU and camera heights replace CAD values about 7 mm too high.
- `calibrate_lidar.py`: lidar yaw from a line fit to a flat wall ahead,
  written to `frames.local.yaml`; `--check` for a pass or fail report.
  `calibrate_common.update_local_values()` sets keys in a plain local YAML
  while keeping the others.
- `package.xml` exec depends: `robot_state_publisher`, `xacro`, `python3-yaml`.

### Changed

- Bags go to `bags/` under the data root (was `/data`, else `~/logs/bags`);
  maps, `slam_eval/`, lab dashboard logs, and the camera label dataset
  (`datasets/camlabel`) follow the data root. `~/jupyter_ws/data` and
  `~/jupyter_ws/maps` link to it.
- `config/*.local.yaml` and the dashboards' `.local.yaml` files in the
  driver folder are no longer read; run `racecar profile migrate` once.
  `racecar calibrate` no longer copies results to
  `~/.config/racecar/calibration/`; `racecar calibrate status` shows the
  profile path and no backup state.
- Detections (EdgeTPU) are off at boot; turn them on in Features on the 8080
  dashboard. Teleop launches with `realsense_enable` and `edgetpu_enable`
  from the Features choice.
- Web teleop: the Drive and Tune cards sit under the sensor row, above
  Battery and Compass.
- 8080 tile labels capitalized (Map Viewer, Web Teleop, Line Follow, Wall
  Follow, Camera Label, Safety Override); shorter tooltips.
- The web dashboard (8080) is an apps page: one tile per app (icon and name,
  description on hover; a white border while running, gold and an alert
  mark while starting, crimson and a cross when failed; orange on hover).
  Opening an app starts it when stopped and shows a loading page until its
  port answers (`/launch`, `GET /api/ready`, `POST /api/open`). Opening a
  driving dashboard while another runs asks before stopping the other; the
  separate lab-dashboard panel is gone. System status has a Basic view
  (battery voltage and current, then icon, name, rate, and mark per node;
  details on hover or tap) and the Advanced view;
  a Refresh button reloads the status at once (`/api/status?refresh=1`).
- `pit_node` publishes `/battery/state` (`sensor_msgs/BatteryState`), the
  1 Hz means of battery voltage and current; discharge current is negative,
  as the message defines.
- The web dashboard has an Overview section: color and depth previews, the
  lidar from above, IMU rotation rates and encoder speed over 30 s, and
  charts of battery voltage, battery current, CPU temperature, and memory in
  use over 2 hours (10 s means, `GET /api/history`). Its feeds (`scripts/overview.py`, `GET /api/overview`)
  subscribe only while the section is open and close 10 s after the last
  request.
- Depth previews (web dashboard Overview, web teleop) draw pixels with no
  depth reading in gray instead of black, so the D435i's stereo blind strip
  on the left edge no longer reads as an object; troubleshooting explains
  the strip ("Depth view gaps").
- The map viewer can replace a map that already exists: Start or Extend
  with a taken name asks `"{name}" exists. Replace it?` and runs `racecar
  map start --force`, which moves the old map aside.
- Line follow (8082), wall follow (8083), and camera label (8085) use the
  shared look and charts: dark only, the RACECAR Neo mark, plain-word
  tooltips and labels. Wall follow gains a Stop button and drops its theme
  switch; camera label drops the old branding and serves the shared files.
  Charts can mark spans (the line-lost strip) and keep edge labels inside
  the plot. A lab dashboard whose service stops (for example when another
  driving app opens) shows a closed screen with a button back to the apps
  page (`scripts/web/lost.js`).
- The web dashboard measures topic rates, nodes, and app states only while a
  page polls it, and stops 15 s after the last request: about 0.6% of a core
  with no page open, against about 41% before. The Overview's camera tiles
  start paused (Show camera), so an open Overview without them adds about
  14 points of a core instead of about 34.
- Web teleop (8081) has the simulator sensor dashboard's cards, read from
  ROS topics: IMU (`/imu/fused`), battery (`/battery/state`), compass
  (`/mag`), dot matrix editor and preview (`/dotmatrix/pixels`, `/text`,
  `/frame`), and LED strip editor and preview (`/led/pixels`), alongside the
  camera, detections, lidar, encoder, drive pad, tuning, and logs; restyled
  to the shared look. The time charts of 8080 and 8081 share
  `scripts/web/charts.js`; pages link the shared files with
  `?v=webui.ASSET_VERSION` so a changed file reaches browsers at once.
- The web dashboard groups apps as Core (map viewer, JupyterLab; started at
  boot; in the order Terminator, JupyterLab, map viewer) and Utilities (the
  four lab dashboards). Clear apps stops every
  utility to free the CPU (`POST /api/clear-apps`). The loading page has one
  Cancel button, which closes the tab. A refused start or stop names its unit.
  Clear log hides the watchdog lines so far without deleting the file
  (`POST /api/clear-log`, a `watchdog.cleared` mark beside the log). The
  Basic view groups indicators as battery, sensors, compute, actuation, and
  autonomy, and adds the LED strip (on while a program publishes
  `/led/pixels`).
- Battery in place of pack in user-facing text, `racecar status` rows
  included ("Battery voltage", "Battery current").
- `camlabel` (camera frame capture and labeling) ships in
  `scripts/dashboards/camlabel_dashboard/` on port 8085 as
  `racecar-camlabel.service`; it no longer counts as retired. It runs
  alongside the driving dashboards, and the dashboards permission rule now
  covers it.
- The web dashboard (8080) and map viewer (8084) use one shared style,
  served at `/ui/` by `scripts/webui.py` from `scripts/web/` (`rcn.css`,
  bundled Barlow and JetBrains Mono fonts, logos, icons): dark only, status
  shown as color, icon, and word. The map viewer's canvas and map list
  thumbnails use the same dark map colors. The 8080 page is a home page with a
  tile per dashboard and a panel that activates one lab dashboard.
- README: recordings belong on the NVMe (`/data`), not the SD card, with the
  `ros2 bag record -o /data/...` and `rsync` steps.
- `/autonomy/save_map` writes into `<map>/save.tmp/` first; when the folder
  holds another run's map, those files move to `<map>/previous/<time>/`
  before the new ones replace them.
- IMU topics use REP-103 body axes (x forward, y left, z up): `/imu/lsm9ds1`,
  `/imu/lsm9ds1/raw`, `/imu/fused`, `/mag`, and `/mag/raw`, all in
  `imu_link`, which now has no rotation from `base_link`. `pit.yaml` remaps
  the LSM9DS1 accel and gyro (X = +LSM_X, Y = +LSM_Y, Z = -LSM_Z) and, for the
  first time, the magnetometer (X = -M_X, Y = +M_Y, Z = -M_Z);
  `imu_fusion_node` remaps the RealSense IMU after its calibration
  (`realsense_axis_order`, `realsense_axis_sign`). `/imu/realsense` keeps the
  camera's optical axes. The odometry reads yaw rate from body z
  (`odometry.yaw_rate_axis` 2, sign +1). The LSM9DS1 calibration poses follow
  body axes. Breaking: code that read the IMU topics in the camera's optical
  axes (x right, y down, z forward) must change, and a car's
  `lsm9ds1_cal.local.yaml` and `lsm9ds1_mag_cal.local.yaml` from before this
  change need `racecar calibrate imu mag` again; `realsense_cal.local.yaml`
  stays valid. Bags recorded before it analyze with the old axis
  (`calibrate_dynamics.read_bag(axis=1, sign=-1.0)`).
- Calibration instructions rewritten: one instruction per line, full
  sentences, durations and distances in seconds and meters, setup lines split
  one per line under `Setup:`. Run under `racecar calibrate`, the tools no
  longer print their own backup and teleop restart commands, which the session
  does itself. The `calibrate` entry in `racecar help` is reworded.
  The tools print bare messages without the ROS log prefix and report
  progress every 5 seconds. The magnetometer plots open only when
  a display is available. The teleop restart prompt says it uses `sudo`.
- American English spelling throughout code, comments and docs (center, color,
  meter, tire, gray, behavior). The magnetometer check criterion is now
  `center offset`.
- Calibration tools moved from `scripts/` to `scripts/calibration/`; the
  `ros2 run` names are unchanged. Per-axis accelerometer bias is now
  (up + down) / 2 from that axis's two orientations, in place of the mean of
  all six.

### Fixed

- One-shot setup on a new car (`setup_all.sh`): installs `raspi-config`,
  `rpi-eeprom`, `vcgencmd`, NetworkManager, avahi, polkit, matplotlib,
  `xacro` and `robot_state_publisher`, which the code needs but only some
  images carry; `setup_raspi_config.sh` writes `config.txt` and the EEPROM
  keys even without `raspi-config`, and sets `usb_max_power_enable=1`; the
  Coral M.2 driver installs on every Pi 5, so a card fitted after setup
  works; `setup_all.sh` refuses to run as root, as another user, or from
  another folder; `apt-get update` runs first and the ROS apt source lookup
  retries and falls back to a known version; `sllidar_ros2`, JupyterLab and
  the notebook packages, and `luma.led_matrix` are pinned; a failed
  dashboard install is reported; the udev trigger is limited to the
  racecar rules' subsystems; the run ends with a reboot notice. Ubuntu
  Desktop 24.04 is the supported image.
- `racecar disk check` starts again the units it stopped, with sudo when
  polkit does not allow it.
- `calibrate_mag.py` failed its fit ("Fit failed with N samples") whenever
  the car's hard iron exceeded the field, leaving zero field outside the
  ellipsoid: the quadric's constant term was fixed at 1, which made the fitted
  matrix negative definite. The fit now centers the samples on their mean
  first and adds it back to the offset. The reference car crossed that line
  on 2026-10-04 (raw circle 110.6% off center).
- `racecar test` ran no tests since 0.8.2: the cleanup in `7ebc79c` removed
  `tests_require=['pytest']` from `setup.py`, so colcon fell back to unittest,
  found nothing, and reported success. `setup.py` now declares
  `extras_require={'test': ['pytest']}`; the suite runs 946 tests.

### Changed

- `docs/troubleshooting.md`, "Boot brownout with ethernet attached": new
  "Root cause and repair" subsection. On the affected car the 5 V brownout
  came from an intermittent buck to Pi GPIO 5 V wire, fixed by replacing it
  on 2026-10-03 (EXT5V 4.914 V mean, 0 undervoltage events with the harness
  flexed), plus a post-repair check. The unseated BEC bulk capacitor stays
  listed as a known cause on other cars. Brownout references in the
  troubleshooting guide point to the fix.
### Removed

- `racecar service update` and `setup_dashboards.sh --update`, and the
  dashboard version pin (`RACECAR_DASHBOARD_VERSION`): the dashboards ship
  with the driver.


## [0.8.3] - 2026-09-22

A `racecar status` cleanup, so its verdict matches whether the car is
usable.

### Added

- `racecar status --strict`: exit 1 unless every requested check is `OK`,
  the rule that was the default through 0.8.2.
- A sample column on every sensor and actuator rate row, tab-separated from
  the rate: acceleration and field vectors, pack volts and amps, lidar
  returns and median range, RC channels, top detection, image size and
  center depth, drive command. The RealSense streams are read once after the
  sample window, so the decode costs no rate.
- OK, WARN and FAIL marks in green, yellow and red, and a colored `RESULT`
  in the summary, on an interactive terminal. `NO_COLOR` turns it off.
- `--json` output carries `result`, `strict` and each check's `data`.
- `sysinfo.read_cpu_times`, `sysinfo.parse_cpu_times`,
  `sysinfo.read_arm_clock`.

### Changed

- `racecar status` exits 1 only when a check fails; `WARN` and `SKIP`
  exit 0.
- A stream below its floor warns; only one below 2 Hz fails. Coral at 8.6 of
  15 Hz is a warning, not a failure.
- A stopped stack fails every rate row as not published, rather than
  skipping them.
- The system `load` row is now `cpu`: busy share of all cores over one
  second, excluding the diagnostic's own time, plus the firmware ARM clock
  against its maximum. It warns at 90 percent and never fails. See
  `docs/troubleshooting.md`, "CPU busy share", for the 2.18x load reading
  that prompted it.
- Two eth0 IPv4 addresses, or an IPv6 default route in static mode, warn
  rather than fail; dual mode can be deliberate.
- The sticky PMIC under-voltage alarm warns rather than fails. A live dip
  still fails the `throttling` row.
- Rate rows read `58.6/60 Hz`; the "; from /diagnostics" and "; shared
  Teensy frame" annotations are gone, as are the separate IMU magnitude,
  pack voltage range, lidar sample and RC channel rows, now folded into their
  sensor rows.
- `racecar help` gives the real default window (5.0 s, not 2.0).
- Version 0.8.3 in `setup.py`, `package.xml` and the `DASHBOARD_VERSION`
  pin. The teleop, linefollow and wallfollow forks carry a matching
  `VERSION` and `v0.8.3` tag.

### Removed

- `sysinfo.read_loadavg` and `sysinfo.cpu_count`, used only by the old load
  row.

### Fixed

- `setup.py`, `package.xml` and the `DASHBOARD_VERSION` pin read 0.8.2. The
  0.8.2 release was merged and tagged still reading 0.8.1; the `v0.8.2` tag
  keeps that content, since moving a published tag would rewrite history.

## [0.8.2] - 2026-09-22

Cleanup release: a whole-repository audit against the development rules, the
bugs it surfaced, and on-car verification of items earlier releases left open.

### Added

- **`racecar lint`**: runs `ruff check`, `black --check` and `mypy` from the
  package root with the settings in the new `pyproject.toml` (99 columns,
  single quotes, typed signatures). `setup_dev_tools.sh` installs pinned
  `ruff==0.16.8`, `black==26.5.1` and `mypy==2.3.1` per-user, and
  `setup_user_env.sh` puts `~/.local/bin` on `PATH`, so every car runs the
  same checks.
- **Per-car overrides for `pit_node` and `imu_fusion_node`**: each shipped
  YAML (`pit`, `lsm9ds1_cal`, `lsm9ds1_mag_cal`, `imu_fusion`, `realsense_cal`)
  is followed by its gitignored `config/<name>.local.yaml` when present, through
  `single_node_launch(extra_yamls=...)`.
- `racecar build` removes dangling symlinks under the package's `build/` and
  `install/` trees before colcon runs. A deleted source otherwise breaks the
  `setup.py` glob on every car built with `--symlink-install`.
- `setup_dashboards.sh` stops, disables and removes the units of the retired
  camlabel, eps, pursuit and smartfollow dashboards.
- `imu_fusion_node` parameter `realsense_topic`, replacing a hard-coded name.
- `docs/troubleshooting.md` sections: LSM9DS1 axis mapping, EdgeTPU inference
  rate and threshold, Gamepad hid_nintendo blacklist, Lidar /scan stalls.
- Tests for the calibrators, `launch_common`, `sysinfo`, IMU fusion, gamepad
  mapping, mux arbitration, the watchdog restart decision and `pit_node`
  display bits; pure helpers were extracted from the nodes to reach them.

### Changed

- Calibration utilities write `config/<name>.local.yaml` (source and install
  share) instead of the tracked defaults, write only the keys the node
  declares, and print a backup reminder for `~/.config/racecar/calibration/`.
  `calibrate_imu.py` and `calibrate_realsense_imu.py` share
  `scripts/calibrate_common.py`.
- `setup_networking.sh` no longer passes `--force` to `setup_eth.sh`, so the
  eth0-SSH guard applies. Run it from the console or over wlan0.
- `racecar status` no longer requires `/dev/spidev*`; the dot-matrix check
  needs only `dotmatrix_node`. The dashboard's dot-matrix card watches
  `/dotmatrix/frame`, and unsupervised nodes show gray.
- `edgetpu_node` reports `hardware_id` `coral_edgetpu_m2`; its code default
  `score_threshold` is 0.4, matching the YAML.
- `package.xml` declares the runtime dependencies the nodes import.
- All Python is black-formatted and every signature in the package, launch
  files and scripts is typed. Test files are renamed to mirror their sources.
- Comments and docs: ASCII only, noun-phrase headings, stale hardware
  references (Maestro, `imu_node`, USB Coral, SPI display, firmware without
  CRC) and version-history comments removed.

### Fixed

- The measured LSM9DS1 calibration was applied by copying it over tracked
  files, so any checkout silently reverted it; this car was running on zeros.
  It now lives in the gitignored `.local.yaml` files.
- `teleop.launch.py` passed `pit_config` to `pit.launch.py`, which ignored it.
- `calibrate_mag.py` wrote a zero bias and identity matrix over the existing
  calibration when it had under 100 samples; it now writes nothing and exits 1.
- `RTC_VCHG_UV=0` skipped the RTC step but left an existing
  `dtparam=rtc_bbat_vchg=` line, so charging stayed on. It now removes the line.
- `setup_raspi_config.sh` added an `enable_uart=0` on every Ubuntu run; it now
  leaves exactly one `enable_uart=1`.
- `racecar` help and completion listed retired dashboards, and
  `racecar wifi connect` carried a duplicated autoconnect block.
- `launch_teleop.sh` updates `~/logs/latest` atomically and sends its banner
  and SHM-sweep lines to `teleop.log`.
- `setup_realsense.sh` pointed at `uav_neo_ros2_driver` for verification.
- Docs contradicting the code: the watchdog restart rule, the NVMe layout,
  `racecar launch imu`, the RealSense topics and filters, and changelog links.
- Tests that could not fail (dashboard rate, diagnose exit code, USB3 speed)
  now assert real behavior.

### Removed

- `scripts/clear_dotmatrix.py` and `racecar clear`; the display has been
  Teensy-driven since 0.4.0. `scripts/dmatrix_patterns.py` is the self-test.
- `docs/specifics/post-audit-tests.md` and
  `docs/specifics/networking_test_checklist.md` (v0.0.x checklists).
- Dead watchdog code: `STARTUP_GRACE`, `_i2c_probe`, the `restart_delay` branch
  and the `ros2 topic list` fallback.
- `pit_node.transform_accel` and `transform_gyro`; `remap_axes` takes the scale.

## [0.8.1] - 2026-09-10

Dashboard-side changes are recorded in each fork's `docs/changelog.md`
(`teleop_dashboard`, `linefollow_dashboard`, `wallfollow_dashboard`, all at
0.8.1); the entries here name them and cover the driver side.

### Added

- **`webteleop` Detections toggle** over the color frame, reading
  `/edgetpu/inference` (`detections_topic`); boxes older than 1.5 s are
  cleared, and a car without a detector or `vision_msgs` gets the toggle
  disabled.
- **`webteleop` depth stream** under the color frame, colorized on the inferno
  ramp with pure black reserved for "no return". New `depth_topic` and
  `depth_max_m` in `teleop.yaml`; an empty `depth_topic` drops the pane.
- **`edgetpu_node` caps inference at `inference_rate_hz`, shipped at 15.** The
  color stream runs at 60 fps and nothing downstream reads detections faster
  than a dashboard draws them. Frames above the rate are dropped before the
  decode; `_last_image_time` is still stamped for every frame, so the
  stale-input watchdog reports on the camera rather than on the rate gate.
  `frames_dropped` and the configured rate are published in `/diagnostics`,
  and `0` restores per-frame inference. `diagnose.py`'s nominal for
  `/edgetpu/inference` moves from 17.0 to 15.0, with a test tying the two
  together.
- **Each dashboard checkout carries a `VERSION` tracking this driver's
  release**, plus `docs/changelog.md` and `docs/architecture.md`.
  `setup_dashboards.sh` pins `RACECAR_DASHBOARD_VERSION` and reports a
  mismatch without stopping the install, so a car mid-upgrade still ends up
  with working units.
- **`docs/img/`** carries the RACECAR Neo logo set: the R-mark, the wordmark and
  the app icon. The dashboards embed the mark and the icon, and the palette is
  sampled from these files.
- **`docs/troubleshooting.md`** collects the failure modes and the reasoning
  behind choices that look arbitrary at the call site. Eleven multi-paragraph
  comment blocks moved out of `scripts/` into it, each replaced by a two-line
  note naming the constraint and the section.
- **`scripts/polkit/49-racecar-network.rules`**, installed to
  `/etc/polkit-1/rules.d/` by `setup_user_env.sh`. Grants five NetworkManager
  polkit actions (`network-control`, `enable-disable-wifi`, `wifi.scan`,
  `settings.modify.own`, `settings.modify.system`) to the `sudo` group; the
  `49-` prefix puts it ahead of polkit's `50-default.rules`. Members of that
  group can already reach the same operations through `sudo nmcli`, so the
  grant removes a password prompt rather than a privilege boundary.
- **`racecar wifi status` reports whether the link returns** on an `after boot`
  line, naming the network that rejoins or the reason none will.
- **`racecar wifi` names an unauthorized car before it prompts.** `connect` and
  `disconnect` read `nmcli general permissions` first and exit 5 with the
  `setup_user_env.sh` remedy when `network-control` is not `yes`. `status` and
  `list` skip the check.

### Changed

- **The lab dashboards are three, not seven, and forked into MITRacecarNeo.**
  `teleop_dashboard`, `linefollow_dashboard` and `wallfollow_dashboard` are
  forks of the Neobotics Foundation repositories; `setup_dashboards.sh` clones
  from `MITRacecarNeo` and no longer installs `camlabel`, `pursuit`, `eps` or
  `smartfollow`. Ports are contiguous from the web dashboard's 8080:
  `webteleop` 8081 (was 8087), `linefollow` 8082 (was 8086), `wallfollow` 8083
  (was 8081). The unit keeps the name `racecar-webteleop`, since
  `racecar-teleop` is the core ROS stack.
- **The unit is still rendered from the checkout's template rather than
  copied.** A fork synced from Neobotics upstream comes back carrying Humble
  and the neoracer names; `render_unit` now requires `@DIR@` and
  `Environment=HOME=` and accepts either ROS distribution, and `unit_name`
  strips either project's prefix, so both land on the same
  `racecar-<name>.service`.
- **The default detection model is EfficientDet-Lite0 on COCO**,
  `models/efficientdet_lite0_320_coco_edgetpu.tflite` with
  `models/coco_labels.txt`, from `google-coral/test_data`. The single-class
  (`car`) model it replaces stays in `models/`; the choice is one line of
  `config/edgetpu.yaml`.
- **`score_threshold` is 0.4**, the Coral examples' default and the value this
  model was evaluated at. At 0.5 an ordinary indoor scene reported nothing.
- **The three dashboards carry the RACECAR Neo mark, wordmark and palette**
  (crimson `#A01936` to orange `#EC8B48`, ink `#231F20`, sampled from
  `docs/img/`), with orange leading on dark surfaces, ember `#A55312` on light
  ones, and crimson reserved for stop and fault. Contrast measurements are in
  the forks' `docs/architecture.md`.
- **The PIT floor in `racecar status` is 65 percent of nominal** rather than 80
  (88.4 Hz), leaving room for load-dependence and under-voltage throttling; a
  halved frame rate (68 Hz) and a dead link still fail.

### Fixed

- **`webteleop`'s lidar view was 180 degrees out.** It now carries
  `LIDAR_MOUNT_YAW_DEG` and derives angles from the message's `angle_min` and
  `angle_increment`, the convention `wallfollow` steers on. This closes the
  v0.8.0 known limitation for `webteleop`; teleop driving was never affected.
- **`wallfollow` steered into walls on this chassis.** It assumed the
  neoracer's forward-facing 270 degree lidar; the Neo's RPLIDAR faces aft over
  360 degrees, a 180 degree yaw rather than a handedness flip.
  `student_deg = LIDAR_MOUNT_YAW_DEG - raw_deg`, with ray indices from the
  message's own angles, so 360 and 270 degree scans both work. Where
  normalization belongs for every consumer is still open with the Neobotics
  Foundation.
- **Dashboard plots in crimson were near-invisible** on the dark plot ground
  (2.09:1); traces and markers now use orange at 6.5:1, and `webteleop`'s chart
  labels no longer scale with the stretched canvas.
- **`setup_dashboards.sh` cloned the forks' default branch**, the Neobotics
  original with upstream ports, neoracer unit names and the forward-facing
  lidar convention, so none of the platform work reached a fresh car. It now
  clones the `racecar-neo` branch with tracking, pulls `origin <branch>`, and
  leaves a checkout deliberately on another branch alone.
  `RACECAR_DASHBOARD_BRANCH` overrides.
- **`edgetpu_node` would have swapped scores for classes on the COCO model.**
  Scores and classes share the shape `(1, N)`, and the two models in `models/`
  report them in opposite orders. Roles now come from the export's output name
  suffix, with the shape heuristic kept as a fallback and a one-time error log
  if the scores tensor holds values outside [0, 1].
- **`setup_dashboards.sh` reported a unit as installed when the install had
  failed**, because `install_unit` ran under `|| true`, which suppresses
  `errexit` for its whole body. A failed `systemctl daemon-reload` no longer
  aborts the run before the summary.
- **Three functions in `setup_dashboards.sh` built a path from the wrong
  variable.** `local repo="$1" dir="$DASH_DIR/$repo"` expands every word before
  any assignment takes effect; split in two.
- **`racecar status` failed the six PIT topics on a healthy car.** The
  diagnostic's own RealSense color and depth subscriptions cost 40 percent of
  the PIT telemetry rate (133.6 Hz without, 79.9 Hz with, A/B on hardware). The
  RealSense rates now come from `/diagnostics`, as `dashboard.py` has read them
  since v0.7.3, and the PIT topics measure 136.2 Hz against a nominal of 136.
- **`racecar status` failed the lidar for the same reason.** `/scan` was
  deserialized on arrival; every subscription is now raw, and the one buffer a
  value check needs is deserialized after the window closes. `/scan` measures
  7.2 Hz, matching an independent probe.
- **The sample window was too short to measure the PIT stream.** Frames arrive
  in clumps: at 2.0 s the rate ranged 88.2 to 231.5 Hz (standard deviation
  32.0), at 5.0 s 146.5 to 157.3 (3.1). `DEFAULT_WINDOW` is 5.0.
- **The lidar nominal was 8.0 Hz on a lidar that delivers 7.2** (`scan_mode`
  unset runs the "typical" mode). Nominal is 7.2 and the floor 5.8.
- **The RealSense nominals were 25 and 12 fps**, the rates this tool measured
  while subscribed to both streams itself. `/diagnostics` reports 59.0 and
  29.6; nominal is now the configured rate at the standard 80 percent floor.
- **A joined network did not survive a reboot.** `racecar wifi connect` set
  neither the profile's `connection.autoconnect` nor the device's autoconnect
  flag, which `nmcli device disconnect` clears. `connect` now sets both on
  every path, and creates enterprise profiles with the flag set.
- **`racecar wifi connect` refused every open network.** `nmcli` reports an
  empty SECURITY field for an open AP, and the "not visible" guard tested that
  field for emptiness.
- **`racecar wifi connect` and `disconnect` could not change anything over
  SSH.** The stock polkit policy answers `auth` and an SSH session has no agent,
  so both died inside `nmcli` with `Not authorized to control networking`,
  after the passphrase had been typed. Fixed by the polkit rule above.
- **The README described eleven setup phases**; `setup_all.sh` has called
  twelve since v0.8.0, and the list omitted `setup_dashboards.sh`.

## [0.8.0] - 2026-09-06

Lab dashboards from the NeoRacer, a transmitter-held autonomy gate, and bag recording behind `racecar log`.

Known limitation at release: the lidar-based dashboards (`wallfollow`, `eps`,
`smartfollow`) did not steer correctly, and `webteleop`'s lidar view was
rotated. This chassis reports an object in front at 180 degrees and one to the
right at -90 under their arithmetic, a 180 degree yaw rather than a handedness
flip. A correction inside this driver was prototyped and reverted because it
would settle a shared convention unilaterally; v0.8.1 fixed it in the forks.

### Added

- **Seven lab dashboards** as `racecar-*` systemd units, ported from `neoracer_ros2_driver` v0.4.0 through v0.6.0: `wallfollow` (8081), `camlabel` (8082), `pursuit` (8083), `eps` (8084), `smartfollow` (8085), `linefollow` (8086), `webteleop` (8087). `scripts/setup_dashboards.sh` clones or fast-forwards the seven upstream checkouts into gitignored `scripts/dashboards/` and installs a unit for each, stopped and disabled. Nothing in a checkout is ever modified: the platform differences (ROS Jazzy rather than Humble, `racecar-` unit names, this driver's discovery scope) are absorbed by rendering our own unit from the upstream `.service.in` template. That is what keeps `git pull --ff-only` clean, so a car's tuned YAML survives an update and upstream never conflicts. The renderer checks every substitution token first and refuses to install a unit built from a template that has changed shape. A repository that fails to clone is reported and skipped, so a car with no network still finishes setup. Skip the phase with `RACECAR_DASHBOARDS=0`.
- **`racecar service` manages the dashboards** alongside the core four. `start <name>` stops the other `/drive` publishers first, since a second publisher fights the mux; `camlabel` only reads the camera and is excluded from that rule. `enable`/`disable` take a unit name, `update` fast-forwards the checkouts, and `status` groups core against dashboards with each dashboard's URL. Tab completion covers the new units and actions.
- **`/odom` from `pit_node`** (`nav_msgs/Odometry`, `publish_odom` in `pit.yaml`), which six of the seven dashboards read for measured speed. Forward twist only: `twist.twist.linear.x` from the encoder, with pose marked unestimated via `pose.covariance[0] = -1`. Heading is not integrated and `angular.z` is not derived, because there is no wheelbase or steering-angle calibration on this platform and `/motor` carries steering normalized to `[-1, 1]` rather than radians; a number derived from two invented constants would read as authoritative and be wrong.
- **`/rc/link`** (`std_msgs/Bool`) from `pit_node`, backed by `pit_protocol.Telemetry.rc_link_up`. Presence of a transmitter cannot be read off `/rc/channels`: `rc_normalized` clamps into `[-1, 1]`, which puts a dead channel (near 0 us) on exactly `-1.0`, the same value a switch held low produces. Link state is read from the raw pulse widths instead, before the clamp.
- **FlySky autonomy gate in `mux_node`**, off by default (`rc_authority_enable`). With no transmitter the bumpers govern exactly as before. Enabled and with a live transmitter, the mode channel takes the gate: middle idle, up manual (the USB gamepad drives), down autonomous, and the bumpers are ignored. Authority requires all four of a fresh link, in-band channels, a sustained hold (`rc_link_hold_sec`), and the switch seen at middle once since the grant; one bad frame revokes it. Granting is slow and revoking immediate on purpose. A frozen buffer holding a plausible mid-band constant passes the band check and is rejected by the change detector.
- **`racecar log`**, ROS 2 bag recording and analysis. `start [name]` records to `<timestamp>_<name>` under `/data` when an NVMe is mounted there and `~/logs/bags` otherwise; `stop` sends SIGINT, which is what lets rosbag2 finalize the bag rather than leaving it unindexed; `status` reports size, rate, elapsed and time until the disk fills; `list`, `analyze` (duration, size, per-topic counts and mean rates) and `config` complete the set. Recording every topic pulls in the RealSense color and depth streams at roughly 73 MB/s against a sustained SD write near 30 MB/s, so `start` refuses without `--force` and says what will happen. An unmounted NVMe is named rather than silently skipped.
- **`scripts/setup_nvme.sh`** partitions, formats and mounts the NVMe at `/data`, the bag root `racecar log` prefers over `~/logs/bags`. Single GPT partition, ext4 labeled `racecar-data` with the root reserve set to zero (the 5% default costs about 25 GB on a data-only disk), and an fstab entry by UUID with `noatime,nofail` plus a short device timeout, so a missing or failed drive does not strand the car at boot. Refuses a disk that carries a filesystem signature, holds a mounted partition, or backs `/`, and exits early when `/data` is already mounted. Kept out of `setup_all.sh`, since it erases a disk and wants a human confirming the target.
- **Per-car parameter overrides.** `single_node_launch` now loads `config/<name>.local.yaml` after the shipped file when it exists, so settings that differ per car live outside the committed YAML. `.gitignore` has reserved `config/*.local.yaml` since v0.5.0; nothing read it until now.

### Changed

- **`racecar service enable` and `disable` with no unit name** cover the four core units rather than every `racecar-*` unit. Enabling every dashboard would put six `/drive` publishers on the mux at boot; dashboards are enabled by name.
- **`setup_all.sh` runs twelve phases**, the twelfth being the lab dashboards.
- **The linters exclude `scripts/dashboards/`** and pytest no longer recurses into it. Seven upstream repositories of third-party Python would otherwise land in a suite that reached zero lint errors in v0.7.3, and three of them ship their own `tests/` directories.

### Fixed

- **`package.xml` carried version 0.7.3** while `setup.py` said 0.7.4. Corrected before the 0.8.0 bump so the release history is not wrong at 0.7.4.

## [0.7.4] - 2026-09-06

Operator experience: one addressing mode on eth0, a WiFi client command, an optional desktop, and a `status` that actually diagnoses the car.

### Added

- **`racecar eth [status|static|dynamic]`** and `scripts/setup_eth.sh`, the single writer of `/etc/netplan/99-racecar-eth0.yaml`. eth0 now holds exactly one IPv4 addressing mode. Static is the default at `192.168.52.200/24` with no gateway, because a known address is what makes a car debuggable on a bare switch; `dynamic` takes the address and default route from DHCP. The mode persists as `RACECAR_ETH_MODE`, and `racecar setup networking --eth-mode=` sets it too. `status` reports the configured mode, live addresses and both default routes, and fails when it finds more than one global IPv4 address. Switching modes drops an SSH session arriving over eth0, so the command detects that and asks first; `--force` skips the prompt.
- **`racecar wifi [status|list|connect|disconnect]`**, an `nmcli` wrapper scoped to `wlan0`. Every generated command carries `ifname wlan0` and `disconnect` targets the device rather than a connection name, so nothing here can drop the AP on `wlan1` that an operator is likely connected through. `list` groups the scan by SSID and keeps the strongest signal, since a scan returns one row per BSSID: 33 rows for 12 networks on a car parked in a lab. Enterprise networks ask for an identity and password and nothing else; every 802.1X profile gets system CA certificates and a `domain-suffix-match` derived from the identity's realm, with `--ca-cert` and `--domain-suffix-match` as overrides.
- **`racecar desktop [status|enable|disable]`**, a reboot-scoped GNOME toggle, enabled by default. The boot target is the only lever and is sufficient on its own: the display manager unit is `static` and cannot be enabled or disabled, and `graphical.target` is what pulls it in. There is deliberately no immediate variant, so the command cannot end a desktop session someone is using, and packages are never removed, so the toggle works on a car with no network.
- **`scripts/diagnose.py`**, behind `racecar status`. 49 checks across devices, sensors, actuators, system, services and network in roughly six seconds, against about two minutes for the notebook it replaces. Rate checks compare observed Hz against a per-topic floor rather than testing for presence, so a lidar desynced to 2 Hz fails instead of passing. The notebook's payload assertions carry over: accelerometer magnitude, pack voltage and current, 1080 lidar samples, eight RC channels. Flags: `--quick`, `--json`, `--section`, `--window`.
- **`scripts/sysinfo.py`**, host readings shared by `dashboard.py` and `diagnose.py`: RTC thresholds and classification, the under-voltage alarm, SoC temperature, throttling flags, load, memory, disk, uptime and clock sync. The RTC thresholds in particular are the kind of constant that goes wrong quietly in two places, since a copy that drifts still passes its own tests.
- **`scripts/wifi_scan.py`**, the scan formatter, with its own fixture-based tests for deduplication, hidden-network counting and nmcli's colon escaping.
- **`scripts/eth_monitor.py`** and `racecar eth monitor`, with a `racecar-eth-monitor.service` unit for a multi-day soak. Records eth0's addresses, both default routes, carrier, operstate and NetworkManager state, writing a line on every change plus a periodic heartbeat so a quiet log is distinguishable from a dead logger. Carrier and operstate are sampled alongside the addresses because the reported failure recovers only when the cable is reseated, and a link wedged at the carrier level is a different fault from an address that was withdrawn. The unit is deliberately not installed by `setup_services.sh`: it exists to answer one question and should be disabled once it has.
- **`docs/advanced-settings.md`**, a running list of settings where the shipped default differs from what an advanced user may want, each with the command to change it, the consequence, and the access path to use when changing it cuts the current connection.

### Changed

- **`setup_networking.sh` delegates eth0** to `setup_eth.sh` instead of rendering its own netplan block. One writer means the two paths cannot disagree about the file.
- **`racecar status` is strict.** It exits 0 only when every requested check passed, so `WARN` and `SKIP` both count against it. The case that motivates strictness is `SKIP`: with teleop stopped, all thirteen sensor checks skip and the host checks pass, and a lenient rule would return 0 for a car running no software at all. Deselecting a section with `--quick` or `--section` is different from a check failing to run and does not affect the exit code. Checks that prove to fire on healthy cars get reclassified individually rather than silenced with a flag.
- **`dashboard.py` imports its RTC and under-voltage collectors** from `sysinfo.py` rather than defining them.

### Removed

- **`racecar selftest`.** The subcommand had one target, `--dmatrix`, forwarding straight to `scripts/dmatrix_patterns.py`, while every other hardware check it implied lived in the notebook. The script stays and is still usable directly for bench work on the display; the wrapper is gone. With no actuation path, `racecar status` is entirely read-only and can never command hardware.

### Fixed

- **eth0 no longer carries two IPv4 addresses.** v0.7.2 removed a duplicate declaration of the static and made the symptom rarer, but left the dual stack that causes it: `dhcp4: true` alongside a static entry in `addresses:`. NetworkManager re-applies the whole IPv4 config on every lease event, and in the field the link dropped periodically and recovered only when the cable was physically reseated. The modes are now mutually exclusive. The mechanism is not proven, so one car should run `racecar eth monitor` (or the `racecar-eth-monitor.service` unit) across the reported drop interval before this is called closed.
- **IPv6 default route in static mode.** Router advertisements handed eth0 a v6 default route even with no v4 gateway configured, so a car whose ethernet was meant to be inert still sent most of its traffic out the wire, since large destinations are dual-stack and address selection prefers v6. Static mode now sets `ipv6.never-default`, which suppresses that route and leaves SLAAC and DHCPv6 addressing alone. The kernel `accept_ra` sysctls are not the lever: they read 0 on eth0 while the routes are still `proto ra`, because NetworkManager handles RA itself.
- **The Coral probe in `racecar status` looked on the wrong bus.** It grepped `lsusb` for `global unichip` and `google`, but the Coral moved to M.2 PCIe and appears only as `/dev/apex_0` on a PCI slot. The check had been reporting a missing accelerator on cars whose accelerator works.

## [0.7.3] - 2026-09-05

Calibration pipeline, dashboard efficiency, and discovery scoping. Collects every change since v0.7.2 (2026-07-07), including PRs #26, #27, #29, #30, #31, and #32.

### Added

- **Raw IMU and magnetometer telemetry.** `pit_node` publishes `/imu/lsm9ds1/raw` and `/mag/raw` alongside the corrected `/imu/lsm9ds1` and `/mag`. The raw topics carry axis-remapped, sensitivity-scaled values with zero bias applied, which is what the calibration utilities need to fit against.
- **LSM9DS1 calibration utilities.** `scripts/calibrate_imu.py` (6-position accelerometer and gyroscope bias) and `scripts/calibrate_mag.py` (hard- and soft-iron ellipsoid fit), ported from `racecar-neo-ros2-backend`. Both write `pit_node`-keyed YAML to the install tree and the source tree so a rebuild does not discard the result. `setup.py` installs them under `lib/` so `ros2 run racecar_neo_ros2_driver calibrate_imu.py` resolves.
- **RealSense IMU calibration.** `scripts/calibrate_realsense_imu.py` and `config/realsense_cal.yaml`; `imu_fusion_node` declares `realsense_accel_bias` / `realsense_gyro_bias` and subtracts them from `/imu/realsense` samples. `imu_fusion.launch.py` loads the calibration file alongside `imu_fusion.yaml` and exposes both as the `imu_fusion_config` and `realsense_cal_config` launch arguments.
- **Bootloader EEPROM reconciliation.** `setup_raspi_config.sh` now brings four EEPROM keys to a known-good state and writes only when one differs, leaving unrelated keys alone: `PSU_MAX_CURRENT=5000`, `POWER_OFF_ON_HALT=1`, `BOOT_UART=1`, `BOOT_ORDER=0xf461`. `PSU_MAX_CURRENT` is the one that matters: a car fed from a BEC never negotiates USB-PD, so the firmware assumes a 3 A supply and caps total USB peripheral current at 600 mA, which is not enough for the RealSense, lidar, and ALFA dongle together. Skip with `RACECAR_EEPROM=0`; changes apply on the next boot.
- **RTC backup cell trickle charging.** `setup_raspi_config.sh` writes `dtparam=rtc_bbat_vchg=3000000` to the boot config, so the Pi 5 keeps the RTC cell topped up and the clock survives a power cut. The Pi 5 ships with charging disabled, which lets the cell drain until `TestRTC` fails. Override with `RTC_VCHG_UV`, and set `RTC_VCHG_UV=0` to skip; only enable charging for a rechargeable cell such as the official Raspberry Pi RTC battery (ML2032), since charging a primary CR2032 can make it vent or leak.
- **`docs/architecture.md`**: node inventory, control and sensing pipelines as diagrams, full topic reference with message types and consumers, launch composition, systemd process model, configuration map, and calibration data flow.
- **Diagnostic-sourced camera rates on the dashboard.** `/camera/color`, `/camera/depth`, and `/imu/realsense` rates are read from the `realsense2_camera` `/diagnostics` stream instead of being measured with dedicated subscriptions.

### Changed

- **ROS discovery is restricted to localhost.** `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` is exported from `launch_teleop.sh`, the dashboard / watchdog / jupyter units, and `setup_user_env.sh`. Discovery traffic no longer goes out the ALFA dongle, which was driving CPU spikes. Every node runs on the robot, so nothing on-board loses a peer. **Off-robot ROS access ends with this change**: `rviz`, `ros2 topic echo`, and remote nodes on a laptop will no longer see the robot's topics. Set the variable back to `SUBNET` in the shell if you need it for a session.
- **Dashboard subscriptions are raw.** Rate sampling uses `raw=True`, so messages are counted without deserializing them. Measured on a Team 2 car, dashboard CPU dropped from roughly 40-50% to about 20%.
- **RealSense default stream profiles** are `640x480x30` for depth and `640x480x60` for color, up from `640x480x15` on both.
- **`pit.launch.py`** builds its node explicitly instead of going through `single_node_launch()`, so it can load `pit.yaml`, `lsm9ds1_cal.yaml`, and `lsm9ds1_mag_cal.yaml` together.
- **Changelog moved** from `CHANGELOG.md` to `docs/changelog.md`; the README link follows it.
- **`pit_node` bias application** computes the raw vector first and subtracts the bias from it, rather than passing the bias into `transform_accel` / `transform_gyro`. This is what makes the raw publishers possible.

### Fixed

- **ESC direction.** `speed_sign` in `config/pit.yaml` is `1`; it was `-1`, which drove the car backwards for a positive commanded speed.
- **Calibration parameter loading.** The calibration utilities write YAML keyed on `pit_node`, matching the node that `pit.launch.py` actually starts.
- **Committed calibration files addressed a node that no longer exists.** `config/lsm9ds1_cal.yaml` and `config/lsm9ds1_mag_cal.yaml` were still keyed on `imu_node`, deleted back in v0.3.0 when `pit_node` absorbed the IMU. `pit.launch.py` fed both files to `pit_node`, which matched nothing and fell back to zero bias and an identity soft-iron matrix, silently and with no warning; the failure was indistinguishable from an uncalibrated car even after a successful calibration run. Both files are now keyed on `pit_node`, and the dead v1 parameters (`i2c_bus`, `update_rate`, and a `frame_id` that duplicated `pit.yaml`) are gone.
- **Compounding RealSense bias.** The bias was subtracted inside `imu_fusion_node._publish`, which re-reads the cached message on every timer tick; a source slower than the 100 Hz timer had its bias applied once per tick rather than once per message, and a stalled stream accumulated up to 25 subtractions within `source_timeout_sec`. The correction now happens in the subscription callback.
- **Dashboard `/imu/realsense` rate.** The rate was read from the `camera: accel` diagnostic (63 Hz) while `unite_imu_method: '2'` publishes the united IMU at the gyro rate (200 Hz), under-reporting by 3.2x. It now reads `camera: gyro`.
- **RealSense calibrator log message** named `/imu/lsm9ds1/raw` while subscribing to `/imu/realsense`.
- **Calibration utilities were not executable.** All three were committed mode `644`, so `setup.py` installed them under `lib/` but `ros2 run racecar_neo_ros2_driver calibrate_imu.py` failed with `No executable found`. They are mode `755` now and appear in `ros2 pkg executables`.
- **`.bashrc` blocks now reconcile instead of skipping.** `setup_user_env.sh` guarded both managed blocks on "is the marker present", which answers whether the block was ever written rather than whether it is current. Any line added to a block therefore reached only cars imaged afterwards, silently, while the phase reported success; `ROS_AUTOMATIC_DISCOVERY_RANGE` was the first line to hit this. The blocks hold no per-car state (every path is fixed or resolved from `$HOME` at runtime), so each run now drops any existing copy and writes the current one. Hand edits inside a block do not survive; personal settings belong outside the markers.
- **README corrections.** The hardware table listed the Coral as USB (it moved to M.2 PCIe in v0.6.0) and the dot matrix as Pi SPI (`/dev/spidev0.0`); the display is driven by the Teensy, with frames sent over the NEO-PIT UART. Watchdog node count corrected from 8 to 7 and dashboard cards from 10 to 9.
- **Lint backlog.** `ament_flake8` goes from 261 errors to 0 and `ament_pep257` is clean, across the calibration scripts, `pit_node.py`, `pit.launch.py`, and `dashboard.py`. `colcon test` failures drop to the RTC backup-battery hardware check.

### Removed

- **`transform_mag()`** in `pit_node.py`, along with its `TestTransformMag` tests. Introduced in v0.3.0 and left unreferenced when the publish path inlined the same arithmetic to reuse the intermediate for the new `/mag/raw` publisher. The helper survived only through its own tests, so the two copies of the math could have drifted apart with nothing to catch it. Suite goes from 367 to 365.

## [0.7.2] - 2026-07-07

### Fixed

- **eth0 static address reset loop.** `99-racecar-eth0.yaml` declared the static (`192.168.52.200/24`) twice: once via netplan `addresses:`/`dhcp4:` and again as `ipv4.method: auto` + `ipv4.address1` in the `networkmanager.passthrough`. NetworkManager kept reconciling the two, so the static was removed and re-added repeatedly. The static is now declared once via `addresses:`; the passthrough keeps only `may-fail`/`dhcp-timeout`. The static carries no gateway (DHCP owns the default route, so no collision with the dynamic address), and `may-fail` lets the link settle on the static alone after one `dhcp-timeout` when no DHCP server answers instead of retrying forever. `dhcp4-overrides.route-metric: 100` keeps the DHCP default route at the normal metric.

## [0.7.1] - 2026-07-07

Per-car SSID and an AP-disable reset, for imaging a fleet. Each car needs a distinct SSID so multiple robots can roam without colliding, and a golden image must ship with no active AP.

### Added

- **Per-car SSID id.** Plain `racecar setup networking` prompts for this car's ID and sets the SSID to `racecar-neo-<id>` (persisted and reused). `setup_networking.sh` composes the SSID from a fixed base (`racecar-neo`) plus `RACECAR_AP_ID` (default `1`); a full `RACECAR_AP_SSID` still overrides.
- **AP reset for imaging.** `RACECAR_AP_RESET=1 setup_networking.sh` disables the AP only: downs and deletes the `racecar-neo-ap` connection on the AP interface and exits, leaving eth0 untouched.

### Changed

- **`racecar setup networking --reset`** now disables the wlan1 AP (via the reset mode above) and clears the saved car ID/overrides, instead of only deleting the persisted file. Run it before capturing a golden image. eth0 behavior is unchanged.

## [0.7.0] - 2026-07-07

Move the WiFi access point off the Pi's built-in `wlan0` onto an attached ALFA MT7612U USB dongle. The dongle is a dedicated AP radio; `wlan0` is returned to default client mode, freeing the Pi's onboard WiFi for normal use.

### Added

- **ALFA dongle udev rename** in `scripts/udev/99-racecar.rules`: the ALFA MT7612U (`0e8d:7612`, driver `mt76x2u`) is pinned to a stable `wlan1` so the AP binds to a fixed name regardless of the per-unit MAC-derived name the predictable-naming scheme would assign.
- **`--ap-iface` / `RACECAR_AP_IFACE`**: the AP interface is now configurable (default `wlan1`). `setup_networking.sh` auto-detects the `mt76x2u` adapter if `wlan1` is not present yet (e.g. before the udev rename takes effect on reboot).

### Changed

- **`setup_networking.sh`** builds the AP connection and the `iptables FORWARD REJECT` isolation dispatcher on the AP interface (`$AP_IFACE`, default `wlan1`) instead of `wlan0`. A pre-existing `racecar-neo-ap` connection pinned to `wlan0` is migrated onto the dongle via `connection.interface-name`.
- **Docs and tool help** (`README.md`, `docs/networking_test_checklist.md`, `racecar-tool.sh`) refer to the ALFA-dongle AP and the new `--ap-iface` flag; verification now checks `wlan1` for the AP and `wlan0` for managed/client.

### Removed

- The Pi's built-in `wlan0` no longer hosts the AP. `setup_networking.sh` removes any AP connection a pre-v0.7.0 setup left bound to `wlan0` and sets the interface back to NetworkManager-managed (client) mode.

## [0.6.0] - 2026-07-07

Coral Edge TPU moves from the USB accelerator to the M.2 (PCIe) Apex card (`1ac1:089a`). Ported from `uav_neo_ros2_driver` PR #8; racecar-neo runs the same Pi 5 / BCM2712, so the recipe transfers directly. See [specifics/coral-m2-migration.md](specifics/coral-m2-migration.md).

### Added

- **Coral Edge TPU M.2 (PCIe) support.** `setup_coral.sh` auto-detects the Apex card and installs the full PCIe path: the gasket/apex driver via DKMS (`depend/gasket-dkms_1.0-18.4_all.deb`), the `coral-msi` device-tree overlay (`scripts/coral-msi.dts`), and the `apex` access group for non-root `/dev/apex_0`. `edgetpu_node` uses the M.2 with no code change (pycoral reports `pci` at `/dev/apex_0`). Requires a reboot.
- **`coral-msi` device-tree overlay** (`scripts/coral-msi.dts`): repoints the Pi 5 external PCIe `msi-parent` from the small `mip1` peripheral to `pcie1`'s own MSI controller, which has enough vectors for the Apex's 13 interrupts. Without it apex fails with `Couldn't initialize interrupts: -28`. The overlay resolves `pcie1` by symbol, so it applies on any Pi 5 without per-board edits.
- **Kernel-update resilience.** `setup_coral.sh` installs the `linux-headers-raspi` meta package so DKMS auto-rebuilds `apex`/`gasket` after a kernel update; the M.2 state (overlay, DKMS module, udev rule, group) lives on disk, so a cloned image detects the Coral the same on another Pi 5.

### Changed

- **gasket/apex driver** is the feranick fork (builds on kernel 6.8 arm64) plus `scripts/gasket-msi-fallback.patch`, which allocates interrupts with `pci_alloc_irq_vectors(MSI-X | MSI)` so it falls back to MSI on the Pi 5 (whose external PCIe controller supplies MSI, not MSI-X).
- **`teleop.launch.py`** EdgeTPU start stagger cut from 10s to 3s: the M.2 Apex is bound at boot, so the old USB-firmware-enumeration wait is unneeded.

### Removed

- **USB firmware-retry workaround** in `edgetpu_node.py` (the one-shot `make_interpreter` retry for the USB accelerator's `1a6e:089a -> 18d1:9302` re-enumeration). The M.2 Apex loads on the first try. The USB access path (`99-racecar.rules`) remains for the USB accelerator.

## [0.5.1] - 2026-07-07

### Fixed

- **IMU frame alignment**: `pit_node` rotates the LSM9DS1 into the RealSense D435i IMU frame (`pit.yaml` `imu.accel_gyro_axis_order: [1, 2, 0]`, `imu.accel_gyro_axis_sign: [-1.0, 1.0, 1.0]`) so `imu_fusion_node` averages coherent data instead of two different frames. Derived on hardware from static gravity across ~10 orientations and confirmed against the camera gyro (per-axis correlation +1.00). The mapping is a reflection (det -1): the LSM9DS1's published accel/gyro frame is left-handed vs the camera; accel and gyro share the convention, so one order/sign serves both. Magnetometer axes are left identity (`/mag` has no live source yet).
- **Dot-matrix stuck text**: `dotmatrix_node` gives `/dotmatrix/text` the same freshness timeout as pixels (`text_timeout_sec`, default 6 s). Text had no timeout, so once shown it scrolled forever and the panel never returned to the mode+glyph default; re-publishing keeps it up.

## [0.5.0] - 2026-07-07

Battery power and FlySky RC telemetry, already decoded from the Teensy frame, are now exposed as ROS topics and read by the student library. Pairs with `racecar-pit-firmware` v0.5.0 (which fixes the current packing to mA).

### Added

- **Power + RC telemetry republish** in `pit_node`: `/battery/voltage` (`Float32`, volts) and `/battery/current` (`Float32`, amps) from the INA226, and `/rc/channels` (`Float32MultiArray`, the eight FlySky channels normalized to `[-1, 1]`, 1500 us center). New params `voltage_topic`, `current_topic`, `rc_topic`. Conversions live in `pit_protocol.Telemetry` (`voltage_v`, `current_a`, `rc_normalized`) with unit tests. Voltage and RC need no firmware change; current requires the `racecar-pit-firmware` mA-resolution fix.
- **Library `physics` API** (`racecar-neo-library`): `get_battery_voltage()`, `get_battery_current()`, and `get_rc_channels()` read the new topics on the physical car; the simulator returns defaults (0.0 and eight zeros).

## [0.4.0] - 2026-07-06

NEO-PIT communication maturity: the Teensy now owns the physical PWM limits and the display peripherals, the Pi exposes encoder speed and forwards dot-matrix/LED content and drive state over the command frame. Pairs with `racecar-pit-firmware` v0.4.0. Drive polarity and dot-matrix pixel orientation are settled on hardware (see Notes).

Notes:

- **Drive polarity settled on hardware (2026-07-06, wheels up).** With the `+1 -> max` firmware mapping, forward and steering read inverted, so `pit.yaml` `speed_sign`/`steering_sign` are both `-1` (see Changed). Reverse required a firmware-side fix (`racecar-pit-firmware` v0.4.0: snap past the ESC brake zone, deeper reverse endpoint); the Pi side is unaffected. Dot-matrix pixel orientation is corrected on the Teensy (firmware bitmap column axis reversed to match Parola text).

### Added

- **`/encoder/speed`** (`std_msgs/Float32`): `pit_node` republishes the Teensy encoder telemetry as vehicle speed in m/s (`encoder_topic` parameter).
- **`pit_node` display forwarding**: subscribes `dotmatrix_topic` (`/dotmatrix/frame`) and `led_topic` (`/led/pixels`) and packs them into the command frame; derives the drive mode from `/joy` and sends it plus per-display "active" flags and a `driver_starting` flag in the command `SystemState` byte (bit layout mirrors firmware `cfg::SYS_STATE`). New params: `encoder_topic`, `dotmatrix_topic`, `led_topic`, `display_timeout_sec`, `led_startup_sec`, `gamepad_enable_button`, `autonomy_enable_button`.

### Changed

- **`config/throttle.yaml`**: `max_steering` and `max_speed_forward`/`backward` default to `1.0`. The Teensy owns the physical PWM safety limits now (`speed_pwm_*`/`angle_pwm_*` in firmware config), so the Pi passes the full `[-1, 1]` range; lower `max_speed_*` for finer control.
- **`dotmatrix_node`** is repurposed from a Pi-SPI MAX7219 driver into a **rasterizer**: it composites `/dotmatrix/text` and `/dotmatrix/pixels` into an 8x24 frame on `/dotmatrix/frame` for the Teensy, and publishes only while there is student content. The idle splash and drive-mode glyph now render on the Teensy. Dropped the luma/SPI device, `block_orientation`/`contrast`/`splash_*` params, and the mode-glyph/label rendering.
- **`config/pit.yaml`**: `steering_sign` and `speed_sign` set to `-1` to match the ESC and servo polarity on this hardware. With `+1 -> max` firmware PWM mapping, the unflipped signs drove forward/left inverted; the flip lands stick-forward on forward and stick-right on right (verified wheels-up).

### Removed

- The Pi-SPI dot-matrix hardware checks (`TestDotMatrix`: SPI device/group, `luma.led_matrix` import) and the glyph/label/splash helpers and their tests; the matrix is Teensy-driven now.

## [0.3.2] - 2026-07-06

### Changed

- **RTC backup battery thresholds** (`scripts/dashboard.py`, `test/test_hardware.py`) retargeted for the rechargeable backup cell (usable 2.7-3.0 V) that replaces the CR2032 (3.0-3.3 V). The dashboard `healthy` line drops from 3.0 V to 2.8 V; `TestRTC.BATT_MIN_VOLTS` drops from 3.0 V to 2.7 V (the PCF85063 RTC's own floor, below which the clock resets regardless of chemistry). Dashboard labels change from "replace" to "recharge". Fixes the `TestRTC.test_battery_above_threshold` false failure at a normal 3.0 V charge.

## [0.3.1] - 2026-07-06

### Fixed

- **`realsense.launch.py`**: dropped the launch-time `sudo /usr/local/bin/fix-realsense-imu.sh` call. Under the `racecar-teleop` systemd service there is no TTY, so `sudo` demanded a password and the process died with exit 1 on every launch. The D435i IMU sysfs permissions are already set at the root level by `setup_realsense.sh`'s udev rule (`99-realsense-imu.rules`, `RUN+=` on iio device-add) and the `realsense-imu-permissions.service` boot unit, so the launch-time call was redundant. The unused `ExecuteProcess` import is removed.

## [0.3.0] - 2026-07-05

Driver-side migration to the NEO-PIT drive controller (Teensy 4.1 PCB, repo `neo-pit-pcb` / firmware `racecar-pit-firmware`), which replaces the Pololu Maestro and moves the LSM9DS1 IMU, INA226 power sensor, and hall encoder onto the board. The Pi now speaks a binary UART protocol to the Teensy instead of driving the Maestro over USB and reading the IMU over I2C. Command semantics are unchanged: `/drive` stays normalized `[-1, 1]`, mapped to servo/ESC PWM on the Teensy (open-loop passthrough).

Verified end-to-end on-robot (2026-07-06, wheels up): with the paired `racecar-pit-firmware` flashed, an Xbox controller drives the car through the mux to the ESC and servo, and `/imu/lsm9ds1` streams live LSM9DS1 telemetry. See Notes.

Notes:

- **Firmware.** The paired `racecar-pit-firmware` (branch `feature/drive-telemetry`, firmware PR #1) is on-robot verified: telemetry CRC valid, IMU/voltage/encoder populate, and the full ROS path (`/motor` -> `pit_node` -> Teensy) actuates the ESC and servo from an Xbox controller (`/imu/lsm9ds1` at 151 Hz, no CRC/resync errors). `require_crc` stays `false` on the Pi side pending a longer soak of the CRC path.
- **Service restart after the udev rename.** A `racecar-teleop` instance started before this build holds the pre-v0.3.0 environment and pins `pit_node` to the old `/dev/serial0` (absent on Ubuntu), retry-looping without ever opening the UART; the watchdog does not correct a bad config path. After installing the `/dev/neo-pit-pcb` udev rule, run `sudo systemctl restart racecar-teleop` so the launch re-sources the current overlay.
- **IMU calibration unverified.** `pit.yaml` `imu.*_axis_order/sign` and `gyro_scale`/`mag_scale` default to pass-through and must be checked against the LSM9DS1 mounting on the PCB and the units the firmware's Adafruit driver emits.

### Added

- **`pit_node`** (`racecar_neo_ros2_driver/pit_node.py`) owns the Pi/Teensy UART on `/dev/neo-pit-pcb` (stable udev symlink to the GPIO UART, `ttyAMA0` on Pi 5 / Ubuntu). Subscribes `/motor` and streams command frames at 60 Hz (normalized `[-1, 1]`, per-axis `steering_sign`/`speed_sign`, neutral on a stale command past `command_timeout_sec`); reads telemetry and republishes the LSM9DS1 as `/imu/lsm9ds1` + `/mag` (both topic names are parameters), which `imu_fusion_node` blends with the RealSense `/imu/realsense` into `/imu/fused`. Battery/current, encoder, and RC channels are decoded but not yet published. Reconnects on device loss; sends neutral on shutdown.
- **`pit_protocol`** (`racecar_neo_ros2_driver/pit_protocol.py`) encodes and decodes the wire format from firmware `packets.h` (little-endian, packed): telemetry 94 B magic `0xDEADBEEF`, command 4 B magic `0xBEEFDEAD` + 470 B body, CRC-16/CCITT-FALSE. Pure functions, no ROS or serial dependencies.
- **`config/pit.yaml`**, **`launch/pit.launch.py`** (watchdog restart target).
- **Tests**: `test/test_pit_protocol.py` (17) and `test/test_pit_node.py` (10) cover byte layout, CRC, framing and resync, and the IMU transforms.

### Changed

- **`teleop.launch.py`**: `pit` replaces `pwm` in the always-on control pipeline; the standalone `imu` subsystem is removed (the IMU now arrives via `pit_node` telemetry).
- **`watchdog.py` / `dashboard.py`**: supervise and monitor `pit` (`/dev/neo-pit-pcb`) in place of `pwm` (`/dev/maestro`) and the standalone `imu` node.

### Removed

- The Pololu Maestro drive path and the I2C IMU node, now superseded by `pit_node` and the Teensy: `pwm_node`, `maestro.py`, `imu_node`, `config/pwm.yaml`, `launch/pwm.launch.py`, `launch/imu.launch.py`, their unit tests, the `/dev/maestro` udev rule, and the `TestMaestro` / Pi-side `TestLSM9DS1` hardware checks. The `lsm9ds1_cal.yaml` / `lsm9ds1_mag_cal.yaml` calibration files stay; `pit_node` reads them.

## 0.2.2 - 2026-07-05

Offline Intel RealSense D435i firmware flashing for airgapped fleet units. The D435i IMU needs firmware >= 5.17.0.9 to stream on the Pi 5's xHCI USB controller (older firmware dies with `Motion Module force pause`); camera firmware lives in the camera's own flash, not on the disk, so cloning the golden image neither carries the update to another camera nor breaks an already-updated one. Each unit must be flashed individually, and airgapped units cannot fetch the image at flash time.

Notes:

- Verified on-robot: flashed unit serial 943222070134 from 5.11.1.100 to 5.17.0.9, then brought the camera up and confirmed depth, color, and IMU all publish. The IMU (`/camera/camera/accel|gyro|imu`) streams real data post-flash (accel reads the gravity vector, ~9.1 m/s2) where the old firmware published nothing. A transient `Motion Module failure / HID set_power` warning still fires once at init on the Pi 5 xHCI combo but does not stop the stream.

### Added

- **`scripts/flash_realsense_offline.sh`** and **`racecar setup realsense`** flash the D435i from a locally-staged image with no network access. The `.bin` (default `/opt/racecar/firmware/D4XX_FW_Image-<version>.bin`, staged once into the golden image before cloning) and `rs-fw-update` both travel in the clone; the tool reads the local `.bin` and pushes it over USB. Idempotent (a camera already at the target `5.17.0.9` is a no-op), reports current-vs-target with `--check`, targets one camera by `--serial` when several are attached, falls back to DFU recovery mode on a failed normal-mode flash, and re-verifies the version afterward. Target version and staging dir override via `--version`/`--fw-dir` or `RACECAR_RS_FW_VERSION`/`RACECAR_RS_FW_DIR`.
- **Tests**: `flash_realsense_offline.sh` added to the standalone-script sanity set (`test_setup_scripts.py`); two `racecar setup realsense` dispatch tests in `test_racecar_tool.py`.

### Changed

- **`docs/realsense_topics.md`**: added the airgapped fleet-flash procedure and corrected the `rs-fw-update` library-path note. `sudo` strips `LD_*` from the environment even with `-E`, so the ROS-packaged binary needs `LD_LIBRARY_PATH` passed explicitly via `sudo env`; enumeration and post-flash verify run as the invoking user (the normal `0b3a` device is reachable via the `video`/`plugdev` groups) and only the flash itself uses `sudo`.

## 0.2.1 - 2026-07-05

Refines the RealSense integration: the color stream moves to `/camera/color`, depth is exposed on `/camera/depth` as a working API, and the RealSense IMU feeds a fusion node so the Teensy LSM9DS1 can join later.

### Added

- `imu_fusion_node` (with `launch/imu_fusion.launch.py` and `config/imu_fusion.yaml`) merges `/imu/realsense` and `/imu/lsm9ds1` into `/imu/fused`, averaging when both are fresh and passing the single source through otherwise. The RealSense IMU is remapped from `/camera/imu` to `/imu/realsense`.

### Changed

- Color is remapped to `/camera/color` and depth to `/camera/depth` (was `/camera/forward` and the RealSense depth default); decimation is disabled so depth stays 640x480. `edgetpu.yaml`, `watchdog.py`, and `dashboard.py` follow the new topics, and `teleop.launch.py` runs `imu_fusion` in place of the standalone `imu`.

### Fixed

- `setup_realsense.sh` now chmods the motion module's `enable_sensor` at the HID-sensor node, not just the `iio:device*` attributes. Without it the accelerometer failed with "Failed to enable_sensor ... Permission denied", read zeros, and crashed the camera node.

## [0.2.0] - 2026-07-05

Camera subsystem moves to an Intel RealSense D435i as the single forward camera, retiring the Logitech BRIO / Arducam gscam hybrid. The RealSense color stream is published on `/camera/forward`, the topic `edgetpu_node` and the student library (`camera_real.py`) already read, so the forward-camera contract is unchanged while the physical source and the depth/IMU streams are new.

Notes:

- `realsense2_camera` is not installable on the dev workstation, so the D435i launch and the `SetRemap` onto `/camera/forward` are verified by build + lint here and need a bench check on the Pi. If `SetRemap` does not propagate into the included `rs_launch.py`, the fallback is a `topic_tools relay` (already an apt dependency) or a direct `realsense2_camera_node` with a remapping.

### Added

- **`launch/realsense.launch.py`** brings up the D435i via `realsense2_camera` (`rs_launch.py` with Pi 5 tuned profiles) and a `SetRemap` that publishes the color stream as `/camera/forward`. Depth is on `/camera/depth/image_rect_raw`, the camera IMU on `/camera/imu`. A pre-launch `fix-realsense-imu.sh` sets the HID-sensor IIO permissions the D435i IMU needs on the Pi 5.
- **`scripts/setup_realsense.sh`** (phase 8 of `setup_all.sh`) installs `realsense2_camera` and the IMU permission fix (script, udev rule, boot service).
- **`realsense2_camera`** dependency in `package.xml`.
- **`docs/realsense_topics.md`** documents the streams, profiles, and known issues.
- RealSense hardware check in `test/test_hardware.py` (USB `8086:0b3a`).

### Changed

- **`/camera/forward` is now the RealSense color stream** rather than the BRIO gscam feed; `edgetpu_node` and the student library need no change. The `realsense` entries in `watchdog.py` and `dashboard.py` track `/camera/forward`.
- **`teleop.launch.py`** launches `realsense` in place of `camera_forward` + `camera_backward`.

### Removed

- **Logitech BRIO forward camera and Arducam B0578 backward camera**, including `launch/camera_forward.launch.py`, `launch/camera_backward.launch.py`, and the four `config/camera_{forward,backward}*.yaml` files. There is no backward camera; the `/camera/backward` topic is gone.
- **`gscam` dependency** and **`scripts/patch_gscam.sh`** (the gscam overlay build/patch phase). `setup_all.sh` is now eleven phases.
- **`/dev/cam_forward` and `/dev/cam_backward`** udev symlinks.

## 0.1.0 - 2026-05-13

QoL: give the `racecar` tool authority over which `~/jupyter_ws/<folder>/library/` is on Python's `sys.path`, so student scripts (e.g. `labs/demo.py`) can `import racecar_core` without a manually-placed `.pth` or `sys.path` hack. Matches the sim installer's existing convention (a `racecar_student.pth` in site-packages) but anchored to user site-packages since the Pi has no venv.

Notes:

- The fix-the-installer-side counterpart (template `${RACECAR_DIR}/library` into the `.pth` from the rsync path during install) is tracked separately in `racecar-neo-installer`. This change gives the on-Pi user the ability to *re-select* without re-running the installer; useful when a student keeps multiple work folders side-by-side (e.g. course copy + personal copy + experimental clone).

### Added

- **`racecar library` subcommand** in `scripts/racecar-tool.sh` manages `racecar_student.pth` in the user site-packages dir (`~/.local/lib/pythonX.Y/site-packages/`, resolved via `python3 -c 'import site; print(site.getusersitepackages())'`). Actions:
  - `--select <folder>`; point the `.pth` at `~/jupyter_ws/<folder>/library/`. Validates the folder exists and contains `library/racecar_core.py` before writing; rejects with a usage hint otherwise. Both `--select foo` and `--select=foo` forms accepted.
  - `--list`; enumerate `~/jupyter_ws/` subdirectories that look like valid student libraries (filtered by presence of `library/racecar_core.py`). The currently-selected folder is prefixed with `*`. Random clones that don't ship a library are skipped so the list only shows actionable candidates.
  - `--reset`; delete the `.pth` file. Idempotent; reports cleanly when there's nothing to remove.
  - `--status`; print the currently-selected library path (and the `.pth` file location), or, on a fresh system, an explicit "no library selected" + the `--select` hint. Read-only; always exits 0. Emits a warning if the recorded path no longer contains `racecar_core.py` (stale selection).
  - `--help` / `-h`; full usage block.
- Bash completion entries for `racecar library` (action flags + dynamic folder completion for `--select`, filtered the same way `--list` is).
- 15 new tests in `test/test_racecar_tool.py` (under `TestLibrary`): HOME-isolated fixtures (`PYTHONUSERBASE` pinned to `tmp_path` so `site.getusersitepackages()` resolves inside the sandbox), covering help/usage, list filtering, select success + both rejection paths, reset idempotency, status pre/post-select, and the `*` marker in `--list`.

### Changed

- Bumped `<version>` 0.0.9 -> 0.1.0 in `package.xml` and `setup.py`. Minor-version bump because this is a new user-facing capability, not a bugfix.

## 0.0.9 - 2026-05-13

New-machine audit: full `setup_all.sh` run on a fresh Ubuntu 24.04 Pi 5 (NVMe-only) surfaced three independent fleet-portability bugs that all silently produced a "mostly working" robot. No driver code changes; setup scripts and udev rules only.

Verified on fresh hardware:

End-to-end re-run of `setup_all.sh` on a fresh Pi 5 (NVMe-only, no SD): all 11 phases complete without error, `groups` shows `racecar adm dialout cdrom sudo dip video plugdev users lpadmin sambashare i2c gpio spi`, `/dev/spidev0.0` is `root:spi 0660`, `/dev/gpiochip0` is `root:gpio 0660`, `/dev/maestro` -> `ttyACM0`, `/dev/lidar` -> `ttyUSB0`, `/dev/cam_forward` -> `video0`. Only outstanding device is `/dev/cam_backward` (Arducam B0578) which appears when the camera is plugged in; its rule was already VID:PID-based and correct.

### Fixed

- **`setup_raspi_config.sh` hung at step 4/11 on Ubuntu.** Ubuntu ships an older fork of `raspi-config` than current Raspberry Pi OS; it lacks the `do_serial_cons` / `do_serial_hw` split and only has the older combined `do_serial`. The call to `do_serial_cons 1` exited with `not found`, and under `set -eo pipefail` aborted the whole orchestrator. Now feature-detects via `grep '^do_serial_cons\b' /usr/bin/raspi-config` and falls back to `do_serial 1 1` + manual `enable_uart=1` in `config.txt` + a belt-and-suspenders sed that scrubs stray `console=serial0/ttyAMA0/ttyS0` entries from `cmdline.txt`. Header documents the Ubuntu-fork quirks (combined helper, plus the benign `DTOVERLAY[warn]: no matching platform found` that `do_i2c` / `do_spi` emit on Ubuntu; the underlying dtparam edits still take effect).
- **`spi` and `gpio` groups didn't exist on Ubuntu's Pi image.** `setup_user_env.sh` already had a loop that added the user to `dialout i2c spi gpio video`, but the loop's `getent group ... || continue` guard silently skipped any group the OS didn't ship. Ubuntu 24.04 doesn't ship `spi` or `gpio` (RPi OS creates them via raspi-gpio / wiringpi). Result: `/dev/spidev0.0` was reachable only by accident (Ubuntu ships it as `root:dialout` with an ACL), and `/dev/gpiochip0` (`root:root 0600`) required `sudo` for any gpiozero / lgpio / RPi.GPIO use. Fix runs `groupadd --system spi gpio` if absent, before the membership loop, so the loop actually adds the user. Two new lines in `scripts/udev/99-racecar.rules` chgrp `/dev/spidev*` into `spi` and `/dev/gpiochip*` into `gpio` with mode 0660. Since `setup_user_env.sh` runs at step 3/11 and `setup_udev.sh` at step 5/11, groups exist by the time udev tries to use them.
- **Maestro and Logitech BRIO udev rules were pinned to a single per-unit serial.** Every Pololu Maestro and every BRIO has a unique factory serial; the rules in `99-racecar.rules` hardcoded `ENV{ID_SERIAL_SHORT}=="00251464"` for the Maestro and `ATTRS{serial}=="0C357E4B"` for the BRIO, which only matched the dev machine's specific hardware. On any other car the `/dev/maestro` and `/dev/cam_forward` symlinks silently failed to appear, and consumers fell back to `/dev/ttyACM0` (which the Coral / joystick passthrough can transiently grab; the same v0.0.7 footgun the symlink contract was supposed to close). Both rules now match on VID:PID only (`1ffb:0089` + `ID_USB_INTERFACE_NUM=00` for the Maestro command port; `046d:085e` + `index=0` for the BRIO capture node), matching the convention the lidar and Arducam rules already followed.

### Changed

- Bumped `<version>` 0.0.8 -> 0.0.9 in `package.xml` and `setup.py`.

## 0.0.8 - 2026-05-13

Ship the pip dependencies the v2 student library needs to run on Python 3.12 / Pi 5. No driver code changes; `setup_jupyter.sh` only.

### Added

- `scripts/setup_jupyter.sh` now installs three additional pip packages required by the v2 student library and the `labs/tests/test_async_core_real.ipynb` walkthrough: `ipywidgets` (live FPS / joystick / detection widgets; JupyterLab 4.x renders `ipywidgets >= 8` natively, no labextension step needed), `pandas` (backs `telemetry_real.visualize()` reading the recorded CSV), and `matplotlib-inline<0.2` (the IPython inline matplotlib backend). Idempotent: each dep is import-probed under the target user first, and `pip install` only runs for the missing ones; re-runs after a successful install are silent. The matplotlib-inline probe is version-aware so a system that already has a stale 0.2.x installation (e.g. pulled transitively by `ipykernel` before the pin landed) gets re-resolved to 0.1.x.
  - **Why `matplotlib-inline<0.2`:** the 0.2 line calls `matplotlib.rcParams._get(...)`, which only exists in matplotlib >= 3.10. Pi-OS bookworm/noble ship apt matplotlib 3.6.3, so on Python 3.12 (the Pi 5 default) the 0.2.x transitive blows up the first `plt.subplots()` call inside Jupyter with `AttributeError: 'RcParams' object has no attribute '_get'`. Pinning 0.1.x keeps the inline backend usable on the current apt matplotlib.
- **nptyping intentionally not added.** An earlier v0.0.8 draft pinned `nptyping<2` because the v1 student library used the deprecated `NDArray[(480, 640, 3), np.uint8]` generic form. On Python 3.12 both nptyping branches are broken: 2.x raises `InvalidArgumentsError` at class definition (incompatible `Shape["..."]` API), and 1.4.4 triggers a runaway recursion between `typing._type_repr` and nptyping's `__repr__` that adds ~30 s to a cold `import racecar_core`. MITUavNeo/uav-neo-library hit the same Py3.12 wall and resolved it by dropping nptyping entirely; every module that needed the `NDArray[...]` syntax got a 2-line inline stub instead. The racecar-neo v2 library v1.2.0 mirrors that pattern, so this driver doesn't need to ship nptyping at all.

## 0.0.7 - 2026-05-12

Functionality audit before tagging, plus the lidar/ModemManager hardening surfaced by the 2026-05-12 endurance test. Safety hardening, Pi 5 efficiency wins, and dead-code removal; no new features.

Deferred at release:

- **EdgeTPU under watchdog supervision**; the `1a6e:089a -> 18d1:9302` USB firmware enumeration needs its own retry-after-reset logic. v0.0.7 only marks edgetpu/dotmatrix as `supervised=False` on the dashboard.
- **Topic-name constants module**; topic strings repeat across nodes, watchdog, dashboard, launch files. Mechanical but large; punted.
- **PWM parameter nesting**; `motor.{channel,center_pwm,magnitude_pwm}` would read better than the flat parameters, but the YAML round-trip is non-trivial.
- **Watchdog failure-path test coverage**; cooldown, stale-child-kill, device-check-skip, volt-alarm-tripped branches are still mostly untested. Its own focused PR.
- **Shared `pi_health.py`**; RTC voltage classifier + BATT_V regex + rpi_volt hwmon walk live in watchdog, dashboard, and `test_hardware.py` with drift between copies.

### Added

- `racecar_neo_ros2_driver/launch_common.py`; `single_node_launch()` helper that builds a one-node `LaunchDescription` from `(arg_name, default_yaml, package, executable)` plus optional `node_name` / `remappings`. Per-node launch files (pwm, mux, throttle, gamepad, lidar, dotmatrix, edgetpu, camera_forward, camera_backward) collapse onto it; IMU stays bespoke (two YAML params).
- `mux_node` boot-time arming gate: new `startup_grace_sec` (default 1.0) and `arm_axis_threshold` (default 0.2) parameters. After boot the mux publishes zero until the grace period has elapsed AND it has seen one `/joy` frame with every axis below threshold. Defends against stuck-stick-at-power-on. New `joy_is_centered(axes, threshold)` helper.
- `dashboard.MONITORED` entries gain a `supervised` boolean. EdgeTPU and dotmatrix are marked `supervised=False` since the watchdog doesn't restart them; their card status is `'unsupervised'` rather than `'dead'` when absent.
- `PGREP_FAIL_THRESHOLD = 5` in `watchdog.py`. `_is_running` now counts consecutive pgrep exceptions per-pattern and escalates from "assume alive" to "assume down" after the threshold, so a broken pgrep can't mask a real outage forever.
- `test/test_mux.py::TestJoyCentered` covering the new arming-gate helper.
- `test/test_setup_scripts.py::test_scripts_use_pipefail` extends the existing `set -e` check.
- `docs/post-audit-tests.md`; on-robot walk-through for verifying v0.0.7.

### Fixed

- **Maestro hardcoded `/dev/ttyACM0`** in `pwm_node.py` and `maestro.py`. Footgun for `ros2 run` invocations without `--params-file` (Coral / joystick passthrough can grab ACM0 transiently). Both now default to `/dev/maestro`; the udev symlink contract.
- **Gamepad node didn't clip to `[-1, 1]`** before publishing. A miscalibrated EasySMX or a typo'd `throttle_sign` could escape downstream. Throttle clamps already; the `[-1, 1]` contract is now enforced at every boundary.
- **`watchdog.py` shelled out to `ros2 topic list` every 5 s**; measurable Pi 5 CPU + DDS discovery pressure. Replaced with an in-process rclpy `Node` (`racecar_watchdog`) spun in a daemon thread, calling `node.get_topic_names_and_types()` directly. `_get_active_topics()` keeps the subprocess fallback for module-level helper tests.
- **`dashboard.py` fan-out of `ros2 topic hz` subprocesses** every 3 s, leaking zombies on `join(timeout)` mismatches. Replaced with a single long-lived rclpy node (`racecar_dashboard`) that subscribes BEST_EFFORT to each `RATE_TOPICS` entry, records monotonic arrival timestamps in a per-topic deque, and computes Hz over a 3 s window. Late-binding `attach_subscriptions()` picks up new publishers each tick.
- **`dashboard.py` read the full `watchdog.log` every refresh.** Replaced with seek-from-end so only the last 4 KB are read regardless of file size.
- **`dotmatrix_node` re-rendered text width every tick**; `PIL.Image` allocation at 15 Hz. Now memoized on `(message, id(font), height)`; `PIL` import hoisted to module top.
- **`watchdog.py` leaked the per-restart `log_fh`.** `_child_procs` now stores `(proc, log_fh)` tuples and closes the handle when the child is reaped.
- **`dashboard.py` dead `import os`** removed. `import re` hoisted out of `_read_battery_voltage` to module top per Google style.
- **`dotmatrix_node._latest_joy`** was assigned but never read. Dropped.
- **`launch/teleop.launch.py::_gated_include`** had two near-identical TimerAction branches. `TimerAction(period=0.0, condition=...)` honors the condition correctly, so the special-case was unnecessary. Collapsed.
- **`setup_networking.sh` destructive step ordering**; `nmcli connection delete` of prior Wi-Fi client connections ran before `netplan apply` on eth0. Any failure under `set -e` between them could strand an SSH-over-WiFi user. Reordered: dispatcher install -> AP configure + bring up -> eth0 netplan apply -> delete prior Wi-Fi client. The user's existing WiFi survives any earlier failure now.
- **Bash `pipefail` missing across phase scripts**; `set -e` alone let `wget | dpkg -i` chains silently mask upstream failures. Standardized to `set -eo pipefail` across phase scripts + orchestrator; `test_scripts_use_pipefail` enforces it. `-u` not adopted yet (per-script audit of `${VAR:-default}` usage needed first).
- **Watchdog and dashboard module docstrings** trimmed to one-line summaries.
- **Lidar silently stopped publishing under ModemManager probe**; 2026-05-12 8h endurance: a snap-store refresh triggered `systemctl daemon-reload`, ModemManager re-probed every tty, and its probe of the lidar's CP2102 (`10c4:ea60`) desynced the sllidar SDK's binary frame reader. Process stayed alive, `/scan` stayed advertised, no scans came through. Two-part fix: (1) `scripts/udev/99-racecar.rules` adds `ENV{ID_MM_DEVICE_IGNORE}="1"` to the lidar rule so MM never opens that port, and (2) `scripts/watchdog.py` gains a `freshness_sec` field on NODES entries; if set, the watchdog subscribes via rclpy (BEST_EFFORT) and treats the topic as failed when no message arrives within the window, separately from process-presence. Only `lidar` opts in (`freshness_sec=5.0`), with a post-restart grace so cooldown can't trigger a self-restart loop. New tests cover the udev rule and the freshness monitor.
- **Mux arming gate never fired on the EasySMX**; `joy_is_centered` checked every axis under threshold 0.2, but axes[2] (LT) and axes[5] (RT) rest at +1.0 in Xbox-360 mode. Result: the v0.0.7 arming gate blocked driving entirely on the real controller. Added `arm_ignore_axes` parameter (default `[2, 5]`) that `joy_is_centered` skips during the centered check, leaving the stick axes (0, 1, 3, 4) fully gated. Three new tests cover the trigger-at-rest case, the ignore-axes path, and that ignoring triggers doesn't excuse a stuck stick.

### Changed

- Bumped `<version>` 0.0.6 -> 0.0.7 in `package.xml` and `setup.py`.
- `config/mux.yaml` documents the new `startup_grace_sec` and `arm_axis_threshold` parameters.
- `Maestro.__init__` docstring updated to mention `/dev/maestro`.

## 0.0.6 - 2026-05-11

Phase 6: networking. eth0 dual-IP for predictable wired access, wlan0 isolated AP so anyone within range can reach the robot's dashboard / JupyterLab / SSH without needing existing WiFi infrastructure.

### Added

- `scripts/setup_networking.sh`; installs a NetworkManager dispatcher that blocks `FORWARD` on `wlan0` (AP isolation), removes prior WiFi-client connections on `wlan0`, creates the racecar AP via `nmcli` (WPA2 / 2.4 GHz / channel 6 / 10.42.0.1/24), and writes `/etc/netplan/99-racecar-eth0.yaml` with both static (default `192.168.52.200/24`) and DHCP on eth0. Idempotent; re-running only writes files that changed. **Not invoked by `setup_all.sh`** since reconfiguring wlan0 can drop SSH-over-WiFi sessions during a fresh install.
- All tunables parameterized via env vars (`RACECAR_AP_SSID`, `RACECAR_AP_PSK`, `RACECAR_AP_CHANNEL`, `RACECAR_AP_ADDR`, `RACECAR_ETH_STATIC`) AND via `~/.config/racecar/networking.env` (persisted overrides loaded on every run, current-shell env vars take precedence).
- `racecar setup <phase>` shell-tool subcommand. Phases:
  - `all`; runs the 11-phase orchestrator (`scripts/setup_all.sh`)
  - `networking`; runs `scripts/setup_networking.sh` after persisting any `--flag=value` to `~/.config/racecar/networking.env`. Flags: `--ssid`, `--psk`, `--channel`, `--ap-addr`, `--eth-static`. Plus `--show` (print persisted overrides), `--reset` (delete the persisted file), `--help`.
- Tab completion: `racecar setup <TAB>` offers `all` / `networking`; `racecar setup networking <TAB>` offers the flag set.
- `test/test_setup_scripts.py::TestNetworkingScript`; verifies the script exists, executable, `bash -n` clean, references all five `RACECAR_*` env vars, loads the persisted config, has the iptables AP-isolation dispatcher wired up, AND is intentionally **not** referenced from `setup_all.sh`.
- `test/test_racecar_tool.py::TestSetup`; flag parsing (`--help`, `--show` with/without persisted file, `--reset`), unknown phase / unknown flag error paths.
- `test/test_setup_scripts.py` gains a `STANDALONE_SCRIPTS` list separating "scripts the orchestrator calls" from "scripts the user runs manually" (currently just `setup_networking.sh`).
- `docs/networking_test_checklist.md`; walk-through checklist for verifying v0.0.6 networking end-to-end (pre-flight, persistence, the destructive reconfiguration, AP-client connectivity, isolation, idempotency, reboot persistence).
- `dotmatrix_node` splash screen: new `splash_message` parameter (default `>>> Welcome to RACECAR Neo! >>>`) scrolls once on node startup, then yields to the normal glyph / label / pixels / text render path. New `splash_period_sec` parameter (default 8.0 s) controls the scroll speed independently of the regular `scroll_period_sec`. Empty `splash_message` disables. `/dotmatrix/pixels` and `/dotmatrix/text` interrupt the splash immediately (they sit higher in the priority cascade).
- `scripts/modprobe.d/blacklist-hid-nintendo.conf`; blacklists `hid_nintendo` so the EasySMX KC-8236 gamepad downgrades to Xbox 360 mode on Pi 5. Installed by `setup_udev.sh`, which also `cmp`-gates an `update-initramfs -u` (needed because `hid_nintendo` can auto-load from initramfs before `/etc/modprobe.d/` is read).

### Fixed

- `racecar setup networking --ssid=foo --show` now persists `foo` BEFORE printing the file contents. The first cut made `--show` short-circuit before the persist step, so flags combined with `--show` were silently lost. Two-pass parse: collect every flag first, then act. Same fix path rejects `--reset` combined with override flags (those would be deleted immediately; almost certainly a user error). Regression covered by `test_networking_flag_persists_when_combined_with_show` and `test_networking_reset_with_overrides_errors`.
- `scripts/setup_networking.sh` idempotency: previously a no-op re-run still reported "Dispatcher installed" / "Connection already exists; reapplying settings" / "Applying netplan..." (touching the live AP and bouncing eth0 for nothing). Now the script:
  - Writes the dispatcher only if its content differs (`cmp` vs the live file).
  - Probes `NetworkManager-dispatcher.service` with `is-enabled --quiet`, not `is-active --quiet` (the service is D-Bus activated and exits when idle, so it's `inactive` between events even though it'll fire correctly).
  - Diffs each AP-connection setting against `nmcli -g` output before calling `nmcli connection modify`.
  - Only `nmcli connection up`s the AP when settings changed or the connection isn't currently activated (avoids dropping AP clients during clean re-runs).
  - Only `netplan apply`s when the netplan YAML actually changed (eliminates the noisy `systemd-networkd is not running` warning on no-op re-runs).
- `scripts/setup_networking.sh` enables `NetworkManager-dispatcher.service` if it's not already enabled. Without it, the AP-isolation dispatcher script gets installed but never invoked, so the `iptables FORWARD REJECT` rules silently never apply. On Ubuntu Server the service is enabled by default; on Raspberry Pi OS / Ubuntu Desktop it ships disabled, which is what failed on the first install.
- EasySMX KC-8236 wrong-button-mapping on cold boot: the controller spoofs Nintendo Switch Pro VID:PID (`057e:2009`), and kernels >= 5.16 (= every Pi 5 image) ship `hid_nintendo` which claims it and binds it as a Switch controller; A/B/X/Y swapped from Xbox, no `/dev/input/js0`, no force feedback. **Worked fine on Pi 4 only because its older kernel image lacked `hid_nintendo`.** Fix: blacklist `hid_nintendo` system-wide. With the driver out of the way, the controller's firmware times out waiting for a HID handler and downgrades itself to Xbox 360 mode (`2f24:016d`), which binds cleanly to `xpad`. Tradeoff acknowledged: a real Nintendo Switch Pro Controller wouldn't work on the racecar either; not a use case we support. Verified on-robot: `lsusb` reports `2f24:016d`, `/dev/input/js0` present, mux mode-switch via LB/RB works.
  - **Two earlier attempts were tried and removed:** (a) udev rule unbinding from `usbhid`; `hid-nintendo` re-grabbed instantly; (b) udev rule unbinding from the `nintendo` HID driver directly; same problem, the kernel re-runs match logic and `nintendo` is the only driver willing to claim `057e:2009`. The mode-switch only triggers when no driver responds at all, which requires the system-wide blacklist.

### Changed

- Bumped `<version>` 0.0.5 -> 0.0.6 in `package.xml` and `setup.py`.
- README: new top-level Networking section documenting the workflow, defaults, persistence file location, and verification commands. `racecar` shell-tool list expanded to include `setup`.

## 0.0.5 - 2026-05-11

Phase 5 polish: log noise eliminated, raspi-config consolidated, real Coral latency test, README brought current with v0.0.3 + v0.0.4 features.

### Added

- `scripts/setup_raspi_config.sh`; consolidates the raspi-config flags the racecar stack depends on: `do_i2c 0` (IMU), `do_spi 0` (dot matrix), `do_serial_cons 1` + `do_serial_hw 0` (frees `/dev/serial0` for future modules; getty no longer holds the UART). Idempotent. Wired as phase 4 of `setup_all.sh` (now 11 phases).
- `config/camera_forward_info.yaml` and `config/camera_backward_info.yaml`; `sensor_msgs/CameraInfo` placeholder files referenced by `camera_info_url` in each camera config. Stops gscam from logging an ERROR + WARN on every boot trying to read a missing file. Replace via `ros2 run camera_calibration cameracalibrator ...` when real calibration is needed.
- `test/test_hardware.py::TestCoral::test_inference_within_latency_budget`; loads the bundled efficientdet-lite0 model, runs 10 timed inferences with a synthetic frame, asserts mean latency < 100 ms. Skips cleanly when `edgetpu_node` is already holding the USB device. Catches Coral firmware regressions / wrong-model-format issues the existing import tests miss.

### Changed

- Bumped `<version>` 0.0.4 -> 0.0.5 in `package.xml` and `setup.py`.
- `launch/teleop.launch.py` migrates `LaunchConfigurationEquals` -> `IfCondition(EqualsSubstitution(...))` (the deprecated `LaunchConfigurationEquals` was logging a DeprecationWarning every teleop start).
- `config/camera_forward.yaml` and `config/camera_backward.yaml` set `camera_info_url: "package://racecar_neo_ros2_driver/config/camera_*_info.yaml"` and drop the inline placeholder fields (those have moved into the sibling `*_info.yaml` files).
- `scripts/setup_dotmatrix.sh` no longer enables SPI; that responsibility moved to `setup_raspi_config.sh`. The dotmatrix script is now just `pip install luma.led_matrix`.
- `README.md` documented Phase 3 + 4 features: 11-phase setup, the full `racecar` subcommand list (`cd`, `watchdog`, `service`, `selftest`, `cleanup`), the dashboard at `:8080`, and JupyterLab at `:8888`.

### Fixed

- gscam camera calibration noise on every boot; `Unable to open camera calibration file` ERROR + `Camera calibration file not found` WARN are gone now that both cameras have a real (placeholder) `camera_info` YAML loaded via `package://` URLs.
- `LaunchConfigurationEquals` deprecation warning on every teleop start.

## 0.0.4 - 2026-05-11

Safety + recovery infrastructure: full-stack launch wrapper, restart-on-failure watchdog, four systemd services (teleop / watchdog / dashboard / jupyter), a real-time web dashboard, and quality-of-life additions to the `racecar` tool.

Skipped at release:

- **Phase 4D; image_relay.py**; UAV Neo's QoS-matched relay shim is a 30-line stdlib script worth porting only when something actually needs a QoS-adapted republish. Nothing in the racecar stack currently does (gscam publishes directly to `/camera/forward` with sensor_data QoS, which `edgetpu_node` subscribes to with matching QoS). Deferred; will land if and when a consumer needs it.

### Added

**Phase 4A; Full-stack launch + wrapper:**
- `launch/teleop.launch.py` promoted to a full-stack aggregator. Always launches the control pipeline (joy / gamepad / mux / throttle / pwm) and conditionally includes each sensor / ML / display subsystem via `<name>_enable` launch arguments (default `true`). EdgeTPU is delayed 10 s for Coral USB firmware enumeration; the backward camera is delayed 5 s to stagger USB bandwidth contention.
- `scripts/launch_teleop.sh`; runtime wrapper that creates `~/logs/<YYYYMMDD_HHMMSS>/`, updates `~/logs/latest` symlink atomically, sweeps FastRTPS SHM orphans (`/dev/shm/fastrtps_port*`), exports `ROS_LOG_DIR` / `ROS_HOME`, tees stdout/stderr into `teleop.log`, and `exec`s `ros2 launch` so systemd tracks the launch PID directly.

**Phase 4B; Node watchdog:**
- `scripts/watchdog.py`; supervises 8 nodes (pwm, throttle, mux, gamepad, imu, lidar, camera_forward, camera_backward). Two-signal liveness (`ros2 topic list` + `pgrep` on the entry-point path), 30 s restart cooldown, SIGTERM -> SIGKILL escalation with `pkill -f`, hardware-aware skip when the device is missing (e.g. unplugged Maestro), FastRTPS SHM orphan sweep every 60 s, Pi 5 PMIC under-voltage sticky-alarm watch. Each restart spawns `ros2 launch racecar_neo_ros2_driver <node>.launch.py` with its own log under `~/logs/latest/restart_<node>_<ts>.log`. EdgeTPU + dot matrix are intentionally out of scope (USB firmware re-load risk, non-safety-critical).
- `racecar watchdog` shell-tool entry point.

**Phase 4C; systemd services:**
- `scripts/racecar-teleop.service`; Type=exec, User=racecar, Restart=on-failure, KillMode=control-group; `ExecStart=launch_teleop.sh`. `Wants=racecar-watchdog.service` pulls the watchdog along on manual start; the watchdog's `BindsTo=racecar-teleop.service` stops it again when teleop stops.
- `scripts/racecar-watchdog.service`; `ExecStartPre=/bin/sleep 15` lets teleop settle before the watchdog first samples liveness.
- `scripts/racecar-dashboard.service`; port 8080 status page (see Phase 4E).
- `scripts/racecar-jupyter.service`; JupyterLab on port 8888 with PYTHONPATH / AMENT_PREFIX_PATH / LD_LIBRARY_PATH pre-set so `import rclpy` and `import racecar_neo_ros2_driver` work inside notebooks.
- `scripts/setup_services.sh`; idempotent installer: drops unit files in `/etc/systemd/system/`, runs `systemctl daemon-reload`, and enables each unit. Does not start them; user controls when the stack first comes up.
- `scripts/setup_jupyter.sh`; `pip install --user jupyterlab` and creates `~/jupyter_ws/` with a starter README.
- `setup_all.sh` now orchestrates 10 phases (added `setup_jupyter.sh` and `setup_services.sh`).

**Phase 4E; Web dashboard:**
- `scripts/dashboard.py`; stdlib-only HTTP server on `0.0.0.0:8080`. Background thread polls `ros2 node list` / `ros2 topic list` and measures `ros2 topic hz` for 7 key topics in parallel; cached snapshot served as JSON at `/api/status` and rendered as a single-page dashboard at `/`.
- 10 node-status cards (one per monitored subsystem including edgetpu + dotmatrix); 7 topic-rate rows (`/motor`, `/mux_out`, `/imu`, `/scan`, `/camera/forward`, `/camera/backward`, `/edgetpu/inference`); System Health cards (RTC backup-battery voltage via `vcgencmd pmic_read_adc BATT_V` with green/yellow/red thresholds at 3.0 V / 2.7 V, and the Pi 5 PMIC sticky under-voltage alarm); live tail of `~/logs/latest/watchdog.log`.
- System Health diagnostics refresh on a separate 60 s cadence (slow-changing; avoids hammering vcgencmd / hwmon every 3 s).
- `scripts/dashboard.html`; HTML template lives in a separate file (so flake8 doesn't drown in long-line warnings on embedded CSS / JS). Auto-refreshes every 3 s.

**`racecar` tool additions:**
- `racecar cd`; chdir to the package source root (function, not subprocess, so the cd sticks in the user's shell).
- `racecar service <action>`; `install`, `start`, `stop`, `restart`, `enable`, `disable`, `logs <unit>`, `status`, `help`. Default action `status` lists `active=` and `enabled=` per unit. Tab-completion offers the action set and (for relevant actions) the unit list `teleop / watchdog / dashboard / jupyter`.
- `racecar cleanup [--dry-run | --force]`; list / kill stale racecar processes and FastRTPS SHM orphans. Uses sudo for root-owned PIDs when forced. Dry-run by default so it's safe to alias to a keybind.
- `racecar watchdog`; runs the supervisor in the foreground (logs to `~/logs/latest/watchdog.log`).
- `racecar teleop` now invokes `launch_teleop.sh` instead of `ros2 launch` directly so users get the same log dir / SHM cleanup as systemd-managed runs.

**Tests (now 327 total):**
- `test/test_watchdog.py`; NODES dict schema for all 8 nodes (required keys, topics start with `/`, launch files exist, callable checks); camera kill-pattern disambiguation; restart cooldown sanity; helpers (`_clean_fastrtps_orphans`, `_is_running`, `_find_rpi_volt_alarm`).
- `test/test_dashboard.py`; `MONITORED` covers all 10 subsystems; `RATE_TOPICS` are a subset of monitored publishers; `get_status()` returns JSON-serializable snapshot with required keys; HTML template is present and references `/api/status`; title says RACECAR Neo (regression guard against UAV Neo leftover); `_classify_rtc` thresholds (3.0 V healthy, 2.7 V stale, below 2.7 V dead); `_collect_system_health` returns both `rtc` and `under_voltage` entries with valid statuses; port is 8080.
- `test/test_setup_scripts.py::TestSystemdServices`; all four `.service` files exist, contain `[Unit] [Service] [Install]`, `WantedBy=multi-user.target`, `User=racecar`, `BindsTo` + `After` on watchdog, `Wants=racecar-watchdog.service` on teleop, correct ExecStart referents.
- `test/test_setup_scripts.py::TestLaunchWrapper`; `launch_teleop.sh` exists + executable, `bash -n` clean, creates log dir + symlink, sweeps FastRTPS SHM, `exec`s ros2 launch.
- `test/test_racecar_tool.py`; new tests for `cd`, `cleanup`, `service` (status/help/error paths).
- `test/test_hardware.py::TestGamepad`; replaces `TestEasySMX`; accepts both joydev (`/dev/input/jsN`) and evdev (`/dev/input/eventN`) so the test passes against the user's Switch Pro Controller (which only exposes evdev).

### Changed

- Bumped `<version>` 0.0.3 -> 0.0.4 in `package.xml` and `setup.py`.
- `scripts/setup_all.sh` orchestrator: 8 -> 10 phases.
- `scripts/setup_dotmatrix.sh` adds SPI enable via `raspi-config nonint do_spi 0` (no-op on machines without raspi-config).

## 0.0.3 - 2026-05-11

ML inference, dot matrix display, stable device paths, and a unified `racecar` developer CLI.

### Added

**Phase 3A; Coral EdgeTPU object detection:**
- `edgetpu_node`; subscribes to `/camera/forward`, runs object detection on the USB Coral, and publishes `vision_msgs/Detection2DArray` on `/edgetpu/inference` plus a heartbeat `diagnostic_msgs/DiagnosticArray` on `/diagnostics`
- Numpy-only image path; no `cv_bridge` / `cv2` dependency. PIL bilinear resize keeps the package opencv-free
- SSD-style output-tensor auto-detection (`map_output_tensors`); works with any 4-output EfficientDet-Lite / SSD-MobileNet variant; no hardcoded output indices
- Retry-once `make_interpreter` to absorb the cold-boot Coral firmware load (USB ID flip from `1a6e:089a` to `18d1:9302`)
- `config/edgetpu.yaml`; model + labels paths, score threshold, max detections, image topic, diagnostics period
- `launch/edgetpu.launch.py`; standalone launch (watchdog restart target)
- `scripts/setup_coral.sh`; idempotent userspace install: `libedgetpu1-std.deb` + `tflite_runtime` and `pycoral` wheels (all vendored under `depend/`)
- Bundled model: `models/efficientdet_lite0_generic_edgetpu.tflite` + `models/labels.txt`

**Phase 3B; MAX7219 dot matrix driver:**
- `dotmatrix_node`; three input topics with priority (highest first):
  - `/dotmatrix/pixels` (`std_msgs/UInt8MultiArray`); 8x24 row-major pixel array for arbitrary frames. Non-zero is on; values stale after `pixels_timeout_sec` (default 5 s) revert to the next priority.
  - `/dotmatrix/text` (`std_msgs/String`); renders in `proportional(TINY_FONT)` with a patched diagonal `N` glyph; auto-scrolls when wider than the 24 px viewport (uses true `rendered_text_width`, not the over-counting `text_pixel_width`, so short messages render static).
  - Fallback; 8x8 pictographic mode glyph on the leftmost module (IDLE = pause bars, GAMEPAD = steering wheel, AUTONOMY = play triangle) plus a centered `IDLE` / `MAN` / `AUTO` text label on the right two modules. `MAN` is centered (per-mode origin precomputed) since `MANUAL` is 23 px (too wide for the 16 px label region).
- `config/dotmatrix.yaml` + `launch/dotmatrix.launch.py`; defaults to 3 cascaded modules (24x8 viewport on this robot)
- Module-level helpers `mode_glyph`, `mode_label`, `draw_glyph`, `decode_pixel_array`, `text_pixel_width`, `rendered_text_width`, `scroll_offset` for unit testing
- `scripts/dmatrix_patterns.py`; self-test pattern publisher (checkerboard, all-on, sweep, module-id, font A-Z 0-9 in static 6-char chunks)

**Phase 5B (pulled forward); udev rules:**
- `scripts/udev/99-racecar.rules`; stable symlinks `/dev/maestro`, `/dev/lidar`, `/dev/cam_forward`, `/dev/cam_backward`. Maestro rule pins `ID_USB_INTERFACE_NUM=00` so the symlink always binds the command CDC port (not the auxiliary TTL one). Arducam autosuspend disabled. Coral pre/post-init USB IDs get `GROUP="plugdev"`.
- `scripts/setup_udev.sh`; installs the rules and triggers a reload. Wired in as phase 4 of `setup_all.sh` (now 8 phases).
- `config/pwm.yaml`, `config/lidar.yaml`, `config/camera_forward.yaml`, `config/camera_backward.yaml` updated to reference the stable symlinks instead of `/dev/ttyACM0`, `/dev/ttyUSB0`, `/dev/video{0,4}`.

**`racecar` developer shell tool:**
- `scripts/racecar-tool.sh`; single `racecar` shell function exposing: `build`, `test`, `source`, `teleop`, `launch <name>`, `clear --dmatrix`, `udev`, `selftest --dmatrix[=<pattern>]`, `status`, `help`
- `selftest --dmatrix` runs hardware patterns through the live `dotmatrix_node` via `/dotmatrix/pixels` (checkerboard / all-on / sweep / module-id / font / all)
- Tab completion for subcommands; `racecar launch <TAB>` discovers launch files dynamically; `racecar clear --<TAB>` and `racecar selftest --<TAB>` offer their flags
- Extra args forward through (e.g. `racecar build --cmake-args ...`, `racecar launch dotmatrix dotmatrix_config:=/tmp/x.yaml`)
- `scripts/setup_user_env.sh` now sources `racecar-tool.sh` from `~/.bashrc` instead of installing five `racecar-*` aliases; cleans up legacy aliases on re-run

**Tests (now 206 total):**
- `test/test_dotmatrix.py`; glyph shapes, mode->bitmap mapping, label mapping (with rendered-width check), patched-N glyph integrity, `decode_pixel_array` (rgb8 + truncate + pad + bytes input), text width helpers, scroll math
- `test/test_edgetpu.py`; `image_msg_to_rgb` (rgb8 + bgr8), `resize_rgb` (PIL bilinear), `load_labels`, `map_output_tensors`
- `test/test_dmatrix_patterns.py`; pure-helper tests for checkerboard / all-on / sweep / module-id pattern generators
- `test/test_racecar_tool.py`; `bash -n` syntax, function definition, help rendering, error paths (`unknown command`, missing args, unknown flag), completion installation, `selftest` flag validation
- `test/test_setup_scripts.py::TestUdevRules`; rules file existence, symlink declarations, known VID:PID matches, Maestro `ID_USB_INTERFACE_NUM=00` pinning

### Changed

- Bumped `<version>` 0.0.2 -> 0.0.3 in `package.xml` and `setup.py`
- `scripts/setup_all.sh` now orchestrates 8 phases (added `setup_udev.sh` + `setup_coral.sh`)
- `scripts/setup_dotmatrix.sh` now also runs `raspi-config nonint do_spi 0` for fresh installs
- `scripts/clear_dotmatrix.py` default `--cascaded` 4 -> 3 to match physical hardware
- `dotmatrix_node` text path uses `TINY_FONT` (was `CP437_FONT`) so /dotmatrix/text fits more chars static; uses true `rendered_text_width` to decide scroll vs static (was the over-counting `text_pixel_width`)
- `setup.py` `data_files` ships `models/` to the install share so `model_path: "models/..."` resolves correctly via `get_package_share_directory`
- `test/test_hardware.py`; Maestro, RPLIDAR, BRIO, and Arducam classes now check the udev symlinks instead of raw `/dev/tty*` / `/dev/video*` paths

## 0.0.2 - 2026-05-11

Sensor integration phase + setup automation + a 107-test pytest suite that covers software, hardware connectivity, and the setup scripts themselves.

### Added

**Sensors (Phase 2):**
- `imu_node`; LSM9DS1 9-DoF over I2C; timer-driven (100 Hz default), separate `/imu` and `/mag` topics, accel/gyro/mag calibration via `lsm9ds1_cal.yaml` and `lsm9ds1_mag_cal.yaml`
- `lidar.launch.py`; wraps the sllidar_ros2 driver with the racecar's defaults (`/dev/ttyUSB0`, 115200 baud, "Sensitivity" mode by default -> 1080 points/rev at 0.33 deg resolution on an RPLIDAR A3-class device)
- `camera_forward.launch.py`; Logitech BRIO via gscam (MJPG 640x480 @ 30 fps -> `/camera/forward`)
- `camera_backward.launch.py`; Arducam B0578 via gscam (MJPG 640x480 @ 30 fps -> `/camera/backward`)
- Placeholder `sensor_msgs/CameraInfo` fields (`camera_matrix`, `distortion_coefficients`, `rectification_matrix`, `projection_matrix`, `distortion_model`, `image_width/height`) in each camera YAML; uncalibrated zeros for now, replace with `camera_calibration` output when ready
- gscam overlay build (`scripts/patch_gscam.sh`); clones ros-drivers/gscam, applies the appsink memory-leak fix (`max-buffers=1, drop=true`), builds as a colcon overlay that shadows the apt package
- `sllidar_ros2` brought in as a sibling package; cloned from Slamtec upstream by `setup_workspace.sh`

**One-command setup (`scripts/setup_all.sh`):**
- 6-phase orchestrator: `setup_ros2.sh` -> `setup_dev_tools.sh` -> `setup_user_env.sh` -> `setup_dotmatrix.sh` -> `patch_gscam.sh` -> `setup_workspace.sh`
- Adds the user to `dialout` / `i2c` / `spi` / `gpio` / `video` groups
- Installs ROS2 Jazzy + 18 ROS packages, the robotics dev apt set, GStreamer dev headers, Python hardware libs (smbus / serial / spidev), and `luma.led_matrix`
- Auto-sources ROS2 + workspace overlay in `~/.bashrc`
- Idempotent; re-runs are no-ops

**Shell aliases (installed by `setup_user_env.sh`):**
- `teleop`; `ros2 launch racecar_neo_ros2_driver teleop.launch.py`
- `racecar-source`; source the workspace overlay
- `racecar-build`; build the driver with `--symlink-install` and source the result
- `racecar-test`; run the full test suite with verbose results
- `racecar-clear-dmatrix`; quick MAX7219 sanity check (lights all pixels, then clears)

**Utility scripts:**
- `scripts/clear_dotmatrix.py`; single-shot MAX7219 sanity check using luma.led_matrix

**Test suite (`test/`):**
- `test_throttle.py`, `test_pwm.py`, `test_mux.py`, `test_imu.py`; unit tests against pure-math helpers extracted from the node classes
- `test_setup_scripts.py`; for each phase script: presence, `+x` bit, `bash -n` syntax, `set -e`, orchestrator references it; also catches stray `build/install/log` dirs inside the package source
- `test_hardware.py`; 9 classes covering Maestro, RPLIDAR, EasySMX, LSM9DS1, forward camera, Arducam, Coral EdgeTPU, MAX7219 dot matrix, Pi 5 RTC battery (`vcgencmd pmic_read_adc BATT_V` >= 3.0 V), and Python dependency imports
- ament_flake8 + ament_pep257 linters wired in; entire source tree compliant
- `setup.cfg` pytest config: custom `hardware` marker, filter for Python 3.12's `os.fork` deprecation warning emitted by flake8

### Changed

- Bumped `<version>` in `package.xml` and `setup.py` from 0.0.0 -> 0.0.2
- Refactored `throttle_node`, `pwm_node`, `mux_node` to expose module-level pure functions (`scale_speed`, `scale_steering`, `command_to_pwm`, `select_mode`) so they can be unit-tested without rclpy
- Refactored `imu_node` from v1's `while rclpy.ok():` busy loop to a class-based timer-driven node, with `twos_complement` and `apply_mag_calibration` extracted as helpers
- `setup_user_env.sh` now adds the user to `video` (for `vcgencmd` / `/dev/vcio`) in addition to `dialout`, `i2c`, `spi`, `gpio`
- `maestro.py` `setRange(chan, min, max)` -> `setRange(chan, min_target, max_target)` to stop shadowing Python builtins (A002)
- Imports across the package reordered to Google style (stdlib -> third-party, alphabetic within each); multi-line docstrings switched to second-line-summary format (D213)

## 0.0.1 - 2026-05-11

Initial driver scaffolding and the control pipeline (gamepad -> motor PWM). Sensor, ML, watchdog, and setup-automation layers are planned for later releases.

Design notes and migration from v1:

- **Normalized `[-1, 1]` command convention** on every intermediate topic. Autonomy code publishing to `/drive` should target this range; v1 expected `[-0.25, 0.25]`.
- **Single tuning surface for top speed.** `max_speed_forward / max_speed_backward / max_steering` in `throttle.yaml` are the only place the effective top speed is set. v1 spread this across three nodes with three duplicated constants.
- **Two-step servo calibration in `pwm.yaml`.** Per axis: (1) find `center_pwm` at command = 0, (2) raise `magnitude_pwm` at command = +1 until visible saturation. Replaces v1's six interdependent parameters per axis.
- **Mux is timer-driven** at 50 Hz, not event-driven on `/joy` callbacks. Keeps the Maestro continuously fed and gives the future watchdog an unambiguous "mux alive" signal.
- **Mux zeros on `/joy` disconnect and on upstream command staleness.** v1 had no such safety net.

### Added

- `ament_python` package skeleton (`package.xml`, `setup.py`, `setup.cfg`, resource marker)
- `gamepad_node`; reads configured axes from `/joy` and publishes a normalized command in `[-1, 1]` to `/gamepad_drive`
- `mux_node`; timer-driven (50 Hz) command arbitration on `/mux_out`:
  - LB held -> forwards `/gamepad_drive`
  - RB held -> forwards `/drive` (autonomy)
  - Neither / both -> publishes zero
  - 500 ms `/joy` disconnect timeout -> publishes zero
  - 500 ms upstream command staleness -> publishes zero
- `throttle_node`; single source of truth for per-direction speed and steering caps; clamps and rescales `/mux_out` -> `/motor`
- `pwm_node`; two-parameter servo calibration per axis (`center_pwm` + `magnitude_pwm`); maps `[-1, 1]` commands to Pololu Maestro pulses
- `maestro.py`; Pololu serial protocol library (verbatim port from v1)
- Per-node launch files (`gamepad.launch.py`, `mux.launch.py`, `throttle.launch.py`, `pwm.launch.py`) so the future watchdog can restart any one in isolation
- Top-level `teleop.launch.py` composing all four with `joy_node`
- Parameter YAMLs: `config/gamepad.yaml`, `mux.yaml`, `throttle.yaml`, `pwm.yaml`
- Project files: `README.md`, `LICENSE` (GPLv3), `.gitignore`, `.gitattributes`

[Unreleased]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.9.4...HEAD
[0.9.4]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.9.3...v0.9.4
[0.9.3]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.9.2...v0.9.3
[0.9.2]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.9.1...v0.9.2
[0.9.1]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.9.0...v0.9.1
[0.9.0]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.8.3...v0.9.0
[0.8.3]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.8.2...v0.8.3
[0.8.2]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.8.1...v0.8.2
[0.8.1]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.8.0...v0.8.1
[0.8.0]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.7.4...v0.8.0
[0.7.4]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.7.3...v0.7.4
[0.7.3]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.7.2...v0.7.3
[0.7.2]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.7.1...v0.7.2
[0.7.1]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.7.0...v0.7.1
[0.7.0]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.6.0...v0.7.0
[0.6.0]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.5.1...v0.6.0
[0.5.1]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.5.0...v0.5.1
[0.5.0]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.4.0...v0.5.0
[0.4.0]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.3.2...v0.4.0
[0.3.2]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.3.1...v0.3.2
[0.3.1]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.3.0...v0.3.1
[0.3.0]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/compare/v0.2.0...v0.3.0
[0.2.0]: https://github.com/MITRacecarNeo/racecar_neo_ros2_driver/releases/tag/v0.2.0
