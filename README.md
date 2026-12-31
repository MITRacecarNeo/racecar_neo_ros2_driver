# RACECAR Neo ROS 2 Driver

ROS 2 driver for the **MIT RACECAR Neo V2**, a 1:14-scale autonomous racing
robot with a camera, a lidar and a Raspberry Pi 5. Drive it, program it and
teach it to navigate from any browser on the same network.

![The RACECAR Neo V2 home page with its apps in four groups, beside a 3D model of the car](docs/img/overview.webp)

## Contents

- [Hardware](#hardware)
- [Installation](#installation)
- [Apps](#apps)
  - [Core](#core)
  - [Tools](#tools)
  - [Dashboards](#dashboards)
  - [Autonomy](#autonomy)
  - [App Pictures](#app-pictures)
- [Command Line](#command-line)
- [Documentation](#documentation)
- [Changelog](#changelog)
- [License](#license)

## Hardware

![The car's three decks, apart, with a label on each part](docs/img/hardware.webp)

## Installation

![Five steps: Install Ubuntu, Install Driver, Fit Hardware, Set Up Car, Open Apps](docs/img/quickstart.webp)

1. **Install Ubuntu.** Write Ubuntu Desktop 24.04 LTS (64-bit) to the SD card
   with Raspberry Pi Imager. Set the username to `racecar`.
2. **Install Driver.** Log in to the car and upgrade Ubuntu. Reboot. Then clone
   this repository and run its setup:

   ```sh
   mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
   git clone https://github.com/MITRacecarNeo/racecar_neo_ros2_driver.git
   bash racecar_neo_ros2_driver/scripts/setup_all.sh
   ```

3. **Fit Hardware.** Shut down the car. Connect the parts and turn it on.
4. **Set Up Car.** Open `http://<address>/profile/setup` and follow the 13
   guided steps.
5. **Open Apps.** Open `http://<address>/` in any browser on the same network.

The setup takes about 18 minutes, or about 30 minutes with the Ubuntu upgrade.

**[Full installation manual](docs/handbook/installation.md)**: every step, with
what you should see and what to do when a step fails. For a car that already
runs an older version, see [Upgrade](docs/handbook/upgrade.md).

## Apps

### Core

![Core apps: set up, connect, and program the car](docs/img/apps-core.webp)

| App | What it does |
|---|---|
| Car Profile | Shows the car in 3D with live sensor views. Runs the setup, calibration and health checks. |
| JupyterLab | Edits and runs notebooks and Python programs with the student library. |
| Files | Browses the car's code, notebooks, data and maps, and downloads them. |
| Connections | Joins WiFi networks, sets the access point password and lists connected devices. |
| Safety Override | Lets apps and programs drive with no controller in hand. |
| Shut Down | Stops everything safely and powers the car off. |

### Tools

![Tools: work on the car, collect, and analyze data](docs/img/apps-tools.webp)

| App | What it does |
|---|---|
| Terminal | Opens up to 8 command lines on the car in one page. |
| Browser | Runs Firefox on the car, for WiFi networks with a login page. |
| Camera Label | Captures camera pictures and labels them to train a detection model. |
| Data Capture | Records the topics you choose. |
| Data Review | Replays recordings on a map, a timeline, plots and sensor views. Trims, splits and exports them. |
| Sim Link | Connects a simulator to the car's sensors, maps and recordings. |

### Dashboards

![Dashboards: practice autonomy with easy-to-use utilities](docs/img/apps-dashboards.webp)

| App | What it does |
|---|---|
| Web Teleop | Drives the car from the browser, with camera and lidar views. |
| Instructions | Drives a list of steps built with blocks, and draws the real path over the planned one. |
| Line Follow | Follows a colored line with the camera. |
| Wall Follow | Follows walls with the lidar. |
| Marker Follow | Follows an AR marker with the camera. |
| Car Follow | Follows a car or another object with a detection model on the Coral Edge TPU. |

### Autonomy

![Autonomy: advanced systems and capabilities for navigation](docs/img/apps-autonomy.webp)

| App | What it does |
|---|---|
| Mapper | Builds a map with the lidar, and finds the car on a saved one. |
| Planner | Drives the car to a point on a map, or through a mission of waypoints. |
| Modules | Joins line, wall, marker, object and waypoint following into one program, drawn as a graph. |

### App Pictures

**Car Profile**

![Car Profile with the 3D car and its list of parts](docs/img/app-profile.webp)

**Terminal**

![Terminal with three command lines: car status, calibration values and ROS topics](docs/img/app-terminal.webp)

**Data Review**

![Data Review with five plots of a recording: yaw rate, battery, tilt, vibration, and power and energy](docs/img/app-review.webp)

**Instructions**

![Instructions with a program of blocks and its planned path](docs/img/app-instructions.webp)

**Planner**

![Planner with waypoints and the planned path on a map](docs/img/app-planner.webp)

**Modules**

![Modules with a program drawn as a graph of states and transitions](docs/img/app-modules.webp)

## Command Line

`racecar` runs every common task from a terminal on the car. `racecar help`
lists all options.

| Command | What it does |
|---|---|
| **Setup** | |
| `racecar setup car` | Runs the 13 guided setup steps |
| `racecar setup all` | Runs the driver setup again, all 14 phases |
| `racecar calibrate` | Calibrates the sensors, odometry and steering |
| `racecar profile` | Shows, exports and imports this car's settings |
| `racecar library` | Installs and selects the student library |
| **Checks** | |
| `racecar status` | Checks every device, sensor, service and network once |
| `racecar check` | Checks the car standing still. `racecar check drive` adds a short drive. |
| `racecar health` | Tests the power, the Teensy link and the data drive, and saves a report |
| **Driving** | |
| `racecar teleop` | Starts the full driver in the terminal |
| `racecar map` | Builds, saves and loads maps |
| `racecar nav` | Drives to a point on the map, or runs a saved mission |
| **Data** | |
| `racecar log` | Records, trims, splits and exports data |
| `racecar data` | Shows where recordings and maps go, and the free space |
| `racecar disk` | Sets up and checks the NVMe data drive |
| `racecar simlink` | Turns the simulator connection on and off |
| **Network and Services** | |
| `racecar wifi` | Joins and lists WiFi networks |
| `racecar eth` | Sets a static or DHCP address on the Ethernet port |
| `racecar desktop` | Turns the Ubuntu desktop on and off |
| `racecar service` | Starts, stops and shows the car's services and their logs |
| `racecar cleanup` | Finds leftover processes, and stops them with `--force` |
| **Development** | |
| `racecar build` | Builds the package |
| `racecar test` | Runs the test suite |
| `racecar lint` | Runs ruff, black and mypy |
| `racecar launch` | Launches one part of the driver |
| `racecar udev` | Installs the device rules again |
| `racecar handbook build` | Writes the handbook as web pages |

## Documentation

| Document | Covers |
|---|---|
| [Handbook](docs/handbook/index.md) | Installation, health checks, calibration and upgrades, step by step |
| [Apps](docs/apps.md) | The home page and every app, recordings and the car's data |
| [Navigation](docs/navigation.md) | Maps, the Mapper, Nav2 and the Planner |
| [Modules](docs/modules.md) | The program format of the Modules app |
| [Networking](docs/networking.md) | Access point, Ethernet and WiFi |
| [Advanced Settings](docs/advanced-settings.md) | Defaults you can change, the battery guard, calibration and setup internals |
| [Troubleshooting](docs/troubleshooting.md) | Known problems and their fixes |
| [Architecture](docs/architecture.md) | Nodes, topics, services and how they connect |
| [Dashboard Internals](docs/dashboards.md) | How the dashboards work, and how to add an app |
| [Changelog](docs/changelog.md) | Every change, by version |

## Changelog

- **0.9.4** (not released): Modules, Instructions, Marker Follow and Car Follow,
  detection models on the Coral Edge TPU, Data Capture and Data Review, Sim Link
  for the simulator, live part views in Car Profile, and stock calibration
  values.
- **0.9.3** (2026-11-27): navigation with Nav2 and the Planner, one driver at a
  time, the Car Profile app with guided setup and calibration, and the
  Connections, Files, Terminal and Browser apps. The apps answer only to the
  car's own addresses, so upgrade every car on 0.9.2.

[Full changelog](docs/changelog.md)

## License

GPLv3; see [LICENSE](LICENSE).
