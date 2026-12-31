# Modules Dashboard

A state machine builder for the RACECAR Neo, on port 8097. A program is a set of states. Each state runs one behavior, such as Wall Follow, and has transitions: conditions that end it and name the state that follows. The page draws the program as a graph, drives it and shows the state it is in.

## Contents

- [Service Control](#service-control)
- [Program Graph](#program-graph)
- [Actions](#actions)
- [Parameters](#parameters)
- [Controls](#controls)
- [Display](#display)
- [Map](#map)
- [Python Code](#python-code)
- [Program Files](#program-files)
- [Stops](#stops)
- [Tests](#tests)
- [Safety](#safety)

## Service Control

Installed with the driver (`racecar setup dashboards`), stopped and disabled.
Dashboard: `http://<car-ip>:8097`.

| Command | Does |
|---|---|
| `racecar service start modules` | start now; stops any other app that drives |
| `racecar service stop modules` | stop |
| `racecar service enable modules` | start at every boot |
| `racecar service logs modules` | follow the log |

## Program Graph

The list left of the graph has four groups: **Teleop**, **Auto**, **Actions** and **Terminal**.

| To | Do this |
|---|---|
| add a state | drag its label onto the graph, or click it |
| add a transition | click **+ Transition** on the state |
| add an action | drag its label onto a state, or select the state and click the label. See [Actions](#actions) |
| connect a transition | drag its orange dot onto a state |
| see or change a transition | click its wire |
| reroute it | drag the wire onto another state |
| disconnect it | drag the wire onto an empty place |
| delete it | click its wire, then the trash can on the wire. On Finish and On Waypoint Unreachable are only disconnected |
| choose the first state | drag the dot of **Start** onto it |
| move a state | drag it |
| delete a state | drag it onto the trash can, or select it and press Delete |
| move the graph | drag an empty place; scroll or pinch to zoom |
| duplicate a state | select it, then click **Duplicate** or press Ctrl+D |
| cut or copy a state | select it, then click **Cut** or press Ctrl+X; Ctrl+C copies |
| paste it | click **Paste** or press Ctrl+V, in another program too |
| take a change back | click **Undo** or press Ctrl+Z |

A copy keeps the settings and the transitions. Its wires to other states are not connected.

A filled dot is connected and a ring is not. A state's box shows only the settings that differ from the shipped defaults. The behaviors, the transitions and the rules of a run are in `docs/modules.md` in the driver.

The transitions of a state are checked from top to bottom, and the first one that is true wins.

## Actions

| Action | Goes on | Settings |
|---|---|---|
| Capture Image | any state but Start and End, up to four | **Picture**: Color, Depth or Lidar. **When**: On Enter or On Exit |
| Dot Matrix | any state but Start and End | **Text**, up to 80 characters |
| LED Strip | any state but Start and End | **Pattern**, **Color** and **Speed (Hz)** |
| Record Data | Start | **Preset** of Data Capture |

Actions are the blue rows of a state's box. Drag one onto another state to move it, or onto the trash can to delete it. Click a row to see its settings.

Pictures are saved in a Camera Label dataset with the name of the program. The recording is in Data Review with the name of the program. It pauses while RB is released.

## Parameters

Click a state to see its parameters. A new state starts with the settings saved on the behavior's own dashboard. Changes here stay in the program and do not change that dashboard.

- **Speed (%)** is a share of Max speed.
- Click a transition to see its settings. The list beside it chooses the state it goes to, and the arrow moves it up.
- **Waypoints** of Waypoint Follow and the place of On Waypoint Reached are set on the map. See [Map](#map).
- **Program** of Instructions lists the programs saved in the Instructions app. The state keeps a copy: after a change there, choose **-** and then the program again.
- **Forward**, **Backward**, **Left** and **Right** of Manual Drive choose the stick, trigger or button for each direction. RB stays held while you drive.

During a run the parameters can be read and not changed.

## Controls

| Control | Does |
|---|---|
| Play | starts the program at Start, or goes on after a pause. The car drives while RB is held or the safety override is on |
| Pause | stops the car; Play goes on in the same state |
| Stop | ends the run |
| Reset | goes back to Start and clears the path and the switches |
| Max speed | scales the speed of every state. Starts at 0.25 |
| Safety stop distance (m) | in Settings: the gap the car leaves between its bumper and anything in its path; 0 turns it off. Starts at 0 |

Play is gray while the program has a mistake. The line at the upper right of the graph names it, and a click on the line selects the state.

## Display

The running state has an orange outline and shows its time. The wire that led to it is thick. At each change of state a gold line on the display names the transition and the new state for 1.5 s.

The list above the display chooses what it shows:

| View | Shows |
|---|---|
| Follow state | the view that fits the running state: the camera for Line Follow, Marker Follow and Car Follow, the lidar for Wall Follow, the steps for Instructions, and what its transitions watch for Stop |
| Camera | the picture with the line, marker or object the state looks for, and its size in pixels |
| Mask | the pixels inside the line's HSV thresholds, white |
| Lidar | the scan, with the distance of On Path Clear and On Obstacle Detect as a gold box |
| Steps | the steps of Instructions still to run |
| Switches | the changes of state, newest first: the time in the run, the states and the transition |

Without a run the display shows the state you clicked, with its present settings. Use it to set an HSV threshold or a size before you drive.

## Map

**Map** draws the driven path, with a dot and a name where each state began. Without a map the path comes from odometry and starts at the car. Drag to move the map and scroll or pinch to zoom. **Center** shows everything again.

| To | Do this |
|---|---|
| load a map | choose it in the list above the map. A map loaded in the Mapper or the Planner is already chosen |
| tell the car where it is | click **Set pose**, press on the car's place, drag toward the way it faces, and confirm |
| add waypoints | select a Waypoint Follow state, click **+ Waypoint**, then tap the map once for each. Drag instead of tapping to set a heading. Press Escape or click **+ Waypoint** again to finish |
| load a mission | click **Load mission** and choose a mission saved in the Planner on this map |
| move a waypoint | drag it |
| change or delete one | click it on the map or in the list |
| place On Waypoint Reached | add the transition, or click **Place on map**, then tap the map |

A state or transition that needs a map asks for one when you add it, and one that needs object detections asks to turn them on. The waypoints belong to the map they were set on, and Play stays gray until that map is loaded.

Orange waypoints are still to come and green ones are reached. A dashed circle is the place of On Waypoint Reached. The red dots are the lidar scan: on the walls of the map when the car is localized. **Localized** or **Not localized** stands on the map, and the car is gray while it is not localized.

## Python Code

**Code** shows the program in Python for the student library, and **Download** then saves the `.py` file. Copy it to the car, close the Modules app and run it like any other program. It drives the same states with the functions of `racecar_modules`, and needs a student library that has that module.

- Settings that equal the function's defaults are left out. A marker's type is always written.
- The Python program does not pause when RB is released, and it does not notice a lost sensor.

## Program Files

Files end in `.modules.json`. Save keeps a program in `programs/` under the data root, and Download saves it on the computer. Open reads either. A program that is not finished can be saved too.

## Stops

| Message | Cause |
|---|---|
| Paused. RB was released. | RB was let go and the safety override is off |
| Safety Stop | something is within the safety stop distance; the car goes on when the path is clear |
| The states switch back and forth very fast. | two transitions are true at the same time; the run goes on |
| No camera data. | no picture for 0.5 s in a state that uses the camera; the same for the lidar, detections and odometry |
| Image not saved. | a picture failed, for the reason that follows; the run goes on |
| Record Data: | the recording cannot start, for the reason that follows; Play is refused |
| The recording stopped. | the storage is full or the recorder ended; the run goes on |
| Another app is driving. | another app holds the car |
| Navigation is starting. | the map was loaded a moment ago; the car drives when Nav2 is ready |
| Wait until the car is localized. | the car does not know its place on the map; drive it a little or click **Set pose** |
| No map is loaded. / Another map was loaded. | the map of the program went away during the run |
| No page was open. | the page was closed or lost its connection |

## Tests

`test/test_module_program.py`, `test/test_module_runner.py`, `test/test_module_code.py`, `test/test_modulekit.py`, `test/test_captures.py`, `test/test_program_actions.py`, `test/test_nav_drive.py`, `test/test_lidar_path.py`, `test/test_moduleview.py` and `test/test_dashboard_modules.py` in the driver; no ROS graph needed.

## Safety

The RACECAR Neo mux gates /drive on the RB bumper and zeroes output when /joy or the active source goes stale. The lidar scans one height: it does not see objects below or above it.
