# Modules Programs

A Modules program is a set of states joined by transitions. Each state runs one
behavior, and each transition of a state names the condition that ends it and the
state that follows. Actions show, save or record something along the way.

## Contents

- [Modules Page](#modules-page)
- [Terminal Commands](#terminal-commands)
- [Behaviors](#behaviors)
- [Transitions](#transitions)
- [Actions](#actions)
- [Run Rules](#run-rules)
- [Waypoints and the Map](#waypoints-and-the-map)
- [File Format](#file-format)
- [Python Code](#python-code)
- [Code Layout](#code-layout)

## Modules Page

The Modules app (port 8097) builds, saves and drives these programs. Steps:
`scripts/dashboards/modules_dashboard/README.md`.

## Terminal Commands

```bash
python3 scripts/racecar_modules.py check "Stop and Go"   # look for mistakes
python3 scripts/racecar_modules.py run "Stop and Go"     # drive; Ctrl+C stops
```

The last argument is a `.modules.json` file or the name of a program in
`config/modules/`. The car moves while RB is held, or under the 8080 safety
override. Close any other app that drives before `run`.

## Behaviors

| `module` | Name | Settings | Sensors |
|---|---|---|---|
| `line_follow` | Line Follow | as on the Line Follow page | camera |
| `wall_follow` | Wall Follow | as on the Wall Follow page; `mode` 0 static, 1 dynamic | lidar |
| `marker_follow` | Marker Follow | as on the Marker Follow page | camera |
| `car_follow` | Car Follow | as on the Car Follow page | detections |
| `waypoint_follow` | Waypoint Follow | `points`: the waypoints | map pose, lidar |
| `instruction_follow` | Instructions | `program`: a drive program (`.blocks.json`) | none |
| `manual_drive` | Manual Drive | `forward`, `backward`, `left`, `right`: the control of each direction | controller |
| `stop` | Stop | none | none |
| `end` | End | none; ends the program | none |

A missing setting has the dashboard's shipped default. Each state has a `speed`, 0
to 100% of the program's `max_speed`.

Two behaviors come to an end by themselves and must say what follows. Instructions
needs the transition On Finish, Waypoint Follow needs On Finish and On Waypoint
Unreachable.

Manual Drive takes the car's speed and steering from the controller, for example to
get out of a place where the car is stuck. RB stays held, or the safety override on.
A control is `left_stick_up`, `_down`, `_left` or `_right`, the same with
`right_stick`, `left_trigger`, `right_trigger`, `A`, `B`, `X`, `Y`,
`left_stick_button` or `right_stick_button`. A stick or trigger moved halfway gives
half the speed, a button the whole. Each control has one use in a state.

## Transitions

| `when` | Name | True when |
|---|---|---|
| `finished` | On Finish | the drive program has no steps left, or the last waypoint is reached |
| `unreachable` | On Waypoint Unreachable | Nav2 gave up on a waypoint, or an object held the car for 15 s (Waypoint Follow only) |
| `marker` | On AR Marker Detect | a marker of the type and ID is at least `size` pixels large |
| `object` | On Object Detect | an object of the class is at least `size` pixels large |
| `line` | On Line Detect | a line of the color is in view |
| `lost` | On Line Loss, On AR Marker Loss or On Object Loss | it has been out of view for `seconds` |
| `safety_stop` | On Obstacle Detect | something is within `distance` in the direction of travel |
| `path_clear` | On Path Clear | nothing has been within `distance` for `seconds` |
| `time` | On Time Elapsed | the state has run for `seconds` |
| `distance` | On Distance Driven | the car has driven `meters` in the state, forward or back |
| `turn` | On Turn Angle | the car has turned `degrees` in the state |
| `button` | On Button Press | A, B, X or Y is pressed |
| `stuck` | On Car Stuck | the state wants to drive and the car has not moved for `seconds` |
| `waypoint` | On Waypoint Reached | the car is within `radius` of `x`, `y` on the map and, with a `heading`, within `tolerance` degrees of it |
| `unlocalized` | On Localization Loss | the car has not known its place on the map for `seconds` |
| `localized` | On Localization Found | the car knows its place on the map |

The transitions of a state are checked in order, and the first one that is true
wins. A state's transitions are checked from the pass after it starts.

On Distance Driven and On Car Stuck read the wheel encoder. Wheels that spin on the spot
count as driving.

## Actions

| `do` | Name | Settings | Does |
|---|---|---|---|
| `dot_matrix` | Dot Matrix | `text`, up to 80 characters | shows the text while the state runs; a long text scrolls |
| `led_strip` | LED Strip | `pattern` (`solid`, `blink`, `breathe`, `chase`, `rainbow`), `color` (`#rrggbb`), `rate` in Hz | plays the pattern while the state runs |
| `capture_image` | Capture Image | `picture` (`color`, `depth`, `lidar`), `when` (`enter`, `exit`) | saves one picture each time the state starts or ends |
| Record Data | (`record` of the program) | `preset`: a preset of Data Capture | records from Play to the end |

A state holds one Dot Matrix, one LED Strip and up to four Capture Image, Start holds
Record Data, and End holds none.

- The displays go back to the car's own content when the state or the run ends. The
  low-battery alert covers both displays, and the flash of the safety override covers
  the LED strip.
- Pictures go to a Camera Label dataset with the name of the program, `Modules` for one
  that is not saved. Every run adds to it. A depth picture is in color. A lidar
  picture is the scan from above: the car in the center, ahead is up, 10 m wide.
- A picture that cannot be saved is a warning. The run goes on.
- A recording that cannot start refuses Play. It pauses while the program is paused or
  RB is released. The bag keeps the times in `pauses.json`; Data Review and
  `racecar log analyze` leave them out of the topic rates.

## Run Rules

- The loop checks the transitions and sends the command 30 times a second.
- A released RB pauses the program. It goes on in the same state after Play (Enter
  in the terminal) and RB. The pause does not count in any time.
- `stop_distance` (0, off, by default) is the safety stop of the whole program: the gap
  from the front bumper, or the rear one in reverse, to the nearest object once the
  car stands. The car stops earlier the faster it drives. What stands beside the car
  does not count. The car waits and goes on when the path is clear. On Time
  Elapsed and On Car Stuck keep counting, and On Obstacle Detect is checked first.
- `distance` of On Obstacle Detect and On Path Clear is also measured from the bumper.
- After a change of state the last command stays until the new behavior has its
  first data. Line Follow also keeps its last command while no line is in view.
- A sensor that the state uses and that is silent for 0.5 s ends the run, the place on
  the map after 3 s. So does another app that drives.
- States that switch back and forth very fast are reported. The run goes on.

## Waypoints and the Map

A program with Waypoint Follow or On Waypoint Reached belongs to one map (`map`) and
starts only while that map is loaded. Waypoint Follow sends its points to the
navigator (`nav_server_node`), which drives them with Nav2.

- The speed of Nav2 follows from `max_speed` and the state's `speed`, 0.5 to 1 m/s.
- While the car is not localized it stands, and goes on once it is.
- A safety stop distance above 0 holds Nav2 for 1 s at a time, so that it can plan around the
  object or back away. After 15 s without 2 s of free driving the waypoint counts as
  out of reach.
- Another map or no map ends the run of a program that uses the map.
- Waypoints drive on the car only, not in the simulator.

## File Format

```json
{
  "format": "racecar-neo-modules",
  "version": 1,
  "max_speed": 0.25,
  "stop_distance": 0,
  "start": "s1",
  "record": {"preset": "state"},
  "states": [
    {
      "id": "s1",
      "name": "Follow Walls",
      "module": "wall_follow",
      "speed": 100,
      "settings": {"kp": 0.5},
      "transitions": [{"when": "distance", "settings": {"meters": 1.5}, "to": "s2"}],
      "actions": [{"do": "dot_matrix", "settings": {"text": "Walls"}}]
    },
    {"id": "s2", "module": "end"}
  ]
}
```

A waypoint is `{"x": 2.0, "y": 1.0, "heading": 90, "radius": 0.25}`: meters on the map,
degrees or `null` for any heading, and the distance that counts as reached. A program
with places on a map names it in `map`.

A program has up to 50 states. Every transition needs a `to`. The page also stores
`at` in a state and `start_at` in the program: places on its graph.

## Python Code

The page's Code button writes the program for the student library, with the
functions of its `racecar_modules` module. Each state is one branch:

```python
    if state == "Blue Line":
        modules.line_follow(speed=0.6, h_low=95, h_high=125, s_low=100, v_low=80)
        if modules.marker_seen(marker_id=7, size=90, marker_type="5x5"):
            state = "Wait"
        elif modules.line_lost(2):
            state = "Hallway"
```

- A setting is written when it differs from the function's default. The type of a
  marker is always written: the car's markers are 5x5, the simulator's 6x6.
- Sizes are in pixels, and a speed is a share of `rc.drive.set_max_speed()`.
- `modules.set_map("lab")` names the map of the waypoints. A waypoint is
  `[x, y, heading, radius]`; what is left out has its default.
- A state that goes back to itself calls `modules.restart()`. Its name stays the
  same, so its times and distances would go on otherwise.
- A second state with the same name gets a number.
- `modules.show_text()`, `led_pattern()`, `capture_image()` and `record()` are the
  actions. The displays also work in the simulator. Pictures and recordings need the
  car; the simulator prints one warning.
- The library has a copy of `behaviors.py`, so both drive alike. A test compares
  the two files and the course driven.

Differences from a run on the page:

| Case | Page | Python |
|---|---|---|
| RB released | pauses; Play goes on | the mux holds the car; the program goes on |
| a sensor goes silent | ends the run | not noticed; the last data stays in use |
| the page is closed | ends the run | no page needed |
| a state that goes back to itself | keeps the last command until it has data | stands until it has data |
| RB released for 15 s in Waypoint Follow | pauses | Nav2 gives up: On Waypoint Unreachable |
| another map is loaded | ends the run | the car stands in Waypoint Follow |

## Code Layout

```
.modules.json ─▶ module_program.checked ─▶ ModuleRunner ─▶ ModuleNode ─▶ /drive ─▶ mux_node
                                              ▲    ▲
                         behaviors.py ────────┘    └── camera, lidar, detections, odometry, controller
```

| File | Content |
|---|---|
| `racecar_neo_ros2_driver/module_program.py` | behaviors, transitions, their settings and limits; the file check |
| `racecar_neo_ros2_driver/module_runner.py` | the state machine; no ROS |
| `racecar_neo_ros2_driver/module_code.py` | the program as Python |
| `racecar_neo_ros2_driver/captures.py`, `picture_sets.py` | the pictures of Capture Image; the datasets, shared with Camera Label |
| `racecar_neo_ros2_driver/program_actions.py` | pictures and recordings for a Python program |
| `scripts/module_recording.py` | the recording of a run and its pauses |
| `racecar_neo_ros2_driver/nav_drive.py` | the waypoints of a state, through the navigator |
| `scripts/modulekit.py` | the ROS node: topics in, `/drive` out, drive lease |
| `scripts/mapkit.py` | the loaded map on the page: picture, load, pose, missions |
| `scripts/dashboards/modules_dashboard/` | the Modules page and its server |
| `scripts/moduleview.py` | the camera, mask and lidar views of a state |
| `scripts/viewkit.py` | the drawing on camera pictures, shared with the follow dashboards |
| `scripts/web/state_graph.js` | the graph |
| `scripts/web/step_queue.js`, `scripts/web/code_view.js` | the step list and the Code view, shared with Instructions |
| `scripts/racecar_modules.py` | the terminal commands |
