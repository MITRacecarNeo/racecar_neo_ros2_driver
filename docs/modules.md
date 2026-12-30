# Modules Programs

A Modules program is a set of states joined by transitions. Each state runs one
behavior, and each transition of a state names the condition that ends it and the
state that follows.

## Contents

- [Modules Page](#modules-page)
- [Terminal Commands](#terminal-commands)
- [Behaviors](#behaviors)
- [Transitions](#transitions)
- [Run Rules](#run-rules)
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
| `instruction_follow` | Instruction Follow | `program`: a drive program (`.blocks.json`) | none |
| `stop` | Stop | none | none |
| `end` | End | none; ends the program | none |

A missing setting has the dashboard's shipped default. Each state has a `speed`, 0
to 100% of the program's `max_speed`.

## Transitions

| `when` | Name | True when |
|---|---|---|
| `finished` | Finished | the drive program has no steps left (Instruction Follow only) |
| `marker` | Marker Switch | a marker of the type and ID is at least `size` pixels large |
| `object` | Object Switch | an object of the class is at least `size` pixels large |
| `line` | Line Found | a line of the color is in view |
| `lost` | Loss of Line, Marker or Object | it has been out of view for `seconds` |
| `safety_stop` | Safety Stop Switch | something is within `distance` in the direction of travel |
| `path_clear` | Path Clear | nothing has been within `distance` for `seconds` |
| `time` | Time | the state has run for `seconds` |
| `distance` | Distance Driven | the car has driven `meters` in the state, forward or back |
| `turn` | Turn Angle | the car has turned `degrees` in the state |
| `button` | Controller Button | A, B, X or Y is pressed |
| `stuck` | Car Stuck | the state wants to drive and the car has not moved for `seconds` |

The transitions of a state are checked in order, and the first one that is true
wins. A state's transitions are checked from the pass after it starts.

## Run Rules

- The loop checks the transitions and sends the command 30 times a second.
- A released RB pauses the program. It goes on in the same state after Play (Enter
  in the terminal) and RB. The pause does not count in any time.
- `stop_distance` (0.5 m; 0 is off) is the safety stop of the whole program. The car
  waits and goes on when the path is clear. Time and Car Stuck keep counting, and a
  Safety Stop Switch is checked first.
- After a change of state the last command stays until the new behavior has its
  first data. Line Follow also keeps its last command while no line is in view.
- A sensor that the state uses and that is silent for 0.5 s ends the run. So does
  another app that drives.
- States that switch back and forth very fast are reported. The run goes on.

## File Format

```json
{
  "format": "racecar-neo-modules",
  "version": 1,
  "max_speed": 0.25,
  "stop_distance": 0.5,
  "start": "s1",
  "states": [
    {
      "id": "s1",
      "name": "Follow Walls",
      "module": "wall_follow",
      "speed": 100,
      "settings": {"kp": 0.5},
      "transitions": [{"when": "distance", "settings": {"meters": 1.5}, "to": "s2"}]
    },
    {"id": "s2", "module": "end"}
  ]
}
```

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
- A state that goes back to itself calls `modules.restart()`. Its name stays the
  same, so its times and distances would go on otherwise.
- A second state with the same name gets a number.
- The library has a copy of `behaviors.py`, so both drive alike. A test compares
  the two files and the course driven.

Differences from a run on the page:

| Case | Page | Python |
|---|---|---|
| RB released | pauses; Play goes on | the mux holds the car; the program goes on |
| a sensor goes silent | ends the run | not noticed; the last data stays in use |
| the page is closed | ends the run | no page needed |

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
| `scripts/modulekit.py` | the ROS node: topics in, `/drive` out, drive lease |
| `scripts/dashboards/modules_dashboard/` | the Modules page and its server |
| `scripts/moduleview.py` | the camera, mask and lidar views of a state |
| `scripts/viewkit.py` | the drawing on camera pictures, shared with the follow dashboards |
| `scripts/web/state_graph.js` | the graph |
| `scripts/web/step_queue.js`, `scripts/web/code_view.js` | the step list and the Code view, shared with Instructions |
| `scripts/racecar_modules.py` | the terminal commands |
