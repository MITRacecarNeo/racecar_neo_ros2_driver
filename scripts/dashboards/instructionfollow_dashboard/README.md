# Instructions Dashboard

Drive programs as a service for the RACECAR Neo, on port 8095. A program is a list of drive steps, each a time, a speed and an angle. The page draws the path an ideal car would drive and the path the car drove.

## Contents

- [Service Control](#service-control)
- [Program](#program)
- [Code](#code)
- [Controls](#controls)
- [Map](#map)
- [Robot](#robot)
- [Program Files](#program-files)
- [Stops](#stops)
- [Sources of Deviation](#sources-of-deviation)
- [Parameters](#parameters)
- [Tests](#tests)
- [Safety](#safety)
- [Credits](#credits)

## Service Control

Installed with the driver (`racecar setup dashboards`), stopped and disabled.
Dashboard: `http://<car-ip>:8095`.

| Command | Does |
|---|---|
| `racecar service start instructionfollow` | start now; stops any other app that drives |
| `racecar service stop instructionfollow` | stop |
| `racecar service enable instructionfollow` | start at every boot |
| `racecar service logs instructionfollow` | follow the log |

Saved settings go to `dashboards/instructionfollow.yaml` in the car profile
(`~/.config/racecar`); the shipped `instructionfollow.yaml` keeps the defaults. Internals: `docs/dashboards.md` in the driver.

## Program

Drag a label from the column beside the workspace. Over the workspace it becomes the full block. Blocks join like puzzle pieces. Click a label to add its block to the end of the program. Click a value to change it; a touch screen opens a dialog. Drag a block to the trash can or back to the column to delete it.

| Label | Block | Does |
|---|---|---|
| none | when Play is pressed | the start; the blocks under it run in order |
| Instructions | add drive step: time, speed, angle | drives for `time` seconds. Speed -1 (backward) to 1, angle -1 (left) to 1 (right) |
| Repeat | repeat | runs the blocks inside it a number of times |
| Define | define | a function: a name for the blocks under it |
| the function's name | run | runs that function |

Blocks joined to neither the start nor a function are gray and do not run. A function can run other functions, but not itself. A program has at most 500 steps after repeats and functions are written out.

## Code

**Code** shows the program in Python, as modblocks converts its file. On the car or in the simulator, the A button starts it. `add_step` fills the queue and `follow_steps` drives the first step in it until its time is over.

## Controls

| Control | Does |
|---|---|
| Play | starts the program, or goes on after a pause. The car drives while RB is held or the safety override is on |
| Pause | stops the car; Play runs the rest of the step |
| Stop | ends the run |
| Reset | clears the real paths and fills the drive queue again |
| Max speed | scales the speed of every step, as `rc.drive.set_max_speed` does. Starts at 0.25 |

The m/s values beside Max speed are the range of the wheel speed setpoint. The motor controller does not drive slower than about 0.5 m/s, so at a low max speed every step has nearly the same speed.

## Map

- Dotted line: the ideal path. The ideal car reaches each speed and angle at once and never slips.
- Orange line: the real path, from odometry, starting at the car's pose when Play was pressed.
- Gray lines: up to three past runs of the same program.
- Dots: the end of each step.

Drag to move the map and scroll or pinch to zoom. With the map selected by Tab, the arrow keys move it and + and - zoom. **Center** shows everything again. **New** and **Open** clear the real paths.

After a finished run the map shows the deviation in blue. The white car is where the ideal car ends and the orange one is where the real car ends. The line between them has the distance. The arc in front of the orange car is the angle between the two headings. Thin lines join the ideal and the real end of each step.

## Robot

The robot's drive queue: the steps still to run, with functions and repeats written out. Each step is a chevron that points to the next. It shows the step's number, then the time remaining in orange. A step from a function also has the function's name, in that function's color. Its arrow points where the car goes: up is forward, down is backward, and the tilt is the angle. The longer the arrow, the higher the speed. Hover over a step for the numbers. Finished steps leave.

## Program Files

Files are modblocks programs (`.blocks.json`, format version 1), so a program made here opens in modblocks and runs there as Python. Save keeps a program in `programs/` under the data root. Download saves it on the computer; while **Code** shows, it saves the Python (`.py`) instead. Open reads either.

A file with blocks this page does not have is refused.

## Stops

| Message | Cause |
|---|---|
| Paused. RB was released. | RB was let go and the safety override is off |
| Safety stop. Too close to an object. | the lidar sees something within `stop_distance` in the direction the car drives |
| No lidar data | no scan for 0.5 s while `stop_distance` is set |
| No odometry data | no odometry for 0.5 s |
| Another app is driving | another app holds the car |
| No page was open | the page was closed or lost its connection |

## Sources of Deviation

The program runs on time alone: nothing corrects the car. The real path differs from the ideal one because of:

- acceleration and braking, a larger part of a short step than of a long one
- the time the steering servo takes to turn the wheels
- steering that is not exactly centered
- tires that slip, and the floor
- battery voltage

Odometry (`/odom/integrated`) comes from the wheel encoder and the IMU. It misses wheel slip, so the orange line can be wrong too. Measure the end point with a tape to see by how much.

## Parameters

| Key | Notes |
|---|---|
| max_speed | the max speed the page starts with |
| stop_distance | safety stop distance, in meters ahead of or behind the car; 0 turns the safety stop off |

## Tests

`test/test_step_program.py`, `test/test_step_runner.py` and `test/test_dashboard_instructionfollow.py` in the driver; no ROS graph needed.

## Safety

The RACECAR Neo mux gates /drive on the RB bumper and zeroes output when /joy or the active source goes stale. The lidar scans one height: it does not see objects below or above it.

## Credits

The blocks and the file format follow RACECAR Neo modblocks. The block editor uses Blockly (Apache License 2.0), in `scripts/web/vendor/blockly/` with its license.
