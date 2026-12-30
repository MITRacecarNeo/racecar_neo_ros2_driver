# Modules Dashboard

A state machine builder for the RACECAR Neo, on port 8097. A program is a set of states. Each state runs one behavior, such as Wall Follow, and has transitions: conditions that end it and name the state that follows. The page draws the program as a graph, drives it and shows the state it is in.

## Contents

- [Service Control](#service-control)
- [Program Graph](#program-graph)
- [Parameters](#parameters)
- [Controls](#controls)
- [Switches and Map](#switches-and-map)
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

| To | Do this |
|---|---|
| add a state | drag its label onto the graph, or click it |
| add a transition | click **+ Transition** on the state |
| connect a transition | drag its orange dot onto a state |
| disconnect it | drag the dot onto an empty place |
| choose the first state | drag the dot of **Start** onto it |
| move a state | drag it |
| delete a state | select it and press Delete, or click **Delete** |
| move the graph | drag an empty place; scroll or pinch to zoom |
| take a change back | Ctrl+Z |

A filled dot is connected and a ring is not. A state's box shows only the settings that differ from the shipped defaults. The behaviors, the transitions and the rules of a run are in `docs/modules.md` in the driver.

The transitions of a state are checked from top to bottom, and the first one that is true wins.

## Parameters

Click a state to see its parameters. A new state starts with the settings saved on the behavior's own dashboard. Changes here stay in the program and do not change that dashboard.

- **Speed (%)** is a share of Max speed.
- Click a transition to see its settings. The list beside it chooses the state it goes to, and the arrow moves it up.
- **Program** of Instruction Follow lists the programs saved in the Instructions app. The state keeps a copy: after a change there, choose the program again.

During a run the parameters can be read and not changed.

## Controls

| Control | Does |
|---|---|
| Play | starts the program at Start, or goes on after a pause. The car drives while RB is held or the safety override is on |
| Pause | stops the car; Play goes on in the same state |
| Stop | ends the run |
| Reset | goes back to Start and clears the path and the switches |
| Max speed | scales the speed of every state. Starts at 0.25 |
| Safety stop distance (m) | in Settings: the car waits for anything closer in its path; 0 turns it off |

Play is gray while the program has a mistake. The message on the graph names it.

## Switches and Map

The running state has an orange outline and shows its time. The wire that led to it is thick. **Switches** lists the changes of state, newest first: the time in the run, the states and the transition.

**Map** draws the path from odometry, with a dot and a name where each state began. Drag to move it and scroll or pinch to zoom. **Center** shows everything again.

## Program Files

Files end in `.modules.json`. Save keeps a program in `programs/` under the data root, and Download saves it on the computer. Open reads either. A program that is not finished can be saved too.

## Stops

| Message | Cause |
|---|---|
| Paused. RB was released. | RB was let go and the safety override is off |
| Safety Stop | something is within the safety stop distance; the car goes on when the path is clear |
| The states switch back and forth very fast. | two transitions are true at the same time; the run goes on |
| No camera data. | no picture for 0.5 s in a state that uses the camera; the same for the lidar, detections and odometry |
| Another app is driving. | another app holds the car |
| No page was open. | the page was closed or lost its connection |

## Tests

`test/test_module_program.py`, `test/test_module_runner.py`, `test/test_modulekit.py` and `test/test_dashboard_modules.py` in the driver; no ROS graph needed.

## Safety

The RACECAR Neo mux gates /drive on the RB bumper and zeroes output when /joy or the active source goes stale. The lidar scans one height: it does not see objects below or above it.
