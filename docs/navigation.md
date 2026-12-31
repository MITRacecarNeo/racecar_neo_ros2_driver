# Navigation

Maps, localization, and driving to a point on a map.

## Contents

- [Maps](#maps)
- [Mapper](#mapper)
- [Navigation with Nav2](#navigation-with-nav2)
- [Planner](#planner)

## Maps

`racecar map` builds a 2D map of a room or hallway from the lidar and saves it
under `maps/NAME/` in the [data root](apps.md#car-data). A saved map can be loaded later, and the car then
reports its position on it. Teleop must be running (`racecar service start
teleop`). You drive the car with the controller as usual. While mapping, the
speed is held at the firmware minimum of 0.5 m/s.
The same steps run from a phone or laptop in the [map viewer](#mapper).

```sh
racecar map start room_1                    # begin mapping
racecar map start room_1 --record           # and record the run; the recording ends with it
racecar map status                          # mode, map, localized, pose
racecar map save                            # returns when the files are written
racecar map stop
racecar map resume                          # start the last run again
racecar map list                            # maps; unsaved ones marked
racecar map info room_1                     # size, dates, poses
racecar map load room_1                     # localize; starts from the last pose on it
racecar map load room_1 --pose -1.5,2,1.57  # or from a pose: x, y in meters, heading in radians
racecar map load room_1 --global            # or search the whole map while driving
racecar map start room_2 --from room_1      # extend room_1 into a new map
racecar map recover room_1                  # keep the autosave of a run stopped without save
racecar map foxglove on                     # foxglove_bridge on port 8765 from the next start
```

To build a map:

1. Clear chairs, bags, and cables at about 20 cm above the floor (the lidar's
   height) out of the space, if you want clean walls.
2. Place the car where the map should begin.
3. Run `racecar map start NAME`. A name uses letters, digits, `-` and `_`.
4. Drive slowly through the space with wide, gentle turns. Sharp turns blur
   the walls.
5. Drive each area once or twice, not back and forth many times.
6. Drive back to where you started.
7. Run `racecar map save`.
8. Run `racecar map stop`.

The map is also autosaved every 60 s and on stop. A run stopped without
`save` is marked `unsaved` in `racecar map list`. `racecar map recover NAME`
keeps it.

To localize on a saved map:

1. Run `racecar map load NAME`.
2. Check that `racecar map status` reports `localized  true`.
3. If it reports `false`, drive a short distance and check again.

`localized` needs both a small pose spread from the localizer and the live
scan to fit the map (`scan_fit`, the share of lidar points within 0.1 m of a
wall). A car picked up and set down elsewhere reports `false` within a few
seconds; give its pose with `--pose`, or use `--global` and drive.
[docs/troubleshooting.md](troubleshooting.md), "Localization state",
lists the causes of `false`.

Without `--pose` or `--global`, `load` starts from the car's last pose on that
map. A map that was never loaded starts from where mapping began. If the car
has moved since, give its pose with `--pose`, or use `--global` and drive
until `localized` turns true.

To extend a map, load it, drive to the edge of the mapped area, and run
`racecar map start NEW --from NAME`. `racecar map start NAME --from NAME`
extends it in place. A start on an existing name needs `--force`, which moves
the old folder to `maps/replaced/`. A save that replaces a map's files
moves the old ones to `NAME/previous/`. The tools never delete anything
under `maps/`.

Each map folder holds `NAME.pgm` (the image) and `NAME.yaml` for viewing and
AMCL, `NAME.posegraph` and `NAME.data` for slam_toolbox, and `meta.yaml`
(date, driver version, frame offsets, start pose). `RACECAR_MAP_ROOT`
overrides the folder. `scripts/setup_jupyter.sh` links `~/jupyter_ws/data` to
the data root and `~/jupyter_ws/maps` to its `maps/`, so JupyterLab shows
them.

## Mapper

`racecar-mapview.service` serves a map page on port 8084 from boot,
independent of teleop: `http://<robot>:8084` on a phone or laptop on the
car's network. It shows the live map with the car's pose and path, the
lidar scan, mode, localized, scan fit, and a warning when the Pi is
throttled or hot. Its buttons run the same `racecar map` commands, and the
page shows their output:

| Button | Does |
|---|---|
| Run checks | `racecar check` (the parked checks, about 5 seconds, car still); the rows show in a panel with their repairs |
| Start mapping | `racecar map start NAME`; grayed until the checks pass |
| Save, Stop | `racecar map save`, `racecar map stop` |
| Maps | Lists the saved maps with thumbnails; Load, Extend, and Keep (on an unsaved map) |
| Extend | Shows the saved map; drag from the car's position toward the way it faces, then `racecar map start NEW --from NAME --pose ...` |
| Set pose | Drag on the map from where the car is toward the way it faces |
| Find me | Searches the whole map (AMCL only); drive slowly until `localized` |
| Clear trail | Clears the car's path on every open map page |

Start mapping and Extend stay grayed until the parked checks pass. A pass
(a WARN counts) lasts until a reboot, a teleop restart, or a calibration
written since; a pass from the Car Profile Checks page counts too.
`racecar map start` runs the same checks first unless a pass stands, and
refuses on a FAIL; `--skip-checks` starts anyway.

The Drive panel (bottom left) drives the car while mapping or localization
runs, grayed out otherwise: the joystick on touch screens, the pad or WASD
on a laptop with a Joystick toggle, as Web Teleop. It publishes `/drive` at
15 Hz with full speed and steering (`throttle_node` still applies the
mapping speed cap), so RB on the controller or the 8080 safety override must
allow it. A command older than 0.5 s drives zero, and releasing, a lost
focus or a hidden page stops the car. Requests from another site's page
are refused. Start, stop, and load restart the autonomy service and ask
first. The Camera panel and the Safety Override button (top right) work as
in the [Planner](#planner). With no browser open it holds no ROS subscriptions
and uses about 0.1% of a core; with one open, about 6%.

`racecar map foxglove on` adds `foxglove_bridge` for Lichtblick from the next
start or load; see [docs/advanced-settings.md](advanced-settings.md),
"Foxglove bridge".

## Navigation with Nav2

Loading a map (`racecar map load NAME`) also starts Nav2: the car drives itself
to a pose on the map, forward or in reverse, around obstacles the lidar sees.
It moves only while RB is held, or under the 8080 safety override.

```sh
racecar nav goal X Y HEADING      # x, y in meters, heading in degrees (map frame)
racecar nav move 3                # 3 m ahead of the car, keeping its heading (-2: behind)
racecar nav status                # whether Nav2 is up and who drives
racecar nav cancel                # stop the goal or mission that is running
racecar nav mission list          # saved Planner missions of the loaded map
racecar nav mission run NAME      # run one in the Planner (started if needed)
racecar nav mission stop          # stop the mission that is running
```

Student programs send goals with `rc.nav` in the student library (`go_to`,
`move`, `run_mission`, `cancel`, `get_status`); a goal holds the driving, and
`rc.drive` calls are ignored until it ends. A program's goal stops 0.5 s after
the program stops answering.

- A goal is refused while something else drives ("Planner is driving."). A
  goal the car cannot reach, or a stall, ends it.
- Loading a map and starting to map are refused while a mission, a goal, a
  Drive panel, or a calibration drives.
- Speeds: 0.5 to 1.0 m/s forward and 0.5 to 0.6 m/s in reverse. The
  firmware holds nothing slower than 0.5 m/s, so Nav2 stops instead.
- The car needs a steering table (`racecar calibrate steering`); without one,
  localization runs without Nav2.
- The safety override stays on only while the 8080 page, the Mapper, or the
  Planner is in front. On a phone, switching to another app ends it within a second or
  so, and the car stops.
- Settings: `config/nav2.yaml` (planner, controller, costmaps) and
  `config/nav2_bt.xml` (recovery: clear the costmaps and wait; no turning
  in place). A car profile `params/nav2.yaml` overrides any of them.

## Planner

`racecar-planner.service` serves the Planner on port 8090
(`http://<robot>/planner/`), in the 8080 Autonomy group. It starts when
opened and stops with Clear Apps. The page shows the map, the car, the lidar
scan, the waypoints, and the paths Nav2 plans. A mission is a list of
waypoints; a single goal is a mission of one.

| Button | Does |
|---|---|
| Set goal | Adds waypoints until Done: a tap for any heading, a drag for a heading. The path of every leg shows dashed, or "No path to waypoint N." |
| Waypoints | Lists the waypoints: heading or any, radius (0.25 to 3 m), speed (0.5 to 1.0 m/s, or full), wait (0 to 600 s), order; loops (1 to 99, or until Stop); Save, and the saved missions of the loaded map |
| Go | Runs the mission; the header shows the waypoint, the loop, and the distance left, then Arrived |
| Pause, Resume | Stops the car and holds the mission; Resume sends the waypoint again |
| Skip | Goes on to the next waypoint |
| Stop | Ends the mission |
| Set pose | As in the Mapper |
| Safety override (top right) | Turns the 8080 safety override on or off; the page keeps it on while it is in front |
| Load map | Lists the saved maps; Load starts localization and Nav2 on one |
| Costmap (map tools) | Shows Nav2's global costmap over the map |

- A tap on a marker opens it in Waypoints; a drag moves it. Changes during a
  mission apply from the next waypoint; a change to the one being driven to
  sends it again.
- Go is refused while something else drives ("Web Teleop is driving."). While
  a mission is paused or the car is not localized, a Drive panel can move it.
- A waypoint is reached within its radius, facing its heading if it has
  one. The car drives on to the next waypoint without stopping, unless the
  waypoint has a wait.
- Nav2's report that a waypoint is reached counts only with the car near it
  (its radius plus 0.15 m, and its heading). Otherwise the waypoint is sent
  again, up to 10 times.
- A waypoint Nav2 cannot reach pauses the mission ("Could not reach
  waypoint N"): Resume tries again, Skip goes on, Stop ends it.
- The motor's stall protection pauses it too ("Car stalled at waypoint N").
  Resume and Skip work once the car can drive again.
- Waypoints are red, yellow for the next one, and green once reached. They
  stay green on later loops, except the next one.
- Record (in Waypoints) is off until you turn it on, and can be turned on and
  off during a mission. It records a bag and an event log until the mission
  ends, for the groups checked: Car state, Commands, Lidar, Navigation, and
  Camera. The choice is saved with the mission. Go waits up to 3 s for the
  recorder. The header shows Recording, or Not recording when it cannot; the
  mission goes on. Waypoints shows the time, size, rate, free space, and
  topics once a second, and the `racecar log analyze` output at the end.
- The bag is `bags/<time>_mission_<name>` under the [data root](apps.md#car-data),
  with `events.jsonl` and `mission.yaml` in it; `racecar log analyze` reads
  both. Groups: `config/mission_data.yaml`, and the car profile's
  `params/mission_data.yaml`.
- Missions are saved beside the map, in `<map>/missions/NAME.yaml`; saving
  over one moves the old file to `missions/previous/`.
- Loading a map while the Mapper is mapping asks to save the map first.
  Mapping stays in the Mapper.
- The Drive panel works as in the Mapper, during localization and while no
  goal is running.
- The costmap is sent only while Costmap is on.
- The Camera panel shows the color camera. Show and Hide open and close it,
  and a tap on the picture enlarges it. The picture grays out when frames
  stop, and the panel grays out while the camera is off.
- Lost localization pauses the mission: the car stops, and the header shows
  Relocalizing. AMCL updates once a second without the car moving.
  Driving the car a little or Set pose helps. The mission continues once the
  car is localized again, with no time limit; Stop ends it.
