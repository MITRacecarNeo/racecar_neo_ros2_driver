# Marker Follow Dashboard

AR marker following as a service for the RACECAR Neo, with a live tuning dashboard on port 8096. The app finds ArUco markers in the camera picture. The car steers toward one and slows as it gets close.

## Contents

- [Service Control](#service-control)
- [Markers](#markers)
- [Pipeline](#pipeline)
- [Stops](#stops)
- [Dashboard](#dashboard)
- [Tuning](#tuning)
- [Parameters](#parameters)
- [Tests](#tests)
- [Safety](#safety)
- [Credits](#credits)

## Service Control

Installed with the driver (`racecar setup dashboards`), stopped and disabled.
Dashboard: `http://<car-ip>:8096`.

| Command | Does |
|---|---|
| `racecar service start markerfollow` | start now; stops any other app that drives |
| `racecar service stop markerfollow` | stop |
| `racecar service enable markerfollow` | start at every boot |
| `racecar service logs markerfollow` | follow the log |

Opening Marker Follow from the home page turns on the camera; the commands above do not.

Saved tuning goes to `dashboards/markerfollow.yaml` in the car profile
(`~/.config/racecar`); the shipped `markerfollow.yaml` keeps the defaults. Internals: `docs/dashboards.md` in the driver.
Reset puts back the default settings; the saved ones stay until Save.

## Markers

The types are those of the student library's `get_ar_markers`, with IDs 0 to 249:

| Marker type | ArUco dictionary |
|---|---|
| 5x5 | `DICT_5X5_250` |
| 6x6 | `DICT_6X6_250` |

A marker needs a white border around its black edge. Keep it flat.

## Pipeline

```
/camera/color --> ArUco markers of marker_type, 15 pictures per second
                                  |
             ID = target_marker, or every ID; largest marker = target
                                  |
        offset = (target center - picture center) / (half the width)   -1..+1
        steer  = angle_kp * offset + angle_kd * (change in offset)
        throttle = speed * (1 - speed_kp * size / safety_area), 0 from safety_area on
                                  |
                        /drive at 15 Hz
```

Size is the marker's longest side squared, as a part of the picture.

## Stops

| State | Cause | Car |
|---|---|---|
| At Stop Size | the marker reached the stop size | stopped |
| Target Lost | no target for less than `target_hold` | keeps the last command |
| No Target in View | no target for longer | stopped, wheels straight |
| Safety Stop | the lidar sees something within `stop_distance` in the car's path, 0.21 m either side of its center line | stopped |
| No Lidar Data | no scan for 0.5 s while `stop_distance` is set | stopped |
| Camera Off | the camera is turned off | stopped, wheels straight |
| Restarting Sensors | the camera was turned on or off | stopped, wheels straight |
| No Camera Data | the camera is on and nothing arrives | stopped, wheels straight |

A marker on a wall also puts the wall in front of the lidar. The car stops at whichever comes first, the stop size or the safety stop distance.

## Dashboard

- Camera: the target in orange, other markers in gray, each with its ID, and the stop size as a dashed box around the target. The Camera button turns the camera on or off for the whole car, like the Camera tile on the home page. The change restarts teleop, so the camera, the lidar and the controller stop for some seconds.
- State: what the car does now, the target's offset, and its size against the stop size.
- Settings: every slider applies while it is dragged. Target marker lists the markers in view first. Use current size sets the stop size to the target's size now.
- Logs: saves the live chart to LogN.csv and draws a saved one.

## Tuning

Park the car with the marker in view, speed at 0.

1. Choose the marker type. The marker gets an outline in the camera picture.
2. Choose the target marker.
3. Place the marker at the distance where the car should stop. Click **Use current size**.
4. Raise `speed` to a crawl. Raise `angle_kp` until the car keeps the marker centered.
5. If the car weaves, raise `angle_kd`. If it stops late, raise `speed_kp`, or lower the stop size.

## Parameters

| Key | Notes |
|---|---|
| marker_type | `5x5` or `6x6` |
| target_marker | ID of the marker to follow, 0 to 249. Empty follows every marker |
| angle_kp, angle_kd | steering gain and its damper |
| speed | throttle, 0 to 1; ships at 0.0 |
| speed_kp | slowing gain, 0 to 1. 0: constant speed until the stop size. 1: slows evenly to a stop there. A lower throttle applies at once; a higher one is eased in |
| safety_area | size of the marker where the car stops: its longest side squared, as a part of the picture. The page shows the side in pixels |
| stop_distance | safety stop distance, in meters ahead of the lidar; 0 turns the safety stop off |
| target_hold | seconds the last command is kept after the target is lost |
| camera_topic | what the app reads |
| preview_width, preview_quality | the picture sent to the browser |

## Tests

`test/test_dashboard_markerfollow.py` and `test/test_dashboard_carfollow.py` in the driver; no ROS graph or camera needed.

## Safety

The RACECAR Neo mux gates /drive on the RB bumper and zeroes output when /joy or the active source goes stale. The shipped yaml has speed 0.0, so the car cannot drive until the slider is raised. The lidar scans one height: it does not see objects below or above it.

## Credits

The controller, its setting names and its defaults follow the Pure Pursuit dashboard of the NeoRacer driver by the Neobotics Foundation, except `speed_kp`, which is a slowing gain here.
