# Car Follow Dashboard

Object following as a service for the RACECAR Neo, with a live tuning dashboard on port 8094. A detection model on the Coral Edge TPU finds objects in the camera picture. The car steers toward the largest one and slows as it gets close.

## Contents

- [Service Control](#service-control)
- [Pipeline](#pipeline)
- [Stops](#stops)
- [Dashboard](#dashboard)
- [Model Training](#model-training)
- [Model Files](#model-files)
- [Tuning](#tuning)
- [Parameters](#parameters)
- [Tests](#tests)
- [Safety](#safety)
- [Credits](#credits)

## Service Control

Installed with the driver (`racecar setup dashboards`), stopped and disabled.
Dashboard: `http://<car-ip>:8094`.

| Command | Does |
|---|---|
| `racecar service start carfollow` | start now; stops any other lab dashboard first |
| `racecar service stop carfollow` | stop |
| `racecar service enable carfollow` | start at every boot |
| `racecar service logs carfollow` | follow the log |

Detections are off after every boot. Opening Car Follow from the home page turns on detections and the camera; the commands above do not.

Saved tuning goes to `dashboards/carfollow.yaml` in the car profile
(`~/.config/racecar`); the shipped `carfollow.yaml` keeps the defaults. Internals: `docs/dashboards.md` in the driver.
Reset puts back the default settings; the saved ones stay until Save.

## Pipeline

```
/camera/color --> edgetpu_node (model on the Coral) --> /edgetpu/inference
                                                              |
                   score >= score_threshold, class = target_class
                                                              |
                         best max_detections, largest box = target
                                                              |
        offset = (target center - picture center) / (half the width)   -1..+1
        steer  = angle_kp * offset + angle_kd * (change in offset)
        throttle = speed * (1 - speed_kp * box size / safety_area), 0 from safety_area on
                                                              |
                                             /drive at 15 Hz
```

The change in offset is counted per 1/15 s whatever rate the model runs at, so a faster model needs no new `angle_kd`.

## Stops

| State | Cause | Car |
|---|---|---|
| At Stop Size | the target's box reached `safety_area` | stopped |
| Target Lost | no target for less than `target_hold` | keeps the last command |
| No Target in View | no target for longer | stopped, wheels straight |
| Safety Stop | the lidar sees something within `stop_distance` in the car's path, 0.21 m either side of its center line | stopped |
| No Lidar Data | no scan for 0.5 s while `stop_distance` is set | stopped |
| Detections Off | detections are turned off | stopped, wheels straight |
| Restarting Sensors | detections were turned on or off | stopped, wheels straight |
| No Detection Data | detections are on and nothing arrives | stopped, wheels straight |

## Dashboard

- Camera: the target in orange, other detections in gray, and the stop size as a dashed box around the target. The Detections button turns object detection on or off for the whole car, like the Detections tile on the home page. The change restarts teleop, so the camera, the lidar and the controller stop for some seconds.
- State: what the car does now, the active model, the target's offset, and its size against the stop size.
- Settings: every slider applies while it is dragged. Use current size sets the stop size to the target's size now.
- Model: the models on the car, their classes, input size and measured time per picture. Use loads a model without a restart and keeps the choice for later starts. Upload adds a model. Delete removes an uploaded one that is not in use.
- Logs: saves the live chart to LogN.csv and draws a saved one.

## Model Training

The car has no internet connection in normal use, so training runs on another computer.

1. Open Camera Label on the home page. Create a dataset. Capture and label pictures of the object in it. Include some pictures without it.
2. Click **Download dataset**.
3. Connect the computer to the internet. Click **Training notebook**. It opens in Google Colab.
4. Run the notebook's cells in order. The last cell downloads a file whose name ends in `_edgetpu.tflite`.
5. Reconnect the computer to the car. Open Car Follow. Click **Upload** and choose the file.
6. Click **Use** in the model's row.

On a car with an internet connection, the Browser app can do every step without changing networks. In it, open Camera Label at `http://localhost:8085`, the notebook, and Car Follow at `http://localhost:8094`. Sign out of Google afterward: everyone who uses the car shares that browser.

The notebook is `src/train_yolo/train_yolo26_edgetpu.ipynb` in the `racecar-neo-training-notebook` repository. `camlabel.yaml` holds its address.

## Model Files

Shipped: `Cars` (one class) and `COCO objects` (90 everyday classes), both EfficientDet-Lite0; sources in `models/README.md`. Uploaded files are stored in `models/detection/` under the data root; the choice is stored in `params/edgetpu.yaml` in the car profile.

A model must be compiled for the Edge TPU, take a color picture, and have one of these outputs:

| Output | Models |
|---|---|
| TFLite detection postprocess | EfficientDet-Lite, SSD MobileNet |
| Ultralytics export | YOLO26, YOLO11, YOLOv8 |
| Two tensors, boxes and classes | YOLOv9-s for the Coral |

Class names come from the file. For a model without them, put a text file of the same name beside it, one class per line; otherwise the page shows class numbers.

## Tuning

Park the car with the object in view, speed at 0.

1. Choose the target class. Raise `score_threshold` until false boxes are gone.
2. Place the object at the distance where the car should stop. Click **Use current size**.
3. Raise `speed` to a crawl. Raise `angle_kp` until the car keeps the target centered.
4. If the car weaves, raise `angle_kd`. If it stops late, raise `speed_kp`, or lower the stop size.

## Parameters

| Key | Notes |
|---|---|
| target_class | class to follow, as the model names it. Empty follows every class |
| score_threshold | 0 to 1. `edgetpu_node` drops scores under its own threshold (0.4) first |
| max_detections | best-scoring detections kept |
| angle_kp, angle_kd | steering gain and its damper |
| speed | throttle, 0 to 1; ships at 0.0 |
| speed_kp | slowing gain, 0 to 1. 0: constant speed until the stop size. 1: slows evenly to a stop there. A lower throttle applies at once; a higher one is eased in |
| safety_area | size of the target's box where the car stops, as a part of the picture. The page shows it in pixels: the side of a square as large as the box |
| stop_distance | safety stop distance, in meters ahead of the lidar; 0 turns the safety stop off |
| target_hold | seconds the last command is kept after the target is lost |
| camera_topic, detections_topic | what the app reads |
| preview_width, preview_quality | the picture sent to the browser |

## Tests

`test/test_dashboard_carfollow.py` and `test/test_detection_model.py` in the driver; no ROS graph, camera, or Edge TPU needed.

## Safety

The RACECAR Neo mux gates /drive on the RB bumper and zeroes output when /joy or the active source goes stale. The shipped yaml has speed 0.0, so the car cannot drive until the slider is raised. The lidar scans one height: it does not see objects below or above it.

## Credits

The controller, its setting names and its defaults follow the Pure Pursuit dashboard of the NeoRacer driver by the Neobotics Foundation, except `speed_kp`, which is a slowing gain here.
