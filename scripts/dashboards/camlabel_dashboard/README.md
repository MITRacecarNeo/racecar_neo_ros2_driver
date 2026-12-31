# Camera Label Dashboard

Picture capture and labeling as a service for the RACECAR Neo, on port 8085. Students capture pictures from the car's camera, sort them into datasets, and draw boxes on them. Each dataset is ready for YOLO training.

## Contents

- [Service control](#service-control)
- [Workflow](#workflow)
- [Settings](#settings)
- [Dataset](#dataset)
- [Training](#training)

## Service control

Installed with the driver (`racecar setup dashboards`), stopped and disabled.
Open it from the Apps page on port 8080, or at `http://<car-ip>:8085`.

| Command | Does |
|---|---|
| `racecar service start camlabel` | start now |
| `racecar service stop camlabel` | stop |
| `racecar service enable camlabel` | start at every boot |
| `racecar service logs camlabel` | follow the log |

Camlabel only reads the camera, so it runs alongside a lab dashboard.

## Workflow

1. Create a dataset: **New dataset**. Every picture belongs to one dataset; Unsorted is always there.
2. Collect: **Capture** (or the space bar) saves the full camera frame to the dataset under **Save to**. The list always shows the open dataset, so choosing another one there opens it.
3. Label: click a picture. Type the class name. Click two opposite corners of the box, or drag. **Save labels** (or Enter) opens the next unlabeled picture at once and saves in the background; "Saved." confirms it. A picture that could not be saved opens again with its boxes. Saving without boxes marks the picture as having no objects. A labeled picture opens the same way and can be changed.
4. Sort: select pictures with their check boxes (Shift-click selects a range), then choose a dataset under **Move to**. Labels move with the picture.

A dataset can be renamed or deleted. Deleting removes its pictures too, and is refused while the folder holds files Camera Label did not make.

## Settings

`camlabel.yaml` next to the script sets the live-preview resolution and jpeg quality sent to the browser (saved pictures are always the full camera frame). Restart the service after editing. The camera resolution shows in the top bar.

## Dataset

Saved on the car in `datasets/camlabel/` under the data root (`racecar data path`), outside the driver, so updating or reinstalling the driver leaves it alone.

`datasets/camlabel/` itself is the Unsorted dataset. Every other dataset is a folder in it, named like the dataset, with the same layout:

- `unlabeled/uN.jpg`: pictures waiting for labels, not part of the training set. N counts over all datasets.
- `images/imgN.jpg`: labeled pictures, the frame as captured, no boxes burned in
- `labels/imgN.txt`: YOLO format, one line per box: `class_id cx cy w h`, normalized 0..1. An empty file is a picture with no objects.
- `classes.txt`: one class name per line, id = line number. Each dataset has its own; a moved picture gets the numbers of its new dataset.

This layout trains directly with Ultralytics by pointing a data.yaml at it.

## Training

1. Open the dataset. Click **Download dataset**. The ZIP file, named after the dataset, holds `images/`, `labels/` and `classes.txt`.
2. Connect the computer to the internet. Click **Training notebook**.
3. Run the notebook. It trains a YOLO26n model and compiles it for the Edge TPU.
4. Reconnect to the car. Upload the model in Car Follow.

`notebook` in `camlabel.yaml` sets the notebook's address. Details: the Car Follow README, "Model Training".
