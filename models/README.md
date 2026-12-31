# Detection Models

Models for `edgetpu_node`, compiled for the Coral Edge TPU. Both take a 320 x 320 color picture.

| File | Shown as | Classes | Labels | Source |
|---|---|---|---|---|
| `efficientdet_lite0_generic_edgetpu.tflite` | Cars | `car` | `labels.txt` | trained for the RACECAR course of the MIT Beaver Works Summer Institute (BWSI) 2026 |
| `efficientdet_lite0_320_coco_edgetpu.tflite` | COCO objects | 90 everyday objects | `coco_labels.txt` | [google-coral/test_data](https://github.com/google-coral/test_data), Apache License 2.0 |

The default is `model_path` in `config/edgetpu.yaml`; Car Follow changes it on a car.
