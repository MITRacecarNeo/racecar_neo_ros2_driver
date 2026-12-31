# RACECAR Neo Handbook

This handbook covers the setup, checks and calibration of the RACECAR Neo.
On a new car, follow the pages in order.

## Power Safety {#power-safety}

- Never leave the car on battery when nobody is with it.
- After any shutdown, turn off the power switch.
- Unplug the battery before you fit or remove a part.

## Safety Stop {#safety-stop}

The safety stop stops the car when something is in its path. It uses the
lidar. It is off by default in every app that has it: Car Follow, Marker
Follow, Instructions and Modules.

To turn it on:

1. Open the app.
2. Under **Settings**, set **Safety stop distance (m)** to more than 0.
3. In Car Follow and Marker Follow, select **Save** to keep the value after a
   restart. Instructions saves it by itself. In Modules it belongs to the
   program, so save the program.

To turn it off, set the distance to 0.

| App | Distance measured from |
| --- | ---------------------- |
| Car Follow, Marker Follow | The lidar |
| Instructions | The lidar, or the rear end of the car in reverse |
| Modules | The front bumper, or the rear bumper in reverse |

The lidar is about 5 cm behind the front bumper. The car needs about 12 cm to
stop from speed 0.25 and 32 cm from full speed. Set a distance larger than
both together. Modules adds the stopping distance by itself.

The safety stop looks straight ahead and ignores steering. If it holds the car
in front of a wall, use a state that backs up.

The other driving apps have no safety stop. Keep a hand on the controller:
release RB to stop the car.

## Pages

1. [Installation](installation.md): the operating system, the driver, and the
   guided car setup.
2. [Health Checks](health.md): status, sensor, driving, power and wiring
   checks.
3. [Calibration](calibration.md): ESC setup, sensor and driving calibration,
   and the car record.
4. [Upgrade](upgrade.md): a new driver release on a car that is already set up.

For other problems, see the [troubleshooting guide](../troubleshooting.md).

## Setup Order

Before the guided setup:

1. [Install the operating system](installation.md#os-image).
2. [Install the driver](installation.md#driver-install).
3. [Fit the hardware](installation.md#hardware-fitting).

The guided setup has 13 steps, numbered as on the Setup page:

| Step | Task | Page |
| ---- | ---- | ---- |
| 1 | Hardware connection check | [Installation](installation.md#hardware) |
| 2 | NVMe data drive | [Installation](installation.md#nvme) |
| 3 | Car identity | [Installation](installation.md#identity) |
| 4 | Access point | [Installation](installation.md#access_point) |
| 5 | Reboot | [Installation](installation.md#reboot) |
| 6 | Teensy firmware | [Installation](installation.md#firmware) |
| 7 | Student library and camera firmware | [Installation](installation.md#extras) |
| 8 | ESC setup | [Calibration](calibration.md#esc-program-settings), then [Installation](installation.md#esc) |
| 9 | Car geometry | [Installation](installation.md#measurements) |
| 10 | Car record | [Installation](installation.md#record) |
| 11 | Car calibration | [Installation](installation.md#calibration), then [Calibration](calibration.md#sensor-calibration) |
| 12 | Hardware health check | [Health Checks](health.md#health-run) |
| 13 | Profile backup | [Installation](installation.md#finish) |
