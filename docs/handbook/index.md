# RACECAR Neo Handbook

This handbook covers the setup, checks and calibration of the RACECAR Neo.
On a new car, follow the pages in order.

## Power Safety {#power-safety}

- Never leave the car on battery when nobody is with it.
- After any shutdown, turn off the power switch.
- Unplug the battery before you fit or remove a part.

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
